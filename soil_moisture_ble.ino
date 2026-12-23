/*
 * ESP32-C3 + 电容式土壤湿度传感器 -> BLE GATT 双向确认 -> Home Assistant
 * 广播仅用于被桥接脚本发现并连接，不携带湿度数据（无 BTHome / 制造商数据）
 * 支持 BLE OTA 升级（无需 USB / 无需 WiFi / 无需巴法云）
 * 适配板型：欣薇 Zave ESP32-C3 SuperMini（板载蓝灯 GPIO8 低电平点亮、原生 USB）
 * 低功耗处理：强制拉高关闭板载蓝灯、深睡前关 UART0 并把悬空脚设下拉
 *
 * 接线：
 *   传感器 VCC  -> GPIO4   （由代码脉冲控制供电，睡眠时断电防腐蚀/省电）
 *   传感器 GND  -> GND
 *   传感器 AO   -> GPIO3   （ADC1_CH3；与 GND/VCC 孔位相邻，方便焊接）
 *
 * 行为：
 *   每 12 小时（或校时后精确 8:00 / 20:00 北京时间）醒来一次
 *   醒来测一次湿度，开始广播并等待 N1 桥接脚本连接
 *   桥接脚本读取湿度 -> 写入 UTC 时间戳作为「确认送达 + 校时」-> 断开
 *   节点收到确认后立即深度睡眠，不再空等广播窗口（通常只醒几秒）
 *   若桥接脚本不在线：广播 60 秒无人确认后按 12 小时兜底睡眠
 *   按 RST 重启：广播 15 分钟，供 OTA / 手动调试
 *
 * 串口校准（115200）：
 *   d = 把当前读数标记为“干燥(0%)”
 *   w = 把当前读数标记为“湿润(100%)”
 *   p = 打印当前值和校准参数
 *   r = 恢复默认校准
 *   s = 立即进入睡眠
 *
 * GATT 服务（Service UUID: 8ba3a1c0-5d3f-4a5e-9b1a-2c4d6e8f0a11）：
 *   c1  READ/NOTIFY  湿度百分比 x100 (uint16 LE)
 *   c2  READ         原始 ADC (uint16 LE)
 *   c3  READ         序号(2B) + 协议版本(1B) + 保留(1B)
 *   c4  WRITE        确认与校时：
 *                      [4B UTC 秒数 LE]  校时 + 确认送达，断开后立即睡到下一个 8:00/20:00
 *                      [0x01]            仅确认送达，断开后立即睡（兜底 12h）
 *                      [0x02]            保持唤醒 15 分钟（OTA 模式）
 *   c5  READ/WRITE   OTA 控制与状态（协议见下）
 *   c6  WRITE        OTA 固件分片数据
 *   c7  READ         固件版本号字符串
 *
 * OTA 协议（c5 控制）：
 *   写 [0x01][size:u32 LE][crc32:u32 LE]  开始升级，size 为 .bin 字节数
 *   写 [0x02]                             校验并提交，成功后 1.5s 自动重启
 *   写 [0x03]                             中止升级
 *   读 c5 返回 [state:u8][written:u32 LE][expected:u32 LE][err:u8]
 *         state: 0=空闲 1=接收中 2=成功待重启 3=失败
 *   crc32 为标准 IEEE CRC32（与 Python zlib.crc32 一致）
 *   数据写入 c6 时用 Write With Response，分包大小 = 协商 MTU - 3
 *
 * 需要库：Arduino-ESP32 自带 BLE / Preferences / Update / esp_ota_ops
 */
#include <Arduino.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <driver/gpio.h>

// ---------------- 引脚 ----------------
static const uint8_t SOIL_ADC_PIN = 3;   // ADC1_CH3，接传感器 AO（与供电/地孔位相邻）
static const uint8_t SOIL_PWR_PIN = 4;   // 控制传感器电源；避开 GPIO2 启动配置脚
static const uint8_t ONBOARD_LED_PIN = 8;  // SuperMini 板载蓝灯：低电平点亮，拉高关闭

// 未使用且悬空的排针：深睡前设为输入下拉，消除浮空漏电
// 注意不含 GPIO2/8/9（strapping）与 GPIO20/21（UART0 烧录/日志脚）
static const uint8_t UNUSED_PINS[] = {0, 1, 5, 6, 7, 10};

// ---------------- 时序 ----------------
static const uint32_t AWAKE_NORMAL_MS     = 60UL * 1000UL;                  // 定时唤醒兜底广播 60 秒
static const uint32_t AWAKE_RESET_MS      = 15UL * 60UL * 1000UL;           // 按 RST 重启广播 15 分钟（OTA）
static const uint32_t SLEEP_SEC           = 12UL * 3600UL;                  // 未校时兜底睡眠 12 小时
static const uint32_t MIN_SLEEP_SEC       = 60UL;                           // 睡眠下限，避免临界抖动
static const uint32_t SENSOR_WARMUP_MS    = 200UL;                          // 传感器上电稳定时间
static const uint32_t OTA_IDLE_TIMEOUT_MS = 90UL * 1000UL;                  // OTA 无数据 90 秒后中止

// ---------------- UUID 与版本 ----------------
#define UUID_SERVICE   "8ba3a1c0-5d3f-4a5e-9b1a-2c4d6e8f0a11"
#define UUID_PCT       "8ba3a1c1-5d3f-4a5e-9b1a-2c4d6e8f0a11"
#define UUID_RAW       "8ba3a1c2-5d3f-4a5e-9b1a-2c4d6e8f0a11"
#define UUID_META      "8ba3a1c3-5d3f-4a5e-9b1a-2c4d6e8f0a11"
#define UUID_ACK       "8ba3a1c4-5d3f-4a5e-9b1a-2c4d6e8f0a11"   // 可写：确认送达 + 校时 / OTA 保活
#define UUID_OTA_CTRL  "8ba3a1c5-5d3f-4a5e-9b1a-2c4d6e8f0a11"   // 可写/可读：OTA 控制与状态
#define UUID_OTA_DATA  "8ba3a1c6-5d3f-4a5e-9b1a-2c4d6e8f0a11"   // 可写：OTA 分片数据
#define UUID_OTA_VER   "8ba3a1c7-5d3f-4a5e-9b1a-2c4d6e8f0a11"   // 可读：固件版本
#define FW_VERSION     "2.3.0-supermini"
#define MAX_OTA_SIZE   (1150UL * 1024UL)                         // app 分区 1.25MB，留安全余量

#define OTA_IDLE 0
#define OTA_RX   1
#define OTA_OK   2
#define OTA_ERR  3

// ---------------- 状态 ----------------
Preferences prefs;
BLECharacteristic *pPct = nullptr;
BLECharacteristic *pRaw = nullptr;
BLECharacteristic *pMeta = nullptr;
BLECharacteristic *pAck = nullptr;
BLECharacteristic *pOtaCtrl = nullptr;
BLECharacteristic *pOtaData = nullptr;
BLECharacteristic *pOtaVer = nullptr;

bool deviceConnected = false;
bool confirmed = false;         // 桥接脚本已确认收到本次读数
bool sleepAfterConfirm = false; // 客户端断开后立即进入深睡
bool otaStayAwake = false;      // 通过 c4=0x02 进入 OTA 保活模式
uint32_t bootMs = 0;
uint32_t awakeWindowMs = 0;     // 本次唤醒的广播兜底窗口

// 校时状态
uint32_t syncedUtc = 0;         // 桥接脚本写入时的 UTC 秒
uint32_t syncLocalMs = 0;       // 写入瞬间的 millis()
bool timeSynced = false;        // 本次唤醒是否已被校时

// OTA 状态
uint8_t otaState = OTA_IDLE;
uint32_t otaExpected = 0;
uint32_t otaWritten = 0;
uint32_t otaCrcCalc = 0xFFFFFFFFUL;
uint32_t otaCrcWant = 0;
uint8_t otaErr = 0;
uint32_t otaLastMs = 0;
bool otaRestartPending = false;
uint32_t otaRestartAt = 0;

uint16_t rawValue = 0;
uint16_t pctX100 = 0;      // 湿度百分比 * 100，例如 4235 = 42.35%
uint16_t seqNo = 0;
uint32_t dryRaw = 3000;    // 默认值，建议按实际传感器校准
uint32_t wetRaw = 1300;
char bleName[24] = "Soil-C3";

static void updateOtaStatus();

// ---------------- 工具函数 ----------------
static uint32_t rd32le(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// IEEE CRC32，与 Python zlib.crc32 一致（流式）
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) {
      crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320UL : (crc >> 1);
    }
  }
  return crc;
}

// 北京时间 8:00 = UTC 0:00；北京时间 20:00 = UTC 12:00
// 目标时刻在 UTC 时间轴上就是 0 点和 12 点，无需时区换算
static uint32_t nextTargetEpoch(uint32_t utc) {
  uint32_t day = utc - (utc % 86400UL);
  uint32_t morning = day;             // UTC 00:00 = 北京 08:00
  uint32_t evening = day + 43200UL;   // UTC 12:00 = 北京 20:00
  if (utc < morning) return morning;
  if (utc < evening) return evening;
  return morning + 86400UL;
}

// 脉冲式供电：只在采样瞬间给传感器上电，测完立即断电
// 降低平均功耗，更重要的是大幅减慢探头电化学腐蚀
static uint16_t readSoilRaw() {
  digitalWrite(SOIL_PWR_PIN, HIGH);
  delay(SENSOR_WARMUP_MS);

  const int N = 15;
  uint16_t buf[N];
  for (int i = 0; i < N; i++) {
    buf[i] = analogRead(SOIL_ADC_PIN);
    delay(5);
  }
  digitalWrite(SOIL_PWR_PIN, LOW);

  std::sort(buf, buf + N);
  // 去头去尾各 3 个，取中间 9 个平均，抗抖动
  uint32_t sum = 0;
  for (int i = 3; i < N - 3; i++) sum += buf[i];
  return (uint16_t)(sum / (N - 6));
}

static void calcPercent() {
  if (dryRaw <= wetRaw) {  // 校准值不合理时退回默认
    dryRaw = 3000;
    wetRaw = 1300;
  }
  float p = (float)((long)rawValue - (long)dryRaw) /
            (float)((long)wetRaw - (long)dryRaw) * 100.0f;
  if (p < 0.0f) p = 0.0f;
  if (p > 100.0f) p = 100.0f;
  pctX100 = (uint16_t)lroundf(p * 100.0f);
}

static void updateCharacteristics() {
  uint8_t b[4];
  b[0] = (uint8_t)(pctX100 & 0xff);
  b[1] = (uint8_t)(pctX100 >> 8);
  pPct->setValue(b, 2);

  b[0] = (uint8_t)(rawValue & 0xff);
  b[1] = (uint8_t)(rawValue >> 8);
  pRaw->setValue(b, 2);

  b[0] = (uint8_t)(seqNo & 0xff);
  b[1] = (uint8_t)((seqNo >> 8) & 0xff);
  b[2] = 3;  // 协议版本
  b[3] = 0;  // 保留
  pMeta->setValue(b, 4);
}

// ---------------- BLE 连接回调 ----------------
class SoilServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *server) override {
    deviceConnected = true;
    Serial.printf("[BLE] client connected, MTU=%d\n", BLEDevice::getMTU());
  }
  void onDisconnect(BLEServer *server) override {
    deviceConnected = false;
    Serial.println("[BLE] client disconnected");
    if (otaState == OTA_RX) {
      Update.abort();
      otaState = OTA_IDLE;
      otaWritten = 0;
      Serial.println("[OTA] aborted by disconnect");
    }
    if (otaRestartPending) return;       // 升级成功即将重启，不必再广播
    if (confirmed && !otaStayAwake) {
      sleepAfterConfirm = true;          // 已确认送达，立刻睡，不空等广播窗口
      Serial.println("[SYS] confirmed -> sleep on next loop");
    } else {
      BLEDevice::startAdvertising();     // 未确认，继续广播等待桥接脚本
    }
  }
};

// ---------------- 确认/校时写回调 ----------------
class AckCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *ch) override {
    std::string v = ch->getValue();
    if (v.empty()) return;
    const uint8_t *p = (const uint8_t *)v.data();

    if (v.length() >= 4) {
      uint32_t t = rd32le(p);
      if (t >= 1700000000UL) {           // 2023 年以前视为非法值，仅确认不校时
        syncedUtc = t;
        syncLocalMs = millis();
        timeSynced = true;
        Serial.printf("[TIME] synced utc=%u\n", (unsigned long)t);
      }
      confirmed = true;
      Serial.println("[ACK] report confirmed");
    } else if (p[0] == 0x01) {
      confirmed = true;
      Serial.println("[ACK] report confirmed (no time)");
    } else if (p[0] == 0x02) {
      otaStayAwake = true;
      awakeWindowMs = AWAKE_RESET_MS;    // 保持唤醒 15 分钟供 OTA
      Serial.println("[ACK] OTA keep-awake 15 min");
    }
  }
};

// ---------------- OTA 控制写回调 ----------------
class OtaCtrlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *ch) override {
    std::string v = ch->getValue();
    if (v.empty()) return;
    const uint8_t *p = (const uint8_t *)v.data();
    uint8_t cmd = p[0];

    if (cmd == 0x01) {  // 开始升级：[0x01][size u32][crc32 u32]
      if (v.length() < 9) {
        otaState = OTA_ERR; otaErr = 1;
      } else {
        uint32_t size = rd32le(p + 1);
        uint32_t crc  = rd32le(p + 5);
        Update.abort();
        if (size == 0 || size > MAX_OTA_SIZE) {
          otaState = OTA_ERR; otaErr = 2;
          Serial.printf("[OTA] reject size=%u\n", size);
        } else if (!Update.begin(size)) {
          otaState = OTA_ERR; otaErr = (uint8_t)Update.getError();
          Serial.printf("[OTA] begin failed err=%d\n", otaErr);
        } else {
          otaExpected = size;
          otaWritten = 0;
          otaCrcWant = crc;
          otaCrcCalc = 0xFFFFFFFFUL;
          otaErr = 0;
          otaState = OTA_RX;
          otaLastMs = millis();
          Serial.printf("[OTA] begin size=%u crc=%08lX\n", size, (unsigned long)crc);
        }
      }
    } else if (cmd == 0x02) {  // 校验并提交
      if (otaState != OTA_RX) {
        otaErr = 3;
      } else {
        uint32_t finalCrc = otaCrcCalc ^ 0xFFFFFFFFUL;
        if (otaWritten != otaExpected || finalCrc != otaCrcWant) {
          Update.abort();
          otaState = OTA_ERR;
          otaErr = 4;
          Serial.printf("[OTA] verify fail written=%u/%u crc=%08lX/%08lX\n",
                        otaWritten, otaExpected,
                        (unsigned long)finalCrc, (unsigned long)otaCrcWant);
        } else if (!Update.end(false)) {
          otaState = OTA_ERR;
          otaErr = (uint8_t)Update.getError();
          Serial.printf("[OTA] end failed err=%d\n", otaErr);
        } else {
          otaState = OTA_OK;
          otaErr = 0;
          otaRestartPending = true;
          otaRestartAt = millis() + 1500;   // 留时间让客户端读到成功状态
          Serial.println("[OTA] success, restart pending");
        }
      }
    } else if (cmd == 0x03) {  // 中止
      Update.abort();
      otaState = OTA_IDLE;
      otaWritten = 0;
      otaErr = 0;
      Serial.println("[OTA] aborted");
    }
    updateOtaStatus();
  }
};

// ---------------- OTA 数据写回调 ----------------
class OtaDataCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *ch) override {
    std::string v = ch->getValue();
    if (otaState != OTA_RX || v.empty()) return;
    uint8_t *p = (uint8_t *)v.data();
    size_t len = v.length();
    otaLastMs = millis();

    if (otaWritten + len > otaExpected) {
      Update.abort();
      otaState = OTA_ERR;
      otaErr = 5;
      updateOtaStatus();
      return;
    }
    size_t n = Update.write(p, len);
    if (n != len) {
      Update.abort();
      otaState = OTA_ERR;
      otaErr = (uint8_t)Update.getError();
      updateOtaStatus();
      return;
    }
    otaCrcCalc = crc32_update(otaCrcCalc, p, len);
    otaWritten += (uint32_t)n;
  }
};

static void updateOtaStatus() {
  uint8_t b[10];
  b[0] = otaState;
  b[1] = (uint8_t)(otaWritten & 0xff);
  b[2] = (uint8_t)(otaWritten >> 8);
  b[3] = (uint8_t)(otaWritten >> 16);
  b[4] = (uint8_t)(otaWritten >> 24);
  b[5] = (uint8_t)(otaExpected & 0xff);
  b[6] = (uint8_t)(otaExpected >> 8);
  b[7] = (uint8_t)(otaExpected >> 16);
  b[8] = (uint8_t)(otaExpected >> 24);
  b[9] = otaErr;
  pOtaCtrl->setValue(b, sizeof(b));
}

static void startAdvertising() {
  // 广播包只带 flags；设备名放在扫描响应里，供桥接脚本按 Soil-C3 前缀发现
  // 湿度只通过 GATT 特征 c1 读取，不在广播里泄露
  BLEAdvertisementData adv;
  adv.setFlags(0x06);

  BLEAdvertisementData scanRsp;
  scanRsp.setName(bleName);

  BLEAdvertising *a = BLEDevice::getAdvertising();
  a->setAdvertisementData(adv);
  a->setScanResponseData(scanRsp);
  a->setMinInterval(0x50);                  // 约 50ms，方便桥接脚本快速发现
  a->setMaxInterval(0xA0);                  // 约 100ms
  a->start();
}

// 关闭欣薇 SuperMini 板载蓝灯：GPIO8 低电平点亮，故拉高熄灭并在深睡期间保持高电平
static void disableOnboardLed() {
  gpio_hold_dis((gpio_num_t)ONBOARD_LED_PIN);
  pinMode(ONBOARD_LED_PIN, OUTPUT);
  digitalWrite(ONBOARD_LED_PIN, HIGH);
  gpio_set_level((gpio_num_t)ONBOARD_LED_PIN, 1);
  gpio_hold_en((gpio_num_t)ONBOARD_LED_PIN);
}

// 悬空引脚设下拉，避免 CMOS 输入浮空产生漏电流
static void quietUnusedPins() {
  for (size_t i = 0; i < sizeof(UNUSED_PINS); i++) {
    pinMode(UNUSED_PINS[i], INPUT_PULLDOWN);
  }
}

static void enterSleep() {
  // 传感器断电，并在深度睡眠期间保持低电平
  digitalWrite(SOIL_PWR_PIN, LOW);
  gpio_set_level((gpio_num_t)SOIL_PWR_PIN, 0);
  gpio_hold_en((gpio_num_t)SOIL_PWR_PIN);

  disableOnboardLed();
  quietUnusedPins();

  uint32_t sleepSec = SLEEP_SEC;
  if (timeSynced) {
    uint32_t now = syncedUtc + (millis() - syncLocalMs) / 1000UL;
    uint32_t target = nextTargetEpoch(now);
    int64_t remain = (int64_t)target - (int64_t)now;
    if (remain > (int64_t)MIN_SLEEP_SEC) sleepSec = (uint32_t)remain;
  }

  Serial.printf("[SYS] deep sleep %lu s (%.2f h) [%s]\n",
                (unsigned long)sleepSec, sleepSec / 3600.0f,
                timeSynced ? "time-synced" : "fallback 12h");
  Serial.flush();
  Serial.end();                             // 关闭 UART0 时钟与 TX 驱动再入睡
  esp_sleep_enable_timer_wakeup((uint64_t)sleepSec * 1000000ULL);
  esp_deep_sleep_start();
}

static void printStatus() {
  Serial.printf("[DATA] raw=%u  moisture=%.2f%%  dry=%u wet=%u  seq=%u  synced=%s  fw=%s\n",
                rawValue, pctX100 / 100.0f, dryRaw, wetRaw, seqNo,
                timeSynced ? "yes" : "no", FW_VERSION);
}

// ---------------- setup ----------------
void setup() {
  Serial.begin(115200);
  delay(100);

  // OTA 升级后的新固件首次启动：确认有效，避免 bootloader 回滚
  esp_ota_mark_app_valid_cancel_rollback();

  // 上电第一时间拉高 GPIO8 熄灭板载蓝灯（低电平点亮），避免常亮耗电
  disableOnboardLed();

  pinMode(SOIL_PWR_PIN, OUTPUT);
  gpio_hold_dis((gpio_num_t)SOIL_PWR_PIN);
  // GPIO4 默认驱动仅 10mA，提到 40mA 档以保证传感器上电电压稳定
  gpio_set_drive_capability((gpio_num_t)SOIL_PWR_PIN, GPIO_DRIVE_CAP_3);
  digitalWrite(SOIL_PWR_PIN, LOW);          // 传感器默认断电，由 readSoilRaw 脉冲供电

  analogReadResolution(12);
  bootMs = millis();

  // 区分唤醒来源：定时唤醒=60 秒兜底；按 RST/冷启动=15 分钟（OTA）
  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
  awakeWindowMs = (cause == ESP_SLEEP_WAKEUP_TIMER) ? AWAKE_NORMAL_MS : AWAKE_RESET_MS;

  prefs.begin("soil", false);
  dryRaw = prefs.getUInt("dry", 3000);
  wetRaw = prefs.getUInt("wet", 1300);
  seqNo = prefs.getUInt("seq", 0) + 1;
  prefs.putUInt("seq", seqNo);

  rawValue = readSoilRaw();
  calcPercent();

  // 先读蓝牙 MAC，生成设备名（桥接脚本按前缀发现）
  uint8_t macBytes[6] = {0};
  esp_read_mac(macBytes, ESP_MAC_BT);
  snprintf(bleName, sizeof(bleName), "Soil-C3-%02X%02X", macBytes[4], macBytes[5]);

  BLEDevice::init(bleName);
  BLEDevice::setMTU(517);       // 提高协商 MTU，OTA 传输速度提升约 25 倍
  std::string mac = BLEDevice::getAddress().toString();

  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new SoilServerCallbacks());

  BLEService *svc = server->createService(UUID_SERVICE);
  pPct = svc->createCharacteristic(UUID_PCT,
           BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pPct->addDescriptor(new BLE2902());
  pRaw = svc->createCharacteristic(UUID_RAW, BLECharacteristic::PROPERTY_READ);
  pMeta = svc->createCharacteristic(UUID_META, BLECharacteristic::PROPERTY_READ);
  pAck = svc->createCharacteristic(UUID_ACK, BLECharacteristic::PROPERTY_WRITE);
  pAck->setCallbacks(new AckCallbacks());
  pOtaCtrl = svc->createCharacteristic(UUID_OTA_CTRL,
               BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE);
  pOtaCtrl->setCallbacks(new OtaCtrlCallbacks());
  pOtaData = svc->createCharacteristic(UUID_OTA_DATA, BLECharacteristic::PROPERTY_WRITE);
  pOtaData->setCallbacks(new OtaDataCallbacks());
  pOtaVer = svc->createCharacteristic(UUID_OTA_VER, BLECharacteristic::PROPERTY_READ);
  pOtaVer->setValue(FW_VERSION);
  svc->start();

  updateCharacteristics();
  updateOtaStatus();
  startAdvertising();

  Serial.printf("\n[BLE] name=%s  address=%s  fw=%s\n", bleName, mac.c_str(), FW_VERSION);
  Serial.printf("[CFG] awake window=%lu s (%s)\n",
                (unsigned long)(awakeWindowMs / 1000UL),
                cause == ESP_SLEEP_WAKEUP_TIMER ? "timer wake" : "manual reset");
  Serial.println("[CMD] d=dry  w=wet  p=print  r=reset  s=sleep");
  printStatus();
}

// ---------------- loop ----------------
void loop() {
  if (otaRestartPending && millis() >= otaRestartAt) {
    ESP.restart();
  }

  // OTA 接收超时保护：90 秒没收到数据就中止，避免卡住不睡
  if (otaState == OTA_RX && millis() - otaLastMs > OTA_IDLE_TIMEOUT_MS) {
    Update.abort();
    otaState = OTA_IDLE;
    otaWritten = 0;
    updateOtaStatus();
    Serial.println("[OTA] timeout, aborted");
  }

  if (Serial.available()) {
    char c = (char)Serial.read();
    while (Serial.available()) Serial.read();
    switch (c) {
      case 'd':
      case 'D':
        dryRaw = rawValue;
        prefs.putUInt("dry", (uint32_t)dryRaw);
        calcPercent();
        updateCharacteristics();
        startAdvertising();
        Serial.println("[CAL] dry point saved");
        break;
      case 'w':
      case 'W':
        wetRaw = rawValue;
        prefs.putUInt("wet", (uint32_t)wetRaw);
        calcPercent();
        updateCharacteristics();
        startAdvertising();
        Serial.println("[CAL] wet point saved");
        break;
      case 'p':
      case 'P':
        printStatus();
        break;
      case 'r':
      case 'R':
        prefs.clear();
        dryRaw = 3000;
        wetRaw = 1300;
        calcPercent();
        updateCharacteristics();
        Serial.println("[CAL] reset to defaults");
        break;
      case 's':
      case 'S':
        enterSleep();
        break;
      default:
        Serial.println("[CMD] d=dry  w=wet  p=print  r=reset  s=sleep");
        break;
    }
  }

  // OTA 进行中或刚成功待重启时绝不能睡
  bool otaBusy = (otaState == OTA_RX || otaState == OTA_OK ||
                  otaRestartPending || otaStayAwake);

  // 桥接脚本已确认且已断开 -> 立即睡
  if (sleepAfterConfirm && !deviceConnected && !otaBusy) {
    enterSleep();
  }

  // 兜底：无人连接且超过本次广播窗口 -> 睡
  if (!deviceConnected && !otaBusy && millis() >= bootMs + awakeWindowMs) {
    enterSleep();
  }

  delay(100);
}
