#!/usr/bin/env python3
"""
土壤湿度节点 —— HA 侧蓝牙校时守护脚本

作用：
  冬瓜 HA (N1) 的蓝牙持续扫描，发现 Soil-C3 节点广播后连接，
  把当前 UTC 时间戳写进节点的可写特征，节点据此睡到下一个
  北京时间 8:00 / 20:00 再醒来广播。

原理：
  北京时间 8:00 = UTC 0:00，北京时间 20:00 = UTC 12:00。
  节点收到 UTC 时间戳后自己算出到下一个 0 点/12 点 UTC 的秒数，
  设置深度睡眠。每次醒来都会重新校时，RTC 漂移不累积。

部署（在 N1 上，任选一种能常驻运行 Python 的方式）：
  方式 A —— AppDaemon 加载项（推荐，自带重启）：
    1. HA 加载项商店装 AppDaemon，配置 pip_packages 加入 bleak
    2. 把本文件放到 /config/appdaemon/apps/soil_timesync.py
    3. 在 apps.yaml 里加一个 app 条目（见同目录 apps.yaml.example）
    4. 把类改成继承 hass.Hass，用 initialize() 启动循环
       —— 若嫌麻烦，直接用方式 B

  方式 B —— 独立 systemd 服务（本文件原样可用）：
    1. 在 N1 上装 Python3 + bleak：pip3 install bleak
    2. 把本文件放到 /opt/soil_timesync/soil_timesync.py
    3. 建 systemd 单元让它常驻（见同目录 soil-timesync.service）
    4. systemctl enable --now soil-timesync

注意：
  - 脚本只需在节点广播窗口内连上写入一次即可，节点随后会断开并继续广播。
  - 扫描间隔 10 秒足够，节点广播窗口 6 分钟，很容易抓到。
  - 若 HA 蓝牙 DAO 报错，多半是权限/dbus，确认以 root 或蓝牙组运行。
"""
import asyncio
import logging
import os
import signal
import sys
import time

from bleak import BleakClient, BleakScanner

# ---------------- 配置 ----------------
# 节点的蓝牙 MAC。留空则按设备名前缀自动发现（推荐）
TARGET_MAC = os.environ.get("SOIL_MAC", "").strip().upper()
NAME_PREFIX = os.environ.get("SOIL_NAME_PREFIX", "Soil-C3")

# 校时特征 UUID（与固件 UUID_TIME 一致）
TIME_CHAR_UUID = "8ba3a1c4-5d3f-4a5e-9b1a-2c4d6e8f0a11"

SCAN_INTERVAL = int(os.environ.get("SCAN_INTERVAL", "10"))   # 秒，扫描间隔
RETRY_WAIT = int(os.environ.get("RETRY_WAIT", "5"))          # 秒，失败后等待
CONNECT_TIMEOUT = 10                                         # 秒，连接超时

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)s %(message)s",
)
log = logging.getLogger("soil_timesync")


def find_target(devices):
    """从扫描结果里挑出目标节点"""
    for d in devices:
        if TARGET_MAC and d.address.upper() == TARGET_MAC:
            return d
        if not TARGET_MAC and d.name and d.name.startswith(NAME_PREFIX):
            return d
    return None


async def sync_once() -> bool:
    """扫描 -> 连接 -> 写时间 -> 断开。成功返回 True"""
    devices = await BleakScanner.discover(timeout=SCAN_INTERVAL)
    target = find_target(devices)
    if target is None:
        log.debug("node not advertising this round")
        return False

    # 用本机（N1）系统时间作为准确时间源
    epoch = int(time.time())
    payload = epoch.to_bytes(4, "little")
    try:
        async with BleakClient(target.address, timeout=CONNECT_TIMEOUT) as client:
            await client.write_gatt_char(TIME_CHAR_UUID, payload)
            log.info("synced time to %s (%s): epoch=%d",
                     target.name, target.address, epoch)
            return True
    except Exception as e:
        log.warning("connect/write failed for %s: %s", target.address, e)
        return False


async def main_async():
    log.info("start. mode=%s target=%s prefix=%s",
             "MAC" if TARGET_MAC else "name",
             TARGET_MAC or "(auto)", NAME_PREFIX)

    # 启动时先校一次；之后每轮扫描，避免高频重复连接
    last_success = 0.0
    while True:
        try:
            ok = await sync_once()
            if ok:
                last_success = time.time()
                # 校时成功后歇一会儿，给节点广播/HTTP 传感器留时间
                await asyncio.sleep(30)
            else:
                await asyncio.sleep(RETRY_WAIT)
        except asyncio.CancelledError:
            raise
        except Exception as e:
            log.error("unexpected error: %s", e)
            await asyncio.sleep(RETRY_WAIT)


def main():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)

    def stop(signum, frame):
        log.info("stopping")
        for task in asyncio.all_tasks(loop):
            task.cancel()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    try:
        loop.run_until_complete(main_async())
    except asyncio.CancelledError:
        pass
    finally:
        loop.close()


if __name__ == "__main__":
    main()
