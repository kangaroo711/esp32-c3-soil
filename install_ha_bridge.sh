#!/bin/sh
# 在冬瓜 HAOS 的主机终端（ttyd IP:7681 或 SSH）执行，自动创建本地加载项
set -e
if [ -d /local_apps ]; then
  DIR=/local_apps/soil_ble_bridge
else
  DIR=/addons/local/soil_ble_bridge
fi
mkdir -p "$DIR"
echo "installing to $DIR"

cat > "$DIR/config.yaml" <<'SOIL_EOF'
name: Soil BLE Bridge
version: "2.0.0"
slug: soil_ble_bridge
description: 土壤湿度节点 BLE GATT 双向确认、自动校时与按需 OTA 桥接
init: false
startup: services
arch:
  - aarch64
  - amd64
  - armv7
host_dbus: true
host_network: true
uart: true
usb: true
hassio_api: true
homeassistant_api: true
map:
  - config:rw
  - share:rw
options:
  soil_mac: ""
  entity_id: "sensor.soil_moisture_ble"
  ha_url: "http://supervisor/core"
  ota_file: "/config/soil_ota/firmware.bin"
  scan_timeout: 10
  idle_delay: 5
schema:
  soil_mac: str?
  entity_id: str
  ha_url: str
  ota_file: str?
  scan_timeout: float?
  idle_delay: float?
SOIL_EOF

cat > "$DIR/Dockerfile" <<'SOIL_EOF'
ARG BUILD_FROM=python:3.12-slim
FROM ${BUILD_FROM}

RUN apt-get update \
    && apt-get install -y --no-install-recommends dbus libdbus-1-3 \
    && pip install --no-cache-dir bleak \
    && rm -rf /var/lib/apt/lists/*

COPY run.sh /run.sh
COPY soil_bridge.py /opt/soil_bridge.py
RUN chmod a+x /run.sh

CMD [ "/run.sh" ]
SOIL_EOF

cat > "$DIR/run.sh" <<'SOIL_EOF'
#!/bin/sh
set -e
exec python3 -u /opt/soil_bridge.py
SOIL_EOF

cat > "$DIR/soil_bridge.py" <<'SOIL_EOF'
#!/usr/bin/env python3
"""土壤湿度节点 BLE GATT 双向确认桥接（常驻运行于 N1 / HAOS 加载项）

职责：
  1. 持续扫描 Soil-C3 节点，发现后连接
  2. 读取湿度/ADC/序号/版本号，写入 UTC 时间戳作为「确认送达 + 校时」
  3. 节点收到确认且断开后立即深睡到下一个北京时间 8:00 / 20:00
  4. 把读数通过 HA REST API 写入实体（使用 SUPERVISOR_TOKEN，免手填长期令牌）
  5. 若检测到待升级固件文件，自动进入按需 BLE OTA 流程

可直接在任意装了 bleak 的 Linux 设备上手动运行；在 HAOS 加载项中会自动读取
/data/options.json 的配置。
"""
import asyncio
import json
import os
import struct
import sys
import time
import urllib.error
import urllib.request
import zlib

from bleak import BleakClient, BleakScanner

SVC_UUID = "8ba3a1c0-5d3f-4a5e-9b1a-2c4d6e8f0a11"
PCT_UUID = "8ba3a1c1-5d3f-4a5e-9b1a-2c4d6e8f0a11"
RAW_UUID = "8ba3a1c2-5d3f-4a5e-9b1a-2c4d6e8f0a11"
META_UUID = "8ba3a1c3-5d3f-4a5e-9b1a-2c4d6e8f0a11"
ACK_UUID = "8ba3a1c4-5d3f-4a5e-9b1a-2c4d6e8f0a11"
OTA_CTRL_UUID = "8ba3a1c5-5d3f-4a5e-9b1a-2c4d6e8f0a11"
OTA_DATA_UUID = "8ba3a1c6-5d3f-4a5e-9b1a-2c4d6e8f0a11"
OTA_VER_UUID = "8ba3a1c7-5d3f-4a5e-9b1a-2c4d6e8f0a11"
MAX_OTA_SIZE = 1150 * 1024

OPTIONS_PATH = "/data/options.json"


def load_config():
    cfg = {
        "soil_mac": os.environ.get("SOIL_MAC", ""),
        "entity_id": os.environ.get("HA_ENTITY", "sensor.soil_moisture_ble"),
        "ha_url": os.environ.get("HA_URL", "http://supervisor/core"),
        "ha_token": os.environ.get("HA_TOKEN", "") or os.environ.get("SUPERVISOR_TOKEN", ""),
        "ota_file": os.environ.get("OTA_FILE", "/config/soil_ota/firmware.bin"),
        "scan_timeout": float(os.environ.get("SCAN_TIMEOUT", "10")),
        "idle_delay": float(os.environ.get("IDLE_DELAY", "5")),
    }
    if os.path.exists(OPTIONS_PATH):
        try:
            with open(OPTIONS_PATH, encoding="utf-8") as f:
                opts = json.load(f)
            for k in ("soil_mac", "entity_id", "ha_url", "ota_file", "scan_timeout", "idle_delay"):
                if k in opts and opts[k] is not None and opts[k] != "":
                    cfg[k] = opts[k]
        except Exception as e:
            print(f"[CFG] failed to read {OPTIONS_PATH}: {e}", flush=True)
    return cfg


def log(msg):
    print(f"[{time.strftime('%Y-%m-%d %H:%M:%S')}] {msg}", flush=True)


def push_ha(cfg, moisture_pct, attrs):
    if not cfg["ha_token"]:
        log("[HA] no token available, skip state push (SUPERVISOR_TOKEN missing?)")
        return False
    payload = {
        "state": f"{moisture_pct:.2f}",
        "attributes": {
            "unit_of_measurement": "%",
            "device_class": "moisture",
            "state_class": "measurement",
            "friendly_name": "土壤湿度",
            **attrs,
        },
    }
    url = cfg["ha_url"].rstrip("/") + "/api/states/" + cfg["entity_id"]
    req = urllib.request.Request(
        url,
        data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
        method="POST",
        headers={
            "Authorization": "Bearer " + cfg["ha_token"],
            "Content-Type": "application/json",
        },
    )
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            log(f"[HA] pushed {cfg['entity_id']} = {moisture_pct:.2f}% (HTTP {r.status})")
            return True
    except urllib.error.HTTPError as e:
        log(f"[HA] push failed HTTP {e.code}: {e.read().decode(errors='replace')[:200]}")
    except Exception as e:
        log(f"[HA] push failed: {type(e).__name__}: {e}")
    return False


def matches(node, mac):
    if mac:
        return node.address.upper() == mac.upper()
    return bool(node.name and node.name.startswith("Soil-C3"))


async def find_node(cfg):
    devices = await BleakScanner.discover(timeout=cfg["scan_timeout"])
    for d in devices:
        if matches(d, cfg["soil_mac"]):
            return d
    return None


async def read_bridge(client):
    pct_raw = bytes(await client.read_gatt_char(PCT_UUID))
    adc_raw = bytes(await client.read_gatt_char(RAW_UUID))
    meta = bytes(await client.read_gatt_char(META_UUID))
    pct_x100 = struct.unpack("<H", pct_raw[:2])[0] if len(pct_raw) >= 2 else 0
    adc = struct.unpack("<H", adc_raw[:2])[0] if len(adc_raw) >= 2 else 0
    seq = struct.unpack("<H", meta[:2])[0] if len(meta) >= 2 else 0
    proto = meta[2] if len(meta) >= 3 else 0
    try:
        fw = bytes(await client.read_gatt_char(OTA_VER_UUID)).decode(errors="replace")
    except Exception:
        fw = "unknown"
    return {
        "pct_x100": pct_x100,
        "pct": pct_x100 / 100.0,
        "raw_adc": adc,
        "seq": seq,
        "proto": proto,
        "fw": fw,
    }


async def do_report(cfg, node):
    async with BleakClient(node.address, timeout=15) as client:
        info = await read_bridge(client)
        epoch = int(time.time())
        await client.write_gatt_char(ACK_UUID, struct.pack("<I", epoch), response=True)
        log(f"[REPORT] {node.name} [{node.address}] "
            f"moisture={info['pct']:.2f}% raw={info['raw_adc']} "
            f"seq={info['seq']} fw={info['fw']} -> ACK utc={epoch}")
    # 断开后节点立即深睡；HA 推送放在断开之后，避免占用连接时长
    push_ha(cfg, info["pct"], {
        "raw_adc": info["raw_adc"],
        "seq": info["seq"],
        "firmware": info["fw"],
        "ble_address": node.address,
        "last_sync_utc": epoch,
    })
    return info["seq"]


def unpack_status(raw):
    if len(raw) < 10:
        return None
    return struct.unpack("<BIIB", raw[:10])


async def do_ota(cfg, node, path):
    with open(path, "rb") as f:
        fw = f.read()
    size, crc = len(fw), zlib.crc32(fw) & 0xFFFFFFFF
    if size == 0 or size > MAX_OTA_SIZE:
        raise ValueError(f"bad firmware size: {size}")
    done = path + f".done.{int(time.time())}"
    failed = path + f".failed.{int(time.time())}"

    async with BleakClient(node.address, timeout=20) as client:
        # 让节点保持唤醒 15 分钟，即使它只是定时唤醒的 60 秒窗口
        await client.write_gatt_char(ACK_UUID, b"\x02", response=True)
        log(f"[OTA] keep-awake granted, MTU={client.mtu_size}")
        chunk = max(20, min(client.mtu_size - 3, 497))
        st = unpack_status(await client.read_gatt_char(OTA_CTRL_UUID))
        if st is None or st[0] != 0:
            raise RuntimeError(f"device not idle for OTA: {st}")
        await client.write_gatt_char(OTA_CTRL_UUID, b"\x01" + struct.pack("<II", size, crc), response=True)
        st = unpack_status(await client.read_gatt_char(OTA_CTRL_UUID))
        if st is None or st[0] != 1:
            raise RuntimeError(f"OTA start failed: {st}")

        log(f"[OTA] uploading {size} bytes crc={crc:08X} chunk={chunk}")
        t0 = time.time()
        sent = 0
        total = (size + chunk - 1) // chunk
        for i in range(total):
            part = fw[sent:sent + chunk]
            await client.write_gatt_char(OTA_DATA_UUID, part, response=True)
            sent += len(part)
            if (i + 1) % 50 == 0 or sent == size:
                rate = sent / max(time.time() - t0, 0.01) / 1024
                log(f"[OTA]   {sent}/{size} bytes ({i+1}/{total}, {rate:.1f} KB/s)", flush=True)

        await client.write_gatt_char(OTA_CTRL_UUID, b"\x02", response=True)
        st = unpack_status(await client.read_gatt_char(OTA_CTRL_UUID))
        log(f"[OTA] commit status: {st}")
        if st is None or st[0] != 2:
            raise RuntimeError(f"OTA commit failed: {st}")
        log(f"[OTA] OK in {time.time() - t0:.1f}s, node reboots in ~1.5s")

    os.replace(path, done)
    log(f"[OTA] firmware archived to {done}")


async def run(cfg):
    log("[INIT] Soil BLE bridge started "
        f"(mac={cfg['soil_mac'] or 'auto'}, entity={cfg['entity_id']}, ota={cfg['ota_file']})")
    while True:
        try:
            if os.path.isfile(cfg["ota_file"]):
                log(f"[OTA] pending firmware found: {cfg['ota_file']}")
                node = None
                for _ in range(24):  # 最多等 4 分钟，期间节点醒来即可刷
                    node = await find_node(cfg)
                    if node:
                        break
                    await asyncio.sleep(10)
                if node:
                    try:
                        await do_ota(cfg, node, cfg["ota_file"])
                    except Exception as e:
                        log(f"[OTA] failed: {type(e).__name__}: {e}")
                        os.replace(cfg["ota_file"], cfg["ota_file"] +
                                   f".failed.{int(time.time())}")
                continue

            node = await find_node(cfg)
            if node:
                try:
                    await do_report(cfg, node)
                except Exception as e:
                    log(f"[REPORT] failed: {type(e).__name__}: {e}")
            else:
                log("[SCAN] no node advertising (sleeping), retrying...")
            await asyncio.sleep(cfg["idle_delay"])
        except asyncio.CancelledError:
            raise
        except Exception as e:
            log(f"[MAIN] {type(e).__name__}: {e}")
            await asyncio.sleep(cfg["idle_delay"])


def main():
    cfg = load_config()
    try:
        asyncio.run(run(cfg))
    except KeyboardInterrupt:
        print("\n[INIT] stopped", flush=True)


if __name__ == "__main__":
    main()
SOIL_EOF

chmod a+x "$DIR/run.sh"
echo "DONE. Go to HA: Settings > Add-ons > Store > menu > Check for updates > Local add-ons > Soil BLE Bridge > Install & Start"
