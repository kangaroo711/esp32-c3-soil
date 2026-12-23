#!/usr/bin/env python3
"""
土壤湿度节点 —— BLE OTA 刷机脚本（一次性运行，无需常驻）

用法：
    python3 soil_ota.py /path/to/firmware.bin
    python3 soil_ota.py --check                 # 只查看节点当前固件版本
    python3 soil_ota.py firmware.bin --mac 7C:0C:5F:75:50:FE

依赖：
    pip3 install bleak

前置条件：
    节点必须处于广播窗口内（按一下板子上的 RST 键可获得 15 分钟窗口）。
    首次使用需先用 USB 烧录带 OTA 功能的固件，之后才能用本脚本升级。
"""
import argparse
import asyncio
import struct
import sys
import time
import zlib

from bleak import BleakClient, BleakScanner

SVC_UUID = "8ba3a1c0-5d3f-4a5e-9b1a-2c4d6e8f0a11"
CTRL_UUID = "8ba3a1c5-5d3f-4a5e-9b1a-2c4d6e8f0a11"
DATA_UUID = "8ba3a1c6-5d3f-4a5e-9b1a-2c4d6e8f0a11"
VER_UUID = "8ba3a1c7-5d3f-4a5e-9b1a-2c4d6e8f0a11"

MAX_SIZE = 1150 * 1024
STATE_NAME = {0: "idle", 1: "receiving", 2: "success", 3: "error"}


def unpack_status(raw: bytes):
    if len(raw) < 10:
        return None
    state, written, expected, err = struct.unpack("<BIIB", raw[:10])
    return state, written, expected, err


async def find_node(mac: str, timeout: float):
    devices = await BleakScanner.discover(timeout=timeout)
    if mac:
        mac = mac.upper()
        for d in devices:
            if d.address.upper() == mac:
                return d
    else:
        for d in devices:
            if d.name and d.name.startswith("Soil-C3"):
                return d
    return None


async def run(args):
    print("scanning for Soil-C3 node...")
    node = await find_node(args.mac, args.scan_timeout)
    if node is None:
        print("ERROR: node not found. Press RST on the board and retry within 15 min.")
        return 1

    print(f"found: {node.name} [{node.address}]")
    async with BleakClient(node.address, timeout=args.connect_timeout) as client:
        mtu = client.mtu_size
        chunk = max(20, min(mtu - 3, 497))
        print(f"connected, MTU={mtu}, chunk={chunk} bytes")

        ver = bytes(await client.read_gatt_char(VER_UUID)).decode(errors="replace")
        print(f"current firmware: {ver}")

        if args.check:
            st = unpack_status(await client.read_gatt_char(CTRL_UUID))
            print("ota status:", st)
            return 0

        with open(args.firmware, "rb") as f:
            fw = f.read()
        size = len(fw)
        crc = zlib.crc32(fw) & 0xFFFFFFFF
        print(f"firmware: {args.firmware}  size={size}  crc32={crc:08X}")

        if size == 0 or size > MAX_SIZE:
            print(f"ERROR: firmware size must be 1..{MAX_SIZE} bytes")
            return 1
        if chunk <= 20:
            print("WARNING: MTU not negotiated, transfer will be slow")

        # 1. 开始 OTA
        start_payload = b"\x01" + struct.pack("<II", size, crc)
        await client.write_gatt_char(CTRL_UUID, start_payload, response=True)
        st = unpack_status(await client.read_gatt_char(CTRL_UUID))
        if st is None or st[0] != 1:
            print(f"ERROR: failed to start OTA, status={st}")
            return 1

        # 2. 分片写入
        t0 = time.time()
        sent = 0
        total = (size + chunk - 1) // chunk
        for i in range(total):
            part = fw[sent:sent + chunk]
            await client.write_gatt_char(DATA_UUID, part, response=True)
            sent += len(part)
            if (i + 1) % 50 == 0 or sent == size:
                speed = sent / max(time.time() - t0, 0.01) / 1024
                print(f"  {sent}/{size} bytes ({(i + 1)}/{total} pkts, {speed:.1f} KB/s)",
                      flush=True)

        # 3. 校验并提交
        await client.write_gatt_char(CTRL_UUID, b"\x02", response=True)
        st = unpack_status(await client.read_gatt_char(CTRL_UUID))
        print("commit status:", st)
        if st is None or st[0] != 2:
            print("ERROR: OTA commit failed. Node keeps old firmware (rollback safe).")
            return 1

        elapsed = time.time() - t0
        print(f"OTA OK in {elapsed:.1f}s. Node will reboot in ~1.5s.")
        return 0


def main():
    ap = argparse.ArgumentParser(description="BLE OTA for Soil-C3 sensor")
    ap.add_argument("firmware", nargs="?", help="path to firmware.bin")
    ap.add_argument("--mac", default="", help="BLE MAC address (optional, auto-detect by name)")
    ap.add_argument("--check", action="store_true", help="only read current firmware version")
    ap.add_argument("--scan-timeout", type=float, default=10.0)
    ap.add_argument("--connect-timeout", type=float, default=15.0)
    args = ap.parse_args()

    if not args.check and not args.firmware:
        ap.error("firmware path is required unless --check is used")

    try:
        rc = asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\ninterrupted")
        rc = 130
    except Exception as e:
        print(f"ERROR: {type(e).__name__}: {e}")
        rc = 1
    sys.exit(rc)


if __name__ == "__main__":
    main()
