# -*- coding: utf-8 -*-
"""通过 BLE 连接 ESP32 桥，向 STM32 发送控制台命令（上位机版）

用法:  python ble_cli.py <命令1> [命令2] ...
例:    python ble_cli.py pose
       python ble_cli.py imu
"""
import asyncio
import os
import sys

from bleak import BleakClient, BleakScanner

if __package__:
    from .ble_send import send_chunked
else:
    from ble_send import send_chunked

DEVICE_NAME = "STM32-JOG"
UUID_RX = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
UUID_TX = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"


async def find_device(timeout=12.0):
    address = os.environ.get("CAR_BLE_ADDRESS")
    if not address:
        raise SystemExit("Set CAR_BLE_ADDRESS to the intended robot")
    dev = await BleakScanner.find_device_by_address(address, timeout=timeout)
    if dev and dev.name == DEVICE_NAME:
        return dev
    return None


async def main():
    dev = await find_device()
    if dev is None:
        print("❌ 没找到 " + DEVICE_NAME)
        return 1

    rx_data = bytearray()

    def on_tx(_ch, data):
        rx_data.extend(data)

    client = BleakClient(dev, timeout=25.0)
    try:
        await client.connect()
    except Exception as e:
        print("连接失败:", type(e).__name__, e)
        return 1

    try:
        print("已连接  MTU=%d" % client.mtu_size)
        try:
            await client.start_notify(UUID_TX, on_tx)
        except Exception as e:
            print("通知订阅失败（不影响发命令）:", type(e).__name__)
        await asyncio.sleep(0.4)

        cmds = sys.argv[1:] if len(sys.argv) > 1 else ["pose"]
        for c in cmds:
            try:
                await send_chunked(client, UUID_RX, c, wait=0)
                print(">> %s" % c)
            except Exception as e:
                print("发送失败:", type(e).__name__, e)
                break
            await asyncio.sleep(1.0)

        await asyncio.sleep(1.5)
    finally:
        try:
            await client.stop_notify(UUID_TX)
        except Exception:
            pass
        try:
            await client.disconnect()
        except Exception:
            pass

    if rx_data:
        print("\n=== 回传数据 ===")
        print(rx_data.decode("utf-8", "replace"))
    else:
        print("\n（没有回传 — 检查 GPIO7 <- PA9）")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(asyncio.run(main()))
    except KeyboardInterrupt:
        raise SystemExit(130)
