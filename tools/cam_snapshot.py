# -*- coding: utf-8 -*-
"""Request one raw grayscale frame from ESP32-S3 (debug firmware `cam!`) and save PNG."""
import argparse
import asyncio
import re
import sys
import time
from pathlib import Path

from bleak import BleakClient
from PIL import Image

from ble_cli import UUID_RX, UUID_TX, find_device
from ble_send import send_chunked

HEADER = re.compile(rb"\[IMG\] GRAY8 (\d+)x(\d+) LEN=(\d+) SUM=([0-9A-F]{8})\r\n")
END = b"\r\n[IMG_END]\r\n"


def checksum(data):
    value = 0
    for b in data:
        value = ((value << 5) - value + b) & 0xFFFFFFFF
    return value


async def main(args):
    dev = await find_device()
    if dev is None:
        print("没有找到 STM32-JOG")
        return 1
    buf = bytearray()
    changed = asyncio.Event()

    def on_tx(_ch, data):
        buf.extend(data)
        changed.set()

    client = BleakClient(dev, timeout=25.0)
    await client.connect()
    try:
        print("已连接，MTU=%d；请求 cam!" % client.mtu_size)
        await client.start_notify(UUID_TX, on_tx)
        await asyncio.sleep(0.4)
        await send_chunked(client, UUID_RX, "cam!", wait=0.0)
        loop = asyncio.get_running_loop()
        deadline = loop.time() + args.timeout
        header = None
        need = 0
        while loop.time() < deadline:
            header = HEADER.search(buf)
            if header:
                w, h, length = (int(header.group(i)) for i in range(1, 4))
                need = header.end() + length + len(END)
                if len(buf) >= need:
                    break
            elif b"[IMG] NO_FRAME" in buf:
                print("ESP32 返回 NO_FRAME")
                return 2
            changed.clear()
            try:
                await asyncio.wait_for(changed.wait(), timeout=min(0.5, max(0.01, deadline - loop.time())))
            except asyncio.TimeoutError:
                pass
        if not header:
            print("没有收到图像头。当前 ESP32 固件可能不支持 cam!。回传前256字节：", bytes(buf[:256]))
            return 3
        if len(buf) < need:
            print("图像传输不完整：收到头 %s，总缓冲 %d，需要 %d 字节" % (header.group(0), len(buf), need))
            return 4
        w, h, length, claimed = (int(header.group(i), 16 if i == 4 else 10) for i in range(1, 5))
        raw = bytes(buf[header.end():header.end() + length])
        tail = bytes(buf[header.end() + length:need])
        if tail != END:
            print("尾标记不匹配：", tail[:40])
            return 5
        actual = checksum(raw)
        if actual != claimed:
            print("校验不匹配：header=%08X actual=%08X" % (claimed, actual))
            return 6
        if w * h != length:
            print("尺寸与长度不符：%dx%d len=%d" % (w, h, length))
            return 7
        image = Image.frombytes("L", (w, h), raw)
        out = Path(args.output) if args.output else Path(__file__).resolve().parents[1] / "output" / (
            "camera_snapshot_" + time.strftime("%Y%m%d_%H%M%S") + ".png")
        out.parent.mkdir(parents=True, exist_ok=True)
        image.save(out)
        print("已保存 %s：%dx%d GRAY8，%d 字节，SUM=%08X" % (out, w, h, length, actual))
        return 0
    finally:
        try:
            await client.stop_notify(UUID_TX)
        except Exception:
            pass
        try:
            await client.disconnect()
        except Exception:
            pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default=None)
    parser.add_argument("--timeout", type=float, default=20.0)
    try:
        raise SystemExit(asyncio.run(main(parser.parse_args())))
    except KeyboardInterrupt:
        raise SystemExit(130)
