# -*- coding: utf-8 -*-
"""让 STM32 本地定时器执行舵机 S 曲线，不通过 BLE 逐点遥控。

需要带 J M 命令的 STM32 固件。J M 只接受已经输出的通道，因此本工具先发
J U 把通道置于起点脉宽，再发一条 J M；此后每 20 ms 的插值由主控独立完成。

现场环境变量 CAR_BLE_ADDRESS 指定要操作的机器人，和 ble_cli.py 一致。

例：
  python tools/gimbal_ramp.py --start-us 500 --target-us 2500 --duration-ms 10000
  python tools/gimbal_ramp.py --start-us 2500 --target-us 500 --duration-ms 10000 --release
"""
import argparse
import asyncio
import re
import sys

from bleak import BleakClient

if __package__:
    from .ble_cli import UUID_RX, UUID_TX, find_device
    from .ble_send import send_chunked
else:
    from ble_cli import UUID_RX, UUID_TX, find_device
    from ble_send import send_chunked

SERVO_COUNT = 3
MIN_PULSE_US = 500
MAX_PULSE_US = 2500
MIN_DURATION_MS = 20
MAX_DURATION_MS = 60000
PWM_FRAME_MS = 20


def make_plan(channel, start_us, target_us, duration_ms):
    """Validate inputs and return (commands, firmware-rounded duration in ms)."""
    if channel not in range(1, SERVO_COUNT + 1):
        raise ValueError("channel must be 1..3")
    if not MIN_PULSE_US <= start_us <= MAX_PULSE_US:
        raise ValueError("start pulse must be 500..2500 us")
    if not MIN_PULSE_US <= target_us <= MAX_PULSE_US:
        raise ValueError("target pulse must be 500..2500 us")
    if not MIN_DURATION_MS <= duration_ms <= MAX_DURATION_MS:
        raise ValueError("duration must be 20..60000 ms")
    frames = (duration_ms + PWM_FRAME_MS - 1) // PWM_FRAME_MS
    commands = (
        "J U %d %d" % (channel, start_us),
        "J M %d %d %d" % (channel, target_us, duration_ms),
    )
    return commands, frames * PWM_FRAME_MS


def _normalise(text):
    return text.replace("\r", "")


def start_ack_matches(text, channel, start_us):
    pattern = r"\[J%d\]\s+\d+deg\s+%dus\b" % (channel, start_us)
    return re.search(pattern, _normalise(text)) is not None


def ramp_ack_matches(text, channel, target_us, duration_ms):
    pattern = r"\[J%d\]\s+RAMP\s+%dus\s+%dms\b" % (channel, target_us, duration_ms)
    return re.search(pattern, _normalise(text)) is not None


def status_matches(text, channel, pulse_us):
    pattern = r"\[J%d [^\]]+\]\s+\d+deg\s+%dus\s+" % (channel, pulse_us)
    return re.search(pattern, _normalise(text)) is not None


async def send_read(client, received, command, wait):
    before = len(received)
    await send_chunked(client, UUID_RX, command, wait=wait)
    return bytes(received[before:]).decode("utf-8", "replace")


async def run(args):
    try:
        commands, effective_ms = make_plan(
            args.channel, args.start_us, args.target_us, args.duration_ms)
    except ValueError as exc:
        print("参数错误:", exc)
        return 2

    dev = await find_device()
    if dev is None:
        print("没有找到指定的 STM32-JOG，请检查 CAR_BLE_ADDRESS")
        return 1

    received = bytearray()

    def on_tx(_ch, data):
        received.extend(data)

    client = BleakClient(dev, timeout=25.0)
    await client.connect()
    try:
        print("已连接  MTU=%d" % client.mtu_size)
        await client.start_notify(UUID_TX, on_tx)
        await asyncio.sleep(0.4)

        reply = await send_read(client, received, commands[0], 0.3)
        print(">>", commands[0])
        print(reply.strip())
        if not start_ack_matches(reply, args.channel, args.start_us):
            print("起点脉宽未被接受，未下发 J M。检查通道标定范围和现场余量。")
            return 3

        reply = await send_read(client, received, commands[1], 0.3)
        print(">>", commands[1])
        print(reply.strip())
        if not ramp_ack_matches(reply, args.channel, args.target_us, args.duration_ms):
            print("本地斜坡未被接受。确认固件含 J M、通道已输出且参数在已标定范围内。")
            return 4

        print("STM32 已接管斜坡：约 %.1f s（50 Hz，本地定时）。BLE 断开不影响本次运行。"
              % (effective_ms / 1000.0))
        await asyncio.sleep(effective_ms / 1000.0 + 0.25)

        reply = await send_read(client, received, "J S", 0.4)
        print(reply.strip())
        if not status_matches(reply, args.channel, args.target_us):
            print("到位回读与目标脉宽不一致，保留输出状态，请现场核查。")
            return 5
        print("回读确认目标脉宽 %d us。" % args.target_us)

        if args.release:
            reply = await send_read(client, received, "J R %d" % args.channel, 0.4)
            print(">> J R %d" % args.channel)
            print(reply.strip())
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


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--channel", type=int, default=1, help="舵机通道 1..3，默认 1 云台")
    parser.add_argument("--start-us", type=int, required=True, help="已确认安全的起点脉宽 us")
    parser.add_argument("--target-us", type=int, required=True, help="目标脉宽 us")
    parser.add_argument("--duration-ms", type=int, default=10000, help="期望时长 20..60000 ms")
    parser.add_argument("--release", action="store_true", help="到位回读后发 J R 释放该通道")
    return asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n若已收到 RAMP 回执，斜坡仍在 STM32 本地继续；重连后用 J S 查看，J R 释放。")
        raise SystemExit(130)
