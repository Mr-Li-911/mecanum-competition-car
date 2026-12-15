#!/usr/bin/env python3
"""Host-only checks for the command builder and reply parsing; no BLE access."""
from gimbal_ramp import (make_plan, ramp_ack_matches, start_ack_matches,
                         status_matches)


def raises(fn, *args):
    try:
        fn(*args)
    except ValueError:
        return
    raise AssertionError("expected ValueError for %r" % (args,))


commands, effective_ms = make_plan(1, 500, 2500, 10000)
assert commands == ("J U 1 500", "J M 1 2500 10000")
assert effective_ms == 10000

# Firmware rounds the requested duration up to whole 20 ms PWM frames.
assert make_plan(3, 1500, 2500, 20)[1] == 20
assert make_plan(2, 2500, 500, 1 + 20)[1] == 40
assert make_plan(1, 500, 500, 60000)[1] == 60000

for args in [(0, 500, 2500, 1000), (4, 500, 2500, 1000),
             (1, 499, 2500, 1000), (1, 500, 2501, 1000),
             (1, 500, 2500, 19), (1, 500, 2500, 60001)]:
    raises(make_plan, *args)

# Real reply shapes from the STM32 console.
assert start_ack_matches("J U 1 500\r\n[J1] 0deg 500us\r\n> ", 1, 500)
assert not start_ack_matches("[J1] 0deg 500us", 2, 500)
assert not start_ack_matches("[错误] J 通道/参数越界或格式错误，J S 查范围，? 查用法", 1, 500)
assert ramp_ack_matches("J M 1 2500 10000\r\n[J1] RAMP 2500us 10000ms\r\n> ",
                        1, 2500, 10000)
assert not ramp_ack_matches("[J1] RAMP 2500us 10000ms", 1, 2500, 10020)
assert status_matches("[J1 云台] 270deg 2500us 500..2500 C=1500 输出\r\n", 1, 2500)
assert status_matches("[J1 云台] 0deg 500us 500..2500 C=1500 输出\r\n", 1, 500)
assert not status_matches("[J1 云台] 0deg 501us 500..2500 C=1500 输出", 1, 500)
assert not status_matches("[J1 云台] 0deg 500us 500..2500 C=1500 输出", 2, 500)

# A target being a prefix of another pulse must not count as a match.
assert not ramp_ack_matches("[J1] RAMP 25000us 10000ms", 1, 2500, 10000)

print("PASS: gimbal_ramp plan validation, duration rounding and console replies")
