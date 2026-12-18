"""Text console for the STM32 over the ESP32 CH340 USB port.

The CH340 port runs at 1.5 Mbaud and carries both the optional camera preview
and the STM32 console. Sending 0x01 starts the preview, 0x02 stops it; every
other byte is forwarded to the STM32 as if typed. With the preview off the
STM32 output is echoed back on this port.

Usage:
    python tools/console.py "step"
    python tools/console.py --lines "step reset" "step mark 27484" "step"
"""
import argparse
import sys
import time

import serial


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM19")
    parser.add_argument("--baud", type=int, default=1500000)
    parser.add_argument("--wait", type=float, default=0.6,
                        help="seconds to collect output after each line")
    parser.add_argument("--total", type=float, default=1.2,
                        help="extra seconds to keep listening at the end")
    parser.add_argument("lines", nargs="*")
    args = parser.parse_args()
    if not args.lines:
        parser.error("give at least one console line")

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    try:
        # Release the CH340 auto-reset lines so the ESP32 keeps running.
        ser.dtr = False
        ser.rts = False
        time.sleep(0.2)
        ser.write(b"\x02")          # make sure the preview is off
        time.sleep(0.1)
        ser.reset_input_buffer()
        for line in args.lines:
            ser.write(line.encode() + b"\r")
            ser.flush()
            out = bytearray()
            deadline = time.monotonic() + args.wait
            while time.monotonic() < deadline:
                data = ser.read(4096)
                if data:
                    out += data
                    deadline = max(deadline, time.monotonic() + 0.08)
            _emit(out)
        end = time.monotonic() + args.total
        extra = bytearray()
        while time.monotonic() < end:
            data = ser.read(4096)
            if data:
                extra += data
                end = max(end, time.monotonic() + 0.1)
        _emit(extra)
        return 0
    finally:
        ser.close()


def _text(raw):
    """Decode the GBK console stream, keeping line endings readable."""
    return raw.decode("gbk", "replace").encode("utf-8", "replace")


def _emit(raw):
    sys.stdout.buffer.write(_text(raw))
    sys.stdout.buffer.flush()


if __name__ == "__main__":
    raise SystemExit(main())
