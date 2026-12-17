# -*- coding: utf-8 -*-
"""Live 160x120 grayscale preview from ESP32-S3 over its USB-UART (CH340).

Firmware sends frames only while commanded 'S': 24-byte little-endian header
'CAM1', u16 width, u16 height, u32 seq, u32 esp_ms, u32 len, u32 checksum,
then len bytes GRAY8 (2x2 average of the QVGA sensor frame).
"""
import argparse
import os
import struct
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import serial

HEADER = struct.Struct("<4sHHIIII")
MAGIC = b"CAM1"


def checksum(raw):
    value = 0
    for b in raw:
        value = ((value << 5) - value + b) & 0xFFFFFFFF
    return value


def main(args):
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    buf = bytearray()
    count = 0
    first_host = None
    last_stats = time.monotonic()
    save_dir = Path(args.save_dir) if args.save_dir else None
    if save_dir:
        save_dir.mkdir(parents=True, exist_ok=True)
    try:
        ser.reset_input_buffer()
        ser.write(b"Q")
        time.sleep(0.05)
        ser.reset_input_buffer()
        ser.write(b"S")
        start = time.monotonic()
        while True:
            if args.frames and count >= args.frames:
                break
            if args.duration and time.monotonic() - start >= args.duration:
                break
            data = ser.read(4096)
            if data:
                buf.extend(data)
            while True:
                pos = buf.find(MAGIC)
                if pos < 0:
                    if len(buf) > 3:
                        del buf[:-3]
                    break
                if pos:
                    del buf[:pos]
                if len(buf) < HEADER.size:
                    break
                magic, width, height, seq, esp_ms, length, claimed = HEADER.unpack_from(buf)
                if width != 160 or height != 120 or length != width * height:
                    del buf[0]
                    continue
                need = HEADER.size + length
                if len(buf) < need:
                    break
                raw = bytes(buf[HEADER.size:need])
                del buf[:need]
                actual = checksum(raw)
                if actual != claimed:
                    print("checksum mismatch seq=%d claimed=%08X actual=%08X" % (seq, claimed, actual))
                    continue
                now = time.monotonic()
                if first_host is None:
                    first_host = now
                count += 1
                image = np.frombuffer(raw, dtype=np.uint8).reshape(height, width)
                if save_dir:
                    cv2.imwrite(str(save_dir / ("frame_%04d.png" % count)), image)
                if args.window:
                    shown = cv2.resize(image, (width * args.scale, height * args.scale),
                                        interpolation=cv2.INTER_NEAREST)
                    cv2.imshow("ESP32 camera preview - q to stop", shown)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("q"), 27):
                        break
                if now - last_stats >= 0.5 or count == 1:
                    fps = (count - 1) / (now - first_host) if count > 1 else 0.0
                    print("frame seq=%d %dx%d len=%d mean=%.1f fps=%.1f"
                          % (seq, width, height, length, float(image.mean()), fps), flush=True)
                    last_stats = now
                if args.frames and count >= args.frames:
                    break
        elapsed = time.monotonic() - start
        fps = (count - 1) / (time.monotonic() - first_host) if count > 1 else 0.0
        print("received %d frames in %.2f s, steady avg %.2f fps" % (count, elapsed, fps))
        return 0 if count else 1
    finally:
        try:
            ser.write(b"Q")
            ser.flush()
            time.sleep(0.1)
        except Exception:
            pass
        ser.close()
        if args.window:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=os.environ.get("CAR_USB_PORT"),
                        help="ESP32 CH340 USB-UART port; or set CAR_USB_PORT")
    parser.add_argument("--baud", type=int, default=1500000)
    parser.add_argument("--frames", type=int, default=0, help="stop after N frames; 0 = unlimited")
    parser.add_argument("--duration", type=float, default=0, help="stop after seconds; 0 = unlimited")
    parser.add_argument("--save-dir", default=None)
    parser.add_argument("--window", action="store_true",
                        help="desktop preview; needs a GUI-enabled cv2 build and display")
    parser.add_argument("--scale", type=int, default=4)
    try:
        args = parser.parse_args()
        if not args.port:
            parser.error("specify --port COMx or set CAR_USB_PORT")
        raise SystemExit(main(args))
    except KeyboardInterrupt:
        raise SystemExit(130)
