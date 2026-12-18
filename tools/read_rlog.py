"""Parse the ESP32 route log dumped from flash.

Dump it first (1 MB at 0x300000):

    esptool --chip esp32s3 -p COM19 read_flash 0x300000 0x100000 rlog.bin
    python tools/read_rlog.py rlog.bin

Records are 4-byte magic 'RLOG', u16 length, u16 CRC16-CCITT, then the text
padded to four bytes. Damaged records from a power loss are skipped.
"""
import struct
import sys
from pathlib import Path

MAGIC = b'RLOG'


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def records(blob):
    at = 0
    while at + 8 <= len(blob):
        if blob[at:at + 4] != MAGIC:
            at += 4
            continue
        length, crc = struct.unpack_from('<HH', blob, at + 4)
        padded = (length + 3) & ~3
        end = at + 8 + padded
        if length > 200 or end > len(blob):
            at += 4
            continue
        text = blob[at + 8:at + 8 + length]
        if crc16(text) == crc:
            yield text.decode('utf-8', 'replace')
            at = end
        else:
            at += 4


def main():
    if len(sys.argv) != 2:
        raise SystemExit(__doc__)
    blob = Path(sys.argv[1]).read_bytes()
    count = 0
    for line in records(blob):
        print(line)
        count += 1
    print(f'--- {count} records from {len(blob)} bytes', file=sys.stderr)


if __name__ == '__main__':
    main()
