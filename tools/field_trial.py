"""STM32 supervised one-leg field trials. Default read-only. No automatic retry."""
import argparse
import os
import asyncio
import contextlib
import re
import time
from pathlib import Path

from bleak import BleakClient, BleakScanner

RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
ADDR = os.environ.get("CAR_BLE_ADDRESS")
REPORT = re.compile(r"\[TRIAL\] (\w+) ([TXY-]) (-?\d+) x=(-?\d+) y=(-?\d+) h10=(-?\d+) imu=([01]) rpm=(-?\d+),(-?\d+),(-?\d+),(-?\d+) t=(\d+)$")


class Link:
    def __init__(self, client, output):
        self.client, self.output = client, output
        self.buf = bytearray()
        self.queue = asyncio.Queue()
        self.started = time.monotonic()

    def log(self, line):
        record = f"{time.monotonic()-self.started:8.3f} {line}"
        print(record, flush=True)
        print(record, file=self.output, flush=True)

    def notify(self, ch, part):
        self.buf.extend(part)
        while b'\n' in self.buf:
            raw, _, self.buf = self.buf.partition(b'\n')
            line = raw.decode("utf-8", "replace").strip()
            if not line:
                continue
            self.log(line)
            if "[TRIAL]" in line:
                self.queue.put_nowait(REPORT.search(line))

    async def write(self, cmd):
        self.log(">> "+cmd)
        await asyncio.wait_for(self.client.write_gatt_char(RX, (cmd+'\n').encode(), response=True), 0.8)

    async def reply(self, cmd, timeout=1.2):
        await self.write(cmd)
        m = await asyncio.wait_for(self.queue.get(), timeout)
        if not m:
            raise RuntimeError("Rejected command or malformed report")
        return m.groups()

    @staticmethod
    def stopped(row):
        if row[0]=="RUN" or any(int(r) for r in row[7:11]) or row[6]!="1":
            raise RuntimeError("Need stopped wheels and valid IMU")

    async def trial(self, axis, value, zero=False):
        before = await self.reply("trial")
        self.stopped(before)
        if zero:
            await self.write("zero")
            await asyncio.sleep(0.18)
        # Check round trips while stationary before arming the single leg.
        last = None
        for i in range(6):
            start = time.monotonic()
            row = await self.reply("trial ping", 0.25)
            self.stopped(row)
            if zero and (row[3:5]!=("0","0") or abs(int(row[5]))>5):
                raise RuntimeError("Zero check failed")
            if time.monotonic()-start > 0.22 or row[-1]==last:
                raise RuntimeError("Stale or slow BLE response")
            last = row[-1]
            if i<5:
                await asyncio.sleep(0.08)
        done=False
        try:
            row=await self.reply(f"trial {axis} {value}", 0.32)
            if row[:3]!=("RUN",axis,str(value)):
                raise RuntimeError("No matching start")
            deadline = time.monotonic()+32
            while row[0]=="RUN":
                if time.monotonic()>deadline:
                    raise TimeoutError("Trial deadline")
                await asyncio.sleep(0.095)
                prev=row[-1]
                if not self.queue.empty():
                    m=self.queue.get_nowait()
                    if not m:
                        raise RuntimeError("Bad report")
                    row=m.groups()
                else:
                    row=await self.reply("trial ping",0.25)
                if row[1:3]!=(axis,str(value)) or (row[-1]==prev and row[0]=="RUN"):
                    raise RuntimeError("Unexpected reply")
            if row[0]!="DONE":
                raise RuntimeError("Stopped: "+row[0])
            self.stopped(row)
            done=True
        finally:
            if not done:
                with contextlib.suppress(Exception):
                    await self.write("S")
                    await asyncio.sleep(0.45)
        await asyncio.sleep(0.3)
        await self.write("trial")
        await asyncio.sleep(0.4)
        await self.write("t")
        await asyncio.sleep(1.0)


async def main(args):
    dev=await BleakScanner.find_device_by_address(args.address, timeout=10)
    if not dev or dev.name!="STM32-JOG":
        raise RuntimeError("Target STM32-JOG unavailable at "+args.address)
    path=Path(__file__).resolve().parents[1]/"logs"/time.strftime("field_%Y%m%d_%H%M%S.log")
    path.parent.mkdir(exist_ok=True)
    print(path)
    with path.open("x",encoding="utf-8") as out:
        async with BleakClient(dev, timeout=15) as client:
            link=Link(client,out)
            link.log(f"{dev.name} {dev.address} start={args.start}")
            await client.start_notify(TX,link.notify)
            await asyncio.sleep(0.4)
            if args.move:
                await link.trial(args.move[0],int(args.move[1]),args.zero)
            else:
                state=await link.reply("trial")
                await link.write("imu")
                await asyncio.sleep(0.8)
                if args.scan:
                    if state[0]=="RUN" or any(int(r) for r in state[7:11]):
                        raise RuntimeError("Stop before scanning")
                    await link.write("cam?")
                    await asyncio.sleep(0.4)
                    await link.write("qr scan")
                    for i in range(9):
                        await asyncio.sleep(1)
                        await link.write("trial")
                        if i in (2,5,8):
                            await asyncio.sleep(0.3)
                            await link.write("cam?")
                    await asyncio.sleep(0.4)
                    await link.write("qr")
                    await asyncio.sleep(0.6)
                await link.write("t")
                await asyncio.sleep(1.2)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--address",default=ADDR)
    p.add_argument("--start",choices=(1,2),type=int)
    p.add_argument("--zero",action="store_true")
    mode=p.add_mutually_exclusive_group()
    mode.add_argument("--move",nargs=2,metavar=("X/Y/T","amount"))
    mode.add_argument("--scan",action="store_true")
    a=p.parse_args()
    if not a.address:
        p.error("Set --address or CAR_BLE_ADDRESS to the intended robot")
    if a.move:
        axis,n=a.move
        if not a.start or axis not in ("X","Y","T") or not re.fullmatch(r"-?\d{1,4}",n) or not 0<abs(int(n))<=(180 if axis=="T" else 2000):
            p.error("Specify --start 1 or 2 and one nonzero axis request within limits")
    elif a.zero:
        p.error("--zero requires a movement request")
    asyncio.run(main(a))
