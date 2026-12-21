"""One-shot BLE launcher for the two autonomous 21-leg routes."""
import argparse
import asyncio

from bleak import BleakClient

if __package__:
    from .ble_cli import find_device, UUID_RX, UUID_TX
else:
    from ble_cli import find_device, UUID_RX, UUID_TX


async def supervise(client, start, stop):
    incoming = bytearray()
    reports = asyncio.Queue()

    def receive(_, chunk):
        incoming.extend(chunk)
        while b'\n' in incoming:
            line, _, tail = incoming.partition(b'\n')
            incoming[:] = tail
            text = line.decode('utf-8', 'replace').strip()
            if text.startswith('#R11,') or '[R11] REJECTED' in text:
                reports.put_nowait(text)

    async def send(command):
        await asyncio.wait_for(client.write_gatt_char(
            UUID_RX, (command + '\n').encode('ascii'), response=False), 0.25)

    async def next_report(timeout=1.5):
        return await asyncio.wait_for(reports.get(), timeout)

    if stop:
        await send('S')
        return
    await client.start_notify(UUID_TX, receive)
    if not start:
        await send('r11?')
        print(await next_report(), flush=True)
        return

    # One arm request only. Losing BLE after this point must not stop the STM32.
    await send('r11 auto')
    line = await next_report()
    if '[R11] REJECTED' in line:
        raise RuntimeError(line)
    fields = line.split(',', 5)
    if len(fields) < 3 or fields[1] != 'ARMED':
        raise RuntimeError('Unexpected startup response: ' + line)
    print(line, flush=True)


async def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--start', action='store_true', help='Start one lap and monitor')
    mode.add_argument('--stop', action='store_true', help='Emergency stop')
    args = parser.parse_args()
    device = await find_device()
    if device is None:
        raise SystemExit('STM32-JOG not found')
    async with BleakClient(device) as client:
        await supervise(client, args.start, args.stop)


if __name__ == '__main__':
    asyncio.run(main())
