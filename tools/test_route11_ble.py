"""Offline tests for the one-shot R11 BLE launcher."""
import asyncio
import contextlib
import io

import route11_ble


class FakeClient:
    def __init__(self, responses):
        self.responses = list(responses)
        self.commands = []
        self.is_connected = True
        self.callback = None

    async def start_notify(self, _uuid, callback):
        self.callback = callback

    async def write_gatt_char(self, _uuid, data, response=False):
        del response
        command = data.decode("ascii").strip()
        self.commands.append(command)
        if self.responses:
            self.callback("tx", self.responses.pop(0).encode("ascii") + b"\n")


async def run():
    client = FakeClient(["#R11,ARMED,0,11,NONE,-,0,0,0,0,0,1,0,WAIT_ZONE"])
    with contextlib.redirect_stdout(io.StringIO()) as output:
        await route11_ble.supervise(client, start=True, stop=False)
    assert client.commands == ["r11 auto"]
    assert "#R11,ARMED,0,11" in output.getvalue()

    rejected = FakeClient(["[R11] REJECTED"])
    try:
        await route11_ble.supervise(rejected, start=True, stop=False)
        raise AssertionError("rejected start must fail")
    except RuntimeError:
        pass
    assert rejected.commands == ["r11 auto"]

    query = FakeClient(["#R11,WAIT,3,11,FORWARD,mm,800,405,0,395,1200,42,OK"])
    with contextlib.redirect_stdout(io.StringIO()) as output:
        await route11_ble.supervise(query, start=False, stop=False)
    assert query.commands == ["r11?"]
    assert "#R11,WAIT,3,11" in output.getvalue()

    stop = FakeClient([])
    await route11_ble.supervise(stop, start=False, stop=True)
    assert stop.commands == ["S"]


asyncio.run(run())
print("PASS: one-shot start/query/stop, rejected start and no automatic safety stop")
