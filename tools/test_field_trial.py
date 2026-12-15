"""Offline BLE tests for field_trial. No radios or motors used."""
import asyncio
import io
import contextlib
from field_trial import Link


class Simulated:
    def __init__(self, mode):
        self.mode=mode
        self.link=Link(self,io.StringIO())
        self.writes=[]
        self.running=False

    async def write_gatt_char(self, uuid, data, response):
        command=data.decode().strip()
        self.writes.append(command)
        if command=="trial X 200":
            self.running=True
        if command=="S":
            self.running=False
            return
        if command in ("zero","t"):
            return
        if self.mode=="drop" and self.running:
            return
        if self.mode=="echo":
            self.link.notify(None,data)
            return
        status="IDLE - 0"
        if self.running:
            if command=="trial X 200":
                status="RUN X 200"
            elif self.mode=="fault":
                status="IMU X 200"
            else:
                status="DONE X 200"
        imu=int(self.mode!="invalid")
        x=200 if "DONE" in status else 0
        line=(f"> {command}\r\n[TRIAL] {status} x={x} y=0 h10=-1 imu={imu} rpm=0,0,0,0 t={100*len(self.writes)}\r\n> ").encode()
        for pos in range(0,len(line),13):
            self.link.notify(None,line[pos:pos+13])


async def cases():
    for mode in ("normal","fault","drop","echo","invalid"):
        host=Simulated(mode)
        try:
            await host.link.trial("X",200,True)
        except (RuntimeError,asyncio.TimeoutError):
            assert mode!="normal"
        else:
            assert mode=="normal"
        assert host.writes.count("trial X 200")==int(mode not in ("echo","invalid"))
        assert host.writes.count("S")==int(mode in ("fault","drop"))


if __name__=="__main__":
    with contextlib.redirect_stdout(io.StringIO()):
        asyncio.run(cases())
    print("PASS: fragmented BLE, normal stop, fault, dropped replies, bare echo and invalid IMU")
