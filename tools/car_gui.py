# -*- coding: utf-8 -*-
"""麦轮小车综合调试 GUI（Windows/Tkinter，BLE 连接 ESP32 桥）。

选项卡：底盘受监控定距移动、滑块上下80mm、舵机（云台直接/J2本地S曲线/J3夹爪）、二维码。
顶部红色急停立即通知当前任务发 S；长行程按固件允许的每段最多10mm自动拆段。
"""
import asyncio
import queue
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk

from bleak import BleakClient

from ble_cli import UUID_RX, UUID_TX, find_device
from ble_send import send_chunked

BG = "#101725"
CARD = "#182235"
FG = "#eef3ff"
MUTED = "#93a3bd"
ACCENT = "#54c8ff"
OK = "#33d69f"
WARN = "#ffb454"
DANGER = "#ef476f"

TRIAL_RE = re.compile(
    r"\[TRIAL\] (\w+) ([TXY-]) (-?\d+) x=(-?\d+) y=(-?\d+) h10=(-?\d+) "
    r"imu=([01]) rpm=(-?\d+),(-?\d+),(-?\d+),(-?\d+) t=(\d+)")
STEP_RE = re.compile(
    r"\[STEP\] state=(\w+) busy=(\d+) fault=(\w+) flags=0x([0-9A-Fa-f]+) "
    r"current=(\d+) mA limit=(-?\d+) effective=(\d+) mA pos=(-?\d+) "
    r"raw start=(-?\d+) target=(-?\d+) retries=(\d+) auto=(\d+)")
J_RE = re.compile(r"\[J([123]) [^\]]+\] (-?\d+)deg (\d+)us .*? (输出|释放)")
QR_TASK_RE = re.compile(r"\[QR\] ([123]+(?:\+[123]+){3})")


class Cancelled(Exception):
    pass


def parse_trial(text):
    m = TRIAL_RE.search(text or "")
    if not m:
        return None
    g = m.groups()
    return dict(state=g[0], axis=g[1], goal=int(g[2]), x=int(g[3]), y=int(g[4]),
                h10=int(g[5]), imu=int(g[6]), rpm=[int(v) for v in g[7:11]], t=int(g[11]))


def parse_step(text):
    m = STEP_RE.search(text or "")
    if not m:
        return None
    return dict(state=m.group(1), busy=int(m.group(2)), fault=m.group(3),
                flags=int(m.group(4), 16), current=int(m.group(5)),
                limit=int(m.group(6)), effective=int(m.group(7)),
                pos=int(m.group(8)), start=int(m.group(9)), target=int(m.group(10)),
                retries=int(m.group(11)), auto=int(m.group(12)))


def angle_to_us(angle):
    angle = max(0, min(270, int(angle)))
    return 500 + (2000 * angle + 135) // 270


class BleWorker(threading.Thread):
    def __init__(self, out_q):
        super().__init__(daemon=True)
        self.out = out_q
        self.loop = None
        self.queue = None
        self.ready = threading.Event()
        self.stop_event = threading.Event()
        self.rx = bytearray()
        self.client = None

    def emit(self, kind, *args):
        self.out.put((kind, args))

    def log(self, text):
        self.emit("log", text)

    def run(self):
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        self.loop.run_until_complete(self._forever())

    def submit(self, fn, *args):
        if not self.ready.wait(15) or self.loop is None:
            self.log("后台线程尚未就绪")
            return
        self.loop.call_soon_threadsafe(self.queue.put_nowait, (fn, args))

    def new_task(self, fn, *args):
        self.stop_event.clear()
        self.submit(fn, *args)

    def emergency(self):
        self.stop_event.set()
        self.submit(self.task_emergency)

    async def _forever(self):
        self.queue = asyncio.Queue()
        self.ready.set()
        while True:
            try:
                self.emit("conn", False, "扫描 STM32-JOG ...")
                dev = await find_device()
                if dev is None:
                    raise RuntimeError("未找到 STM32-JOG")
                client = BleakClient(dev, timeout=25.0)
                await client.connect()
                self.client = client

                def on_tx(_ch, data):
                    self.rx.extend(data)

                await client.start_notify(UUID_TX, on_tx)
                self.emit("conn", True, "BLE 已连接")
                await asyncio.sleep(0.25)
                while True:
                    fn, args = await self.queue.get()
                    try:
                        await fn(*args)
                    except Cancelled as exc:
                        self.log(str(exc))
                    except (ConnectionError, OSError) as exc:
                        raise RuntimeError("BLE 断开: %s" % exc)
                    except Exception as exc:
                        self.log("任务失败: %s: %s" % (type(exc).__name__, exc))
            except Exception as exc:
                self.emit("conn", False, str(exc))
                self.client = None
                try:
                    if "client" in locals():
                        await client.disconnect()
                except Exception:
                    pass
                await asyncio.sleep(2.0)

    async def send(self, cmd, wait=0.25):
        if self.client is None or not self.client.is_connected:
            raise ConnectionError("BLE 未连接")
        self.rx.clear()
        try:
            await send_chunked(self.client, UUID_RX, cmd, wait=wait)
        except Exception as exc:
            raise ConnectionError(str(exc))
        return self.rx.decode("utf-8", "replace")

    async def send_until(self, cmd, predicate, timeout=0.30):
        """发一条短命令，收到可解析应答即返回，避免固定等待错过固件的心跳窗口。"""
        if self.client is None or not self.client.is_connected:
            raise ConnectionError("BLE 未连接")
        self.rx.clear()
        try:
            await send_chunked(self.client, UUID_RX, cmd, wait=0.0)
        except Exception as exc:
            raise ConnectionError(str(exc))
        deadline = time.monotonic() + timeout
        while True:
            text = self.rx.decode("utf-8", "replace")
            if predicate(text):
                return True, text
            if time.monotonic() >= deadline:
                return False, text
            await asyncio.sleep(0.01)

    def check_stop(self):
        if self.stop_event.is_set():
            raise Cancelled("任务被急停取消")

    async def get_step(self, wait=0.2):
        for _ in range(3):
            st = parse_step(await self.send("step", wait))
            if st:
                return st
        raise RuntimeError("step 回包解析失败")

    async def refresh(self):
        trial = await self.send("trial", 0.16)
        status_t = await self.send("t", 0.18)
        servos = await self.send("J S", 0.24)
        step = parse_step(await self.send("step", 0.2))
        self.emit("status", trial, status_t, servos, step)

    async def poll_job(self):
        try:
            await self.refresh()
        finally:
            self.emit("poll_done")

    async def task_emergency(self):
        self.stop_event.set()
        try:
            if self.client is not None and self.client.is_connected:
                await asyncio.sleep(0.05)
                text = await self.send("S", 0.3)
                self.log("急停已发送 S: %s" % " ".join(x.strip() for x in text.splitlines() if x.strip()))
        except Exception as exc:
            self.log("急停发送异常: %s" % exc)
        await self.refresh()

    async def task_status(self):
        await self.refresh()

    async def task_zero(self):
        text = await self.send("zero", 0.3)
        self.log("zero: " + " ".join(x.strip() for x in text.splitlines() if "原点" in x or "错误" in x))
        await self.refresh()

    async def task_trial(self, axis, amount):
        self.log("受监控 trial %s %+d" % (axis, amount))
        before = parse_trial(await self.send("trial", 0.2))
        if not before or before["state"] == "RUN" or before["imu"] != 1 or any(abs(v) > 2 for v in before["rpm"]):
            raise RuntimeError("车辆未静止或 IMU 无效，拒绝启动")
        last_t = None
        for i in range(6):
            t0 = time.monotonic()
            ok, raw = await self.send_until("trial ping", lambda text: parse_trial(text) is not None, 0.28)
            row = parse_trial(raw)
            if not row:
                raise RuntimeError("心跳回包无效")
            if time.monotonic() - t0 > 0.30 or row["t"] == last_t or row["imu"] != 1 or any(abs(v) > 2 for v in row["rpm"]):
                raise RuntimeError("心跳过慢、时间戳冻结或轮速非零")
            last_t = row["t"]
            if i < 5:
                await asyncio.sleep(0.035)
        ok, raw = await self.send_until("trial %s %d" % (axis, amount),
                                         lambda text: parse_trial(text) is not None or "[TRIAL] REJECT" in text, 0.32)
        row = parse_trial(raw)
        if not row or row["state"] != "RUN" or row["goal"] != amount:
            why = "REJECT（车辆未静止/心跳过期）" if "REJECT" in raw else "无有效回包"
            raise RuntimeError("trial 未确认启动: %s" % why)
        deadline = time.monotonic() + max(25.0, abs(amount) * (0.08 if axis == "T" else 0.035) + 12)
        last_emit = 0.0
        final = row
        try:
            while row["state"] == "RUN":
                self.check_stop()
                if time.monotonic() > deadline:
                    raise RuntimeError("trial 超时")
                await asyncio.sleep(0.035)
                ok, raw = await self.send_until("trial ping", lambda text: parse_trial(text) is not None, 0.28)
                row = parse_trial(raw)
                if not row:
                    raise RuntimeError("运行中失去有效 TRIAL 回包")
                final = row
                if time.monotonic() - last_emit > 0.5:
                    last_emit = time.monotonic()
                    self.emit("trial", final)
            self.emit("trial", final)
            if final["state"] != "DONE":
                raise RuntimeError("trial 结束状态 %s" % final["state"])
            self.log("到位 DONE: x=%d y=%d h=%.1f°" % (final["x"], final["y"], final["h10"] / 10.0))
        except BaseException:
            try:
                await self.send("S", 0.25)
            except Exception:
                pass
            raise
        finally:
            await asyncio.sleep(0.15)
            await self.refresh()

    async def task_direct_servo(self, channel, angle):
        text = await self.send("J %d %d" % (channel, int(angle)), 0.25)
        self.log("舵机: " + " ".join(x.strip() for x in text.splitlines() if x.strip().startswith("[J")))
        await self.refresh()

    async def task_release_servo(self, channel):
        text = await self.send("J R %d" % channel, 0.25)
        self.log("释放 J%d: " % channel + " ".join(x.strip() for x in text.splitlines() if x.strip().startswith("[J")))
        await self.refresh()

    async def task_stage_scurve(self, start_angle, target_angle, duration_ms):
        start_us, target_us = angle_to_us(start_angle), angle_to_us(target_angle)
        self.log("J2 起点 J U 2 %d，然后本地 S 曲线到 %dus，%dms" % (start_us, target_us, duration_ms))
        text = await self.send("J U 2 %d" % start_us, 0.2)
        if "错误" in text:
            raise RuntimeError("J2 起点被拒绝: " + text.strip())
        await asyncio.sleep(0.25)
        text = await self.send("J M 2 %d %d" % (target_us, duration_ms), 0.25)
        if "RAMP" not in text:
            raise RuntimeError("J2 斜坡未接受: " + " ".join(x.strip() for x in text.splitlines()))
        t0 = time.monotonic()
        try:
            while True:
                self.check_stop()
                elapsed = time.monotonic() - t0
                if elapsed >= duration_ms / 1000.0 + 0.35:
                    break
                await asyncio.sleep(0.12)
                if int(elapsed * 5) != int((elapsed - 0.12) * 5):
                    self.emit("ramp_progress", elapsed, duration_ms / 1000.0)
        except BaseException:
            try:
                await self.send("J R 2", 0.25)
            except Exception:
                pass
            raise
        self.log("J2 S 曲线完成")
        await self.refresh()

    async def task_step_reset(self):
        text = await self.send("step reset", 0.35)
        self.log("step reset: " + " ".join(x.strip() for x in text.splitlines() if x.startswith("[STEP]")))
        await asyncio.sleep(0.45)
        await self.refresh()

    async def task_step_stop(self):
        text = await self.send("step stop", 0.3)
        self.log("步进停止: " + " ".join(x.strip() for x in text.splitlines() if x.startswith("[STEP]")))
        try:
            await self.send("step limit 0", 0.25)
        except Exception:
            pass
        await asyncio.sleep(0.25)
        await self.refresh()

    async def task_slider(self, direction, mm, rpm, limit_ma):
        """方向 up=负脉冲，down=正脉冲；按固件单条<=32000脉冲自动拆段。"""
        if rpm < 1 or rpm > 120:
            raise RuntimeError("滑块速度必须为1..120 RPM")
        if mm <= 0 or mm > 200:
            raise RuntimeError("单次滑块请求范围 0<mm<=200")
        if limit_ma < 1 or limit_ma > 1000:
            raise RuntimeError("试验限流范围1..1000 mA；不要超过驱动当前上限")
        total = int(round(mm * 3200.0))
        sign = -1 if direction == "up" else 1
        st = await self.get_step()
        if st["state"] != "idle" or st["fault"] != "none":
            raise RuntimeError("步进不空闲或有故障(%s)；先处理/清锁存" % st["fault"])
        self.log("滑块 %s %.1fmm：总脉冲%+d，%d RPM，限流%d mA，自动分段每段<=10mm"
                 % ("上升" if direction == "up" else "下降", mm, sign * total, rpm, limit_ma))
        try:
            await self.send("step limit %d" % limit_ma, 0.22)
            await self.refresh()
            remaining = total
            while remaining > 0:
                self.check_stop()
                chunk = min(32000, remaining)
                ack = await self.get_step()
                text = await self.send("step move %d %d" % (sign * chunk, rpm), 0.28)
                st = parse_step(text) or await self.get_step()
                if st["busy"] != 1 or st["fault"] != "none":
                    raise RuntimeError("步进拒绝启动: %s" % (" ".join(x.strip() for x in text.splitlines() if x.startswith("[STEP]"))))
                self.log("  段 %d/%d：%+d脉冲，已启动" % (chunk, remaining, sign * chunk))
                deadline = time.monotonic() + max(15.0, abs(chunk) / (3200 * rpm / 60.0) * 2.5 + 35.0)
                last_emit = 0.0
                last_note = ""
                while True:
                    if self.stop_event.is_set():
                        await self.send("step stop", 0.3)
                        raise Cancelled("滑块运动被停止")
                    if time.monotonic() > deadline:
                        await self.send("step stop", 0.3)
                        raise RuntimeError("等待滑块到位超时")
                    await asyncio.sleep(0.22)
                    st = await self.get_step()
                    now = time.monotonic()
                    if now - last_emit >= 0.66:
                        last_emit = now
                        self.emit("step", st)
                        self.log("    %s busy=%d fault=%s pos=%d current=%dmA retries=%d auto=%d"
                                 % (st["state"], st["busy"], st["fault"], st["pos"], st["current"], st["retries"], st["auto"]))
                    if st["state"] == "latched":
                        if st["fault"] == "NO_ENCODER_PROGRESS" and abs(st["target"] - st["pos"]) <= 256:
                            if last_note != "terminal":
                                last_note = "terminal"
                                self.log("    收尾无进展误报已在目标容差内，清锁存继续")
                            await self.send("step reset", 0.28)
                            await asyncio.sleep(0.45)
                            check = await self.get_step()
                            if check["state"] == "idle" and check["fault"] == "none":
                                break
                        raise RuntimeError("步进故障锁存: %s pos=%d target=%d current=%dmA"
                                           % (st["fault"], st["pos"], st["target"], st["current"]))
                    if st["state"].startswith("recover"):
                        if last_note != st["state"]:
                            last_note = st["state"]
                            self.log("    固件自动重连中：%s（尚未重新发运动）" % st["state"])
                    if st["state"] == "idle" and st["busy"] == 0 and st["fault"] == "none":
                        break
                remaining -= chunk
                self.log("  本段结束 pos=%d，剩余%+d脉冲" % (st["pos"], sign * remaining))
            self.log("滑块请求完成，final pos=%d" % (await self.get_step())["pos"])
        finally:
            try:
                await self.send("step limit 0", 0.22)
            except Exception:
                self.log("恢复 step limit 0 失败，请立即检查")
            try:
                await self.refresh()
            except Exception:
                pass

    async def task_qr_scan(self):
        self.stop_event.clear()
        self.log("请求 qr scan，最多等待约10秒 ...")
        await self.send("qr scan", 0.2)
        deadline = time.monotonic() + 10.5
        result = None
        while time.monotonic() < deadline:
            self.check_stop()
            await asyncio.sleep(0.45)
            text = await self.send("qr", 0.2)
            m = QR_TASK_RE.search(text)
            if m:
                result = m.group(1)
                break
            if "[QR] NO_CODE" in text:
                result = "NO_CODE"
                break
        if not result:
            result = "TIMEOUT"
        self.emit("qr", result, [])
        if result in ("NO_CODE", "TIMEOUT"):
            self.log("扫码结束: " + result)
        else:
            self.log("扫码成功: " + result)
            plan = await self.send("qr plan", 0.3)
            lines = [x.strip() for x in plan.replace("\r", "").splitlines() if x.startswith("[PLAN]")]
            self.emit("qr", result, lines)
            for line in lines:
                self.log("  " + line)
        await self.refresh()

    async def task_qr_info(self):
        text = await self.send("qr", 0.2)
        plan = await self.send("qr plan", 0.3)
        lines = [x.strip() for x in plan.replace("\r", "").splitlines() if x.startswith("[PLAN]")]
        m = QR_TASK_RE.search(text)
        result = m.group(1) if m else ("NO_CODE" if "NO_CODE" in text else "WAIT/无")
        self.emit("qr", result, lines)
        self.log("当前任务: " + result)
        for line in lines:
            self.log("  " + line)


class App:
    def __init__(self, root):
        self.root = root
        self.q = queue.Queue()
        self.poll_pending = False
        root.title("智能搬运小车综合控制台 · BLE")
        root.geometry("1040x860")
        root.minsize(920, 700)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        root.bind("<Escape>", lambda _e: self.emergency())
        self.worker = BleWorker(self.q)
        self._build()
        self.worker.start()
        self.root.after(60, self.drain)
        self.root.after(1200, self.schedule_poll)

    def btn(self, parent, text, cmd, color=CARD, fg=FG, **kw):
        return tk.Button(parent, text=text, command=cmd, bg=color, fg=fg,
                         activebackground="#2a3955", activeforeground=FG,
                         relief="flat", bd=0, padx=10, pady=6,
                         font=("Microsoft YaHei UI", 10, "bold"), **kw)

    def section(self, parent, text):
        return tk.LabelFrame(parent, text=text, bg=CARD, fg=ACCENT,
                             font=("Microsoft YaHei UI", 10, "bold"), bd=1, relief="groove",
                             padx=10, pady=8)

    def _build(self):
        top = tk.Frame(self.root, bg=BG)
        top.pack(fill="x", padx=12, pady=(10, 4))
        tk.Label(top, text="智能搬运小车控制台", bg=BG, fg=FG,
                 font=("Microsoft YaHei UI", 17, "bold")).pack(side="left")
        tk.Button(top, text="急停  S  [Esc]", command=self.emergency, bg=DANGER, fg="white",
                  activebackground="#b52d4c", relief="flat", padx=18, pady=8,
                  font=("Microsoft YaHei UI", 12, "bold")).pack(side="right")
        self.conn_var = tk.StringVar(value="连接中 ...")
        tk.Label(top, textvariable=self.conn_var, bg=BG, fg=WARN,
                 font=("Microsoft YaHei UI", 10)).pack(side="right", padx=14)

        status = tk.Frame(self.root, bg=CARD)
        status.pack(fill="x", padx=12, pady=5)
        self.trial_var = tk.StringVar(value="底盘: --")
        self.step_var = tk.StringVar(value="步进: --")
        self.servo_var = tk.StringVar(value="舵机: --")
        self.qr_var = tk.StringVar(value="任务码: --")
        for var, color in ((self.trial_var, OK), (self.step_var, ACCENT),
                           (self.servo_var, FG), (self.qr_var, WARN)):
            tk.Label(status, textvariable=var, bg=CARD, fg=color, justify="left",
                     anchor="w", font=("Consolas", 10)).pack(fill="x", padx=10, pady=1)

        nb = ttk.Notebook(self.root)
        nb.pack(fill="both", expand=True, padx=12, pady=4)
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", background="#22304a", foreground=FG,
                        padding=(16, 7), font=("Microsoft YaHei UI", 10, "bold"))
        style.map("TNotebook.Tab", background=[("selected", "#2d5274")],
                  foreground=[("selected", "white")])

        self.tab_chassis(nb)
        self.tab_slider(nb)
        self.tab_servo(nb)
        self.tab_qr(nb)

        logbox = tk.Frame(self.root, bg=BG)
        logbox.pack(fill="both", padx=12, pady=(2, 10))
        tk.Label(logbox, text="运行日志", bg=BG, fg=MUTED, anchor="w").pack(fill="x")
        self.log_text = scrolledtext.ScrolledText(logbox, height=9, bg="#0b1220", fg="#cfd8e8",
                                                  insertbackground=FG, relief="flat",
                                                  font=("Consolas", 9), state="disabled")
        self.log_text.pack(fill="both", expand=True)

    def tab_chassis(self, nb):
        f = tk.Frame(nb, bg=BG)
        nb.add(f, text="底盘移动")
        info = self.section(f, "受监控单段 trial：固件450ms心跳保护、IMU姿态监控、越程/OFF_LINE自动停机")
        info.pack(fill="x", padx=10, pady=8)
        tk.Label(info, text="每次只执行一个相对动作；移动前先确认车辆在场地内、周围净空、机构收拢。"
                           "\n前进/后退用X，左移/右移用Y，原地转向用T（正=逆时针）。",
                 bg=CARD, fg=MUTED, justify="left").pack(anchor="w")
        row = tk.Frame(info, bg=CARD); row.pack(fill="x", pady=8)
        tk.Label(row, text="距离 mm", bg=CARD, fg=FG).pack(side="left")
        self.dist_var = tk.StringVar(value="200")
        tk.Entry(row, textvariable=self.dist_var, width=8, bg="#0b1220", fg=FG,
                 insertbackground=FG).pack(side="left", padx=(4, 18))
        tk.Label(row, text="转角 °", bg=CARD, fg=FG).pack(side="left")
        self.turn_var = tk.StringVar(value="90")
        tk.Entry(row, textvariable=self.turn_var, width=8, bg="#0b1220", fg=FG,
                 insertbackground=FG).pack(side="left", padx=4)
        grid = tk.Frame(f, bg=BG); grid.pack(pady=6)
        def add(text, r, c, fn, color=CARD, fg=FG, **kw):
            self.btn(grid, text, fn, color, fg, width=16, height=2, **kw).grid(row=r, column=c, padx=4, pady=4)
        add("▲ 前进", 0, 1, lambda: self.move_xy("X", 1))
        add("◀ 左移", 1, 0, lambda: self.move_xy("Y", 1))
        add("■ 位姿清零 zero", 1, 1, self.zero_pose)
        add("▶ 右移", 1, 2, lambda: self.move_xy("Y", -1))
        add("▼ 后退", 2, 1, lambda: self.move_xy("X", -1))
        add("↺ 左转", 0, 3, lambda: self.turn(1), color="#21405c")
        add("↻ 右转", 1, 3, lambda: self.turn(-1), color="#21405c")
        self.btn(grid, "刷新状态", self.refresh_now).grid(row=2, column=3, padx=4, pady=4, sticky="ew")
        note = ("注意：零位清零会重置X/Y/航向；仅在新起点对齐时发。"
                "\n修改速度/加减速参数请用控制台 prof，GUI定距移动始终走 trial。")
        tk.Label(f, text=note, bg=BG, fg=MUTED, justify="left").pack(anchor="w", padx=18)

    def tab_slider(self, nb):
        f = tk.Frame(nb, bg=BG)
        nb.add(f, text="滑块升降")
        box = self.section(f, "X42S 丝杆：1 mm/圈，3200脉冲/mm；固件单条最多32000脉冲=10 mm，自动拆段")
        box.pack(fill="x", padx=10, pady=8)
        row = tk.Frame(box, bg=CARD); row.pack(fill="x", pady=5)
        self.slider_mm = tk.StringVar(value="80")
        self.slider_rpm = tk.StringVar(value="120")
        self.slider_ma = tk.StringVar(value="1000")
        for label, var, width in (("距离 mm", self.slider_mm, 7), ("速度 RPM", self.slider_rpm, 7), ("试验限流 mA", self.slider_ma, 7)):
            tk.Label(row, text=label, bg=CARD, fg=FG).pack(side="left")
            tk.Entry(row, textvariable=var, width=width, bg="#0b1220", fg=FG,
                     insertbackground=FG).pack(side="left", padx=(4, 14))
        btns = tk.Frame(box, bg=CARD); btns.pack(fill="x", pady=6)
        self.btn(btns, "↑ 上升 80 mm", lambda: self.slider("up", 80.0), "#1b493f", OK, width=16, height=2).pack(side="left", padx=4)
        self.btn(btns, "↓ 下降 80 mm", lambda: self.slider("down", 80.0), "#49351b", WARN, width=16, height=2).pack(side="left", padx=4)
        self.btn(btns, "按输入距离上升", lambda: self.slider_input("up"), width=15, height=2).pack(side="left", padx=4)
        self.btn(btns, "按输入距离下降", lambda: self.slider_input("down"), width=15, height=2).pack(side="left", padx=4)
        row2 = tk.Frame(f, bg=BG); row2.pack(fill="x", padx=14, pady=8)
        self.btn(row2, "停止步进并失能", self.worker_call(self.worker.task_step_stop), "#4a2530", WARN, width=18).pack(side="left", padx=4)
        self.btn(row2, "清除步进故障锁存", self.worker_call(self.worker.task_step_reset), width=18).pack(side="left", padx=4)
        self.btn(row2, "刷新状态", self.refresh_now, width=12).pack(side="left", padx=4)
        tips = ("运动前确认：滑块有足够余量和支撑、线缆不会勾挂、非急停状态才可清锁存。"
                "\n方向：负脉冲上升，正脉冲下降。到下端/上端错误停止后不会自动重试；"
                "\n新固件 RS485 中断先停机失能，再自动重连按剩余量续行，最多3次、续行限速60 RPM。"
                "\n按钮同时检查步进故障；当前上电若见 RS485/其他锁存，先确认原因再点“清锁存”。")
        tk.Label(f, text=tips, bg=BG, fg=MUTED, justify="left").pack(anchor="w", padx=18, pady=8)

    def tab_servo(self, nb):
        f = tk.Frame(nb, bg=BG)
        nb.add(f, text="舵机")
        # J1 direct
        b1 = self.section(f, "J1 云台 — 直接角度指令（不使用 S 曲线）")
        b1.pack(fill="x", padx=10, pady=6)
        self.j1_var = tk.StringVar(value="135")
        row = tk.Frame(b1, bg=CARD); row.pack(fill="x")
        tk.Label(row, text="角度 0..270°", bg=CARD, fg=FG).pack(side="left")
        tk.Entry(row, textvariable=self.j1_var, width=7, bg="#0b1220", fg=FG, insertbackground=FG).pack(side="left", padx=5)
        self.btn(row, "直接转到", lambda: self.servo_direct(1, self.j1_var.get()), "#21405c", width=12).pack(side="left", padx=4)
        self.btn(row, "-5°", lambda: self.servo_nudge(self.j1_var, -5, 1), width=5).pack(side="left", padx=3)
        self.btn(row, "+5°", lambda: self.servo_nudge(self.j1_var, 5, 1), width=5).pack(side="left", padx=3)
        self.btn(row, "释放 J1", lambda: self.submit(self.worker.task_release_servo, 1), "#3a2530", WARN, width=10).pack(side="left", padx=4)
        # J2 S curve
        b2 = self.section(f, "J2 载物台 — 本地 S 曲线（需先直接到起点脉宽，再由固件平滑转向目标）")
        b2.pack(fill="x", padx=10, pady=6)
        row = tk.Frame(b2, bg=CARD); row.pack(fill="x")
        self.j2_start = tk.StringVar(value="135")
        self.j2_target = tk.StringVar(value="180")
        self.j2_ms = tk.StringVar(value="10000")
        for label, var in (("起点角度", self.j2_start), ("目标角度", self.j2_target), ("时长 ms", self.j2_ms)):
            tk.Label(row, text=label, bg=CARD, fg=FG).pack(side="left")
            tk.Entry(row, textvariable=var, width=7, bg="#0b1220", fg=FG, insertbackground=FG).pack(side="left", padx=(4, 14))
        self.btn(row, "执行 J2 S曲线", self.stage_scurve, "#2f3f73", ACCENT, width=15).pack(side="left", padx=4)
        self.btn(row, "释放 J2", lambda: self.submit(self.worker.task_release_servo, 2), "#3a2530", WARN, width=10).pack(side="left", padx=4)
        tk.Label(b2, text="目标脉宽由默认500..2500µs线性映射：角度→脉宽；实际机械端点未标定，首次请小步确认方向/余量。",
                 bg=CARD, fg=MUTED).pack(anchor="w", pady=(4, 0))
        # J3 gripper
        b3 = self.section(f, "J3 夹爪 — 设定角度夹紧 / 放松释放")
        b3.pack(fill="x", padx=10, pady=6)
        row = tk.Frame(b3, bg=CARD); row.pack(fill="x")
        self.j3_var = tk.StringVar(value="90")
        tk.Label(row, text="夹紧角度 0..270°", bg=CARD, fg=FG).pack(side="left")
        tk.Entry(row, textvariable=self.j3_var, width=7, bg="#0b1220", fg=FG, insertbackground=FG).pack(side="left", padx=5)
        self.btn(row, "夹紧（转到设定角）", lambda: self.servo_direct(3, self.j3_var.get()), "#3b2b52", "#e6d4ff", width=20).pack(side="left", padx=4)
        self.btn(row, "-5°", lambda: self.servo_nudge(self.j3_var, -5, 3), width=5).pack(side="left", padx=3)
        self.btn(row, "+5°", lambda: self.servo_nudge(self.j3_var, 5, 3), width=5).pack(side="left", padx=3)
        self.btn(row, "放松/释放 J3", lambda: self.submit(self.worker.task_release_servo, 3), "#4a3821", WARN, width=15).pack(side="left", padx=4)
        tk.Label(b3, text="夹爪实际夹紧角度和方向尚未标定；“放松”发 J R 3 释放输出。先用±5°小步确认夹紧/张开方向和限位。",
                 bg=CARD, fg=MUTED).pack(anchor="w", pady=(4, 0))
        self.ramp_var = tk.StringVar(value="J2 斜坡: 空闲")
        tk.Label(f, textvariable=self.ramp_var, bg=BG, fg=ACCENT, font=("Consolas", 10)).pack(anchor="w", padx=18, pady=8)

    def tab_qr(self, nb):
        f = tk.Frame(nb, bg=BG)
        nb.add(f, text="二维码")
        box = self.section(f, "ESP32-S3 OV2640 扫码：车右侧镜头对准清晰完整、白边充足的二维码")
        box.pack(fill="x", padx=10, pady=8)
        row = tk.Frame(box, bg=CARD); row.pack(fill="x", pady=4)
        self.btn(row, "开始扫码识别", self.worker_call(self.worker.task_qr_scan), "#21405c", ACCENT, width=18, height=2).pack(side="left", padx=4)
        self.btn(row, "读取当前任务与预览", self.worker_call(self.worker.task_qr_info), width=20, height=2).pack(side="left", padx=4)
        self.qr_big = tk.StringVar(value="任务码: --")
        tk.Label(f, textvariable=self.qr_big, bg=BG, fg=OK, font=("Consolas", 20, "bold")).pack(pady=14)
        self.plan_box = scrolledtext.ScrolledText(f, height=12, bg="#0b1220", fg="#e7edf8",
                                                  font=("Consolas", 10), relief="flat")
        self.plan_box.pack(fill="both", expand=True, padx=18, pady=4)
        self.plan_box.insert("end", "等待扫码...\n")
        self.plan_box.configure(state="disabled")
        tk.Label(f, text="说明：扫码只识别和预览，不会自动驱动小车、舵机或升降。扫码期间不要同时运行USB实时预览占用相机。",
                 bg=BG, fg=MUTED).pack(anchor="w", padx=18, pady=6)

    # ---- GUI-thread helpers ----
    def submit(self, fn, *args):
        self.worker.stop_event.clear()
        self.worker.submit(fn, *args)

    def worker_call(self, fn):
        return lambda: self.submit(fn)

    def refresh_now(self):
        if not self.poll_pending:
            self.poll_pending = True
            self.worker.submit(self.worker.poll_job)

    def schedule_poll(self):
        self.refresh_now()
        self.root.after(1400, self.schedule_poll)

    def emergency(self):
        self.worker.emergency()
        self.append_log(">>> 急停 S")

    def append_log(self, text):
        stamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state="normal")
        self.log_text.insert("end", "%s  %s\n" % (stamp, text))
        self.log_text.see("end")
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 1200:
            self.log_text.delete("1.0", "200.0")
        self.log_text.configure(state="disabled")

    def drain(self):
        try:
            while True:
                kind, args = self.q.get_nowait()
                if kind == "log":
                    self.append_log(*args)
                elif kind == "conn":
                    connected, text = args
                    self.conn_var.set(text)
                elif kind == "poll_done":
                    self.poll_pending = False
                elif kind == "status":
                    trial, status_t, servos, step = args
                    row = parse_trial(trial)
                    if row:
                        self.trial_var.set("底盘: %s  位姿 x=%d y=%d h=%.1f°  imu=%d  rpm=%s"
                                           % (row["state"], row["x"], row["y"], row["h10"] / 10.0, row["imu"], row["rpm"]))
                    else:
                        self.trial_var.set("底盘: " + " ".join(x.strip() for x in trial.splitlines() if x.strip())[:150])
                    if step:
                        self.step_var.set("步进: %s busy=%d fault=%s pos=%d counts (%+.3f mm) current=%dmA limit=%d retries=%d auto=%d"
                                          % (step["state"], step["busy"], step["fault"], step["pos"], step["pos"] / 65536.0,
                                             step["current"], step["limit"], step["retries"], step["auto"]))
                    else:
                        self.step_var.set("步进: 回包解析失败")
                    js = []
                    for ch in (1, 2, 3):
                        m = re.search(r"\[J%d ([^\]]+)\] (-?\d+)deg (\d+)us .*? (输出|释放)" % ch, servos)
                        if m:
                            js.append("J%d %s %s° %sus %s" % (ch, m.group(1), m.group(2), m.group(3), m.group(4)))
                    self.servo_var.set("  |  ".join(js) if js else "舵机: --")
                elif kind == "step":
                    st = args[0]
                    self.step_var.set("步进: %s busy=%d fault=%s pos=%d counts (%+.3f mm) current=%dmA limit=%d retries=%d auto=%d"
                                      % (st["state"], st["busy"], st["fault"], st["pos"], st["pos"] / 65536.0,
                                         st["current"], st["limit"], st["retries"], st["auto"]))
                elif kind == "trial":
                    row = args[0]
                    self.trial_var.set("底盘运行: %s %s %d  x=%d y=%d h=%.1f°  rpm=%s"
                                       % (row["state"], row["axis"], row["goal"], row["x"], row["y"], row["h10"] / 10.0, row["rpm"]))
                elif kind == "ramp_progress":
                    elapsed, total = args
                    self.ramp_var.set("J2 本地 S 曲线运行中 ... %.1f / %.1f s" % (elapsed, total))
                elif kind == "qr":
                    result, lines = args
                    self.qr_var.set("任务码: " + result)
                    self.qr_big.set("任务码: " + result)
                    self.plan_box.configure(state="normal")
                    self.plan_box.delete("1.0", "end")
                    if lines:
                        self.plan_box.insert("end", "\n".join(lines) + "\n")
                    else:
                        self.plan_box.insert("end", ("未识别到合法任务码，请调整取景/对焦后重试。\n" if result == "NO_CODE" else result + "\n"))
                    self.plan_box.configure(state="disabled")
        except queue.Empty:
            pass
        self.root.after(50, self.drain)

    # ---- action wrappers ----
    def _int(self, var, name):
        try:
            return int(float(var.get().strip()))
        except Exception:
            raise ValueError("%s 需要数字" % name)

    def move_xy(self, axis, sign):
        try:
            d = abs(self._int(self.dist_var, "距离"))
            if d <= 0 or d > 2000:
                raise ValueError("定距范围1..2000 mm")
        except Exception as exc:
            messagebox.showerror("参数错误", str(exc)); return
        self.submit(self.worker.task_trial, axis, sign * d)

    def turn(self, sign):
        try:
            d = abs(self._int(self.turn_var, "转角"))
            if d <= 0 or d > 180:
                raise ValueError("转角范围1..180°")
        except Exception as exc:
            messagebox.showerror("参数错误", str(exc)); return
        self.submit(self.worker.task_trial, "T", sign * d)

    def zero_pose(self):
        if messagebox.askyesno("确认", "把当前位置设为原点并清IMU航向？仅在起点对齐后使用。"):
            self.submit(self.worker.task_zero)

    def slider(self, direction, mm=None):
        try:
            if mm is None:
                mm = abs(float(self.slider_mm.get().strip()))
            rpm = self._int(self.slider_rpm, "速度")
            ma = self._int(self.slider_ma, "限流")
            if mm <= 0:
                raise ValueError("距离需要大于0")
        except Exception as exc:
            messagebox.showerror("参数错误", str(exc)); return
        self.submit(self.worker.task_slider, direction, mm, rpm, ma)

    def slider_input(self, direction):
        self.slider(direction, None)

    def servo_direct(self, channel, angle_text):
        try:
            text = angle_text.get().strip() if hasattr(angle_text, "get") else str(angle_text)
            angle = max(0, min(270, int(float(text))))
        except Exception:
            messagebox.showerror("参数错误", "角度需要0..270的数字"); return
        angle_text.set(str(angle)) if hasattr(angle_text, "set") else None
        self.submit(self.worker.task_direct_servo, channel, angle)

    def servo_nudge(self, var, delta, channel):
        try:
            angle = max(0, min(270, int(float(var.get().strip())) + delta))
        except Exception:
            messagebox.showerror("参数错误", "角度需要数字"); return
        var.set(str(angle))
        self.submit(self.worker.task_direct_servo, channel, angle)

    def stage_scurve(self):
        try:
            a0 = int(float(self.j2_start.get().strip()))
            a1 = int(float(self.j2_target.get().strip()))
            ms = int(float(self.j2_ms.get().strip()))
            if not (0 <= a0 <= 270 and 0 <= a1 <= 270 and 1000 <= ms <= 60000):
                raise ValueError
        except Exception:
            messagebox.showerror("参数错误", "J2 角度0..270，时长1000..60000 ms"); return
        self.ramp_var.set("J2 请求中 ...")
        self.submit(self.worker.task_stage_scurve, a0, a1, ms)

    def on_close(self):
        try:
            self.worker.stop_event.set()
            if self.worker.client is not None and self.worker.client.is_connected:
                asyncio.run_coroutine_threadsafe(self.worker.send("S", 0.2), self.worker.loop)
        except Exception:
            pass
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
