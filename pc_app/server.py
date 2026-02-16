"""
PC-side FastAPI server for Pico PID Fan Controller
====================================================
Usage:
  pip install -r requirements.txt
  python server.py --port COM3            (Windows)
  python server.py --port /dev/ttyACM0    (Linux/Mac)
  python server.py --dummy                (no Pico, fake data)

Open http://localhost:8000

Architecture:
  Pico = I/O board (temp sensor + PWM output + self-contained PID)
  PC   = UI + autotune logic (relay control via duty commands)
"""

import asyncio
import argparse
import json
import math
import time
from pathlib import Path
from collections import deque
from dataclasses import dataclass, field

import serial
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse, JSONResponse

# ============================================================
#  State
# ============================================================
MAX_HISTORY = 7200  # ~30 min at 250ms interval


@dataclass
class State:
    # Live data from Pico
    temp: float = 0.0
    target: float = 60.0
    duty: float = 0.0
    mode: str = "auto"
    p_term: float = 0.0
    i_term: float = 0.0
    d_term: float = 0.0

    # Params (synced via status)
    Kp: float = 5.0
    Ki: float = 0.3
    Kd: float = 1.0
    freq: int = 25000
    interval: int = 250

    # Connection
    connected: bool = False
    port: str = ""

    # History
    history: deque = field(default_factory=lambda: deque(maxlen=MAX_HISTORY))

    # UI lock state
    manual_active: bool = False
    autotune_active: bool = False

    # Autotune internals
    at_relay_hi: float = 100.0
    at_relay_lo: float = 0.0
    at_noise_band: float = 1.0
    at_cycles_target: int = 5
    at_relay_state: bool = False
    at_relay_toggle_count: int = 0  # need >= 2 before peak detection
    at_peaks: list = field(default_factory=list)
    at_valleys: list = field(default_factory=list)
    at_peak_times: list = field(default_factory=list)
    at_valley_times: list = field(default_factory=list)
    at_prev_temp: float = 0.0
    at_rising: bool = True
    at_result: dict = field(default_factory=dict)
    at_stopped_early: bool = False


state = State()
ws_clients: set = set()

# Serial
ser = None
dummy_mode = False


# ============================================================
#  Serial
# ============================================================
def serial_connect(port, baud=115200):
    global ser
    try:
        ser = serial.Serial(port, baud, timeout=0.1)
        state.connected = True
        state.port = port
        return True
    except Exception as e:
        state.connected = False
        return False


def serial_send(cmd):
    if ser and ser.is_open:
        try:
            ser.write((cmd.strip() + "\n").encode())
        except:
            pass


def serial_readline():
    if ser and ser.is_open:
        try:
            if ser.in_waiting > 0:
                line = ser.readline().decode("ascii", errors="ignore").strip()
                return line if line else None
        except:
            pass
    return None


# ============================================================
#  Data parsing
# ============================================================
def parse_data_line(line):
    parts = line.split(",")
    if len(parts) != 9 or parts[0] != "D":
        return
    try:
        state.temp = float(parts[2])
        state.target = float(parts[3])
        state.duty = float(parts[4])
        state.mode = parts[5]
        state.p_term = float(parts[6])
        state.i_term = float(parts[7])
        state.d_term = float(parts[8])
    except (ValueError, IndexError):
        return

    now = time.time()
    state.history.append({
        "t": round(now, 3),
        "temp": state.temp,
        "target": state.target,
        "duty": state.duty,
        "mode": state.mode,
        "p": state.p_term,
        "i": state.i_term,
        "d": state.d_term,
    })

    # Autotune relay control (PC side)
    if state.autotune_active:
        autotune_relay_step(state.temp, now)


def parse_status_line(line):
    if not line.startswith("S,"):
        return
    for p in line[2:].split(","):
        if "=" in p:
            k, v = p.split("=", 1)
            if k in ("Kp", "Ki", "Kd"):
                try:
                    setattr(state, k, float(v))
                except:
                    pass
            elif k in ("freq", "interval"):
                try:
                    setattr(state, k, int(float(v)))
                except:
                    pass
            elif k == "target":
                try:
                    state.target = float(v)
                except:
                    pass


# ============================================================
#  Autotune (relay control from PC)
# ============================================================
def autotune_start(relay_hi, relay_lo, noise_band, cycles):
    state.autotune_active = True
    state.at_relay_hi = relay_hi
    state.at_relay_lo = relay_lo
    state.at_noise_band = noise_band
    state.at_cycles_target = cycles
    state.at_relay_state = False
    state.at_relay_toggle_count = 0
    state.at_peaks = []
    state.at_valleys = []
    state.at_peak_times = []
    state.at_valley_times = []
    state.at_prev_temp = state.temp
    state.at_rising = True
    state.at_result = {}
    state.at_stopped_early = False

    # Switch Pico to manual, start with lo duty
    serial_send("mode=manual")
    serial_send(f"duty={relay_lo}")
    if dummy_mode:
        handle_dummy_cmd("mode=manual")
        handle_dummy_cmd(f"duty={relay_lo}")


def autotune_stop():
    """Stop autotune. Calculate result if enough data."""
    was_active = state.autotune_active
    state.autotune_active = False

    # Safe state
    serial_send("duty=0")
    if dummy_mode:
        handle_dummy_cmd("duty=0")

    if was_active:
        if len(state.at_peaks) >= 2 and len(state.at_valleys) >= 2:
            state.at_stopped_early = True
            autotune_calculate()
        # else: not enough data, result stays empty

    # Return to auto
    serial_send("mode=auto")
    if dummy_mode:
        handle_dummy_cmd("mode=auto")


def autotune_relay_step(temp, now):
    """PC-side relay control: send duty commands based on temperature."""
    # Relay decision
    if temp > state.target + state.at_noise_band:
        if not state.at_relay_state:
            state.at_relay_state = True
            state.at_relay_toggle_count += 1
            serial_send(f"duty={state.at_relay_hi}")
            if dummy_mode:
                handle_dummy_cmd(f"duty={state.at_relay_hi}")
    elif temp < state.target - state.at_noise_band:
        if state.at_relay_state:
            state.at_relay_state = False
            state.at_relay_toggle_count += 1
            serial_send(f"duty={state.at_relay_lo}")
            if dummy_mode:
                handle_dummy_cmd(f"duty={state.at_relay_lo}")

    # Skip peak detection until relay has done at least one full cycle (ON→OFF)
    if state.at_relay_toggle_count < 2:
        state.at_prev_temp = temp
        return

    # Peak/valley detection with minimum interval
    prev = state.at_prev_temp
    state.at_prev_temp = temp

    # Require at least 3 seconds between peaks to filter noise
    MIN_PEAK_INTERVAL = 3.0
    last_peak_t = state.at_peak_times[-1] if state.at_peak_times else 0
    last_valley_t = state.at_valley_times[-1] if state.at_valley_times else 0

    if state.at_rising and temp < prev:
        if (now - last_peak_t) > MIN_PEAK_INTERVAL:
            state.at_peaks.append(prev)
            state.at_peak_times.append(now)
            state.at_rising = False
    elif not state.at_rising and temp > prev:
        if (now - last_valley_t) > MIN_PEAK_INTERVAL:
            state.at_valleys.append(prev)
            state.at_valley_times.append(now)
            state.at_rising = True

    # Check completion
    if (len(state.at_peaks) >= state.at_cycles_target and
            len(state.at_valleys) >= state.at_cycles_target):
        state.at_stopped_early = False
        autotune_calculate()
        state.autotune_active = False
        serial_send("duty=0")
        if dummy_mode:
            handle_dummy_cmd("duty=0")
        # Don't auto-switch to auto mode; wait for user to apply/discard


def autotune_calculate():
    n = min(len(state.at_peaks), len(state.at_valleys))
    if n < 2:
        return

    peaks = state.at_peaks[-n:]
    valleys = state.at_valleys[-n:]
    peak_times = state.at_peak_times[-n:]

    avg_peak = sum(peaks) / len(peaks)
    avg_valley = sum(valleys) / len(valleys)
    amplitude = (avg_peak - avg_valley) / 2.0

    if len(peak_times) >= 2:
        intervals = [peak_times[i + 1] - peak_times[i] for i in range(len(peak_times) - 1)]
        Tu = sum(intervals) / len(intervals)
    else:
        Tu = 1.0

    d = (state.at_relay_hi - state.at_relay_lo) / 2.0
    Ku = (4.0 * d) / (math.pi * amplitude) if amplitude > 0 else 1.0

    state.at_result = {
        "Ku": round(Ku, 4),
        "Tu": round(Tu, 4),
        "amplitude": round(amplitude, 2),
        "avg_peak": round(avg_peak, 2),
        "avg_valley": round(avg_valley, 2),
        "cycles_done": n,
        "cycles_target": state.at_cycles_target,
        "stopped_early": state.at_stopped_early,
        "basic_pid": {
            "Kp": round(0.6 * Ku, 4),
            "Ki": round(1.2 * Ku / Tu, 4),
            "Kd": round(0.075 * Ku * Tu, 4),
        },
        "less_overshoot": {
            "Kp": round(0.33 * Ku, 4),
            "Ki": round(0.66 * Ku / Tu, 4),
            "Kd": round(0.11 * Ku * Tu, 4),
        },
        "no_overshoot": {
            "Kp": round(0.2 * Ku, 4),
            "Ki": round(0.4 * Ku / Tu, 4),
            "Kd": round(0.066 * Ku * Tu, 4),
        },
    }


# ============================================================
#  Dummy mode
# ============================================================
class DummySim:
    temp = 25.0
    target = 60.0
    duty = 0.0
    mode = "auto"
    integral = 0.0
    prev_err = 0.0
    Kp = 5.0
    Ki = 0.3
    Kd = 1.0

    def step(self):
        dt = 0.25
        # Thermal model with thermal mass
        # C = thermal capacity (bigger = slower response, more realistic)
        C = 15.0
        # Heat: constant source (e.g. component generating heat)
        heat_in = 8.0
        # Cool: fan cooling, proportional to duty AND delta-T from ambient
        ambient = 25.0
        cool_out = self.duty / 100.0 * 0.8 * (self.temp - ambient)
        # dT/dt = (heat_in - cool_out) / C
        self.temp += (heat_in - cool_out) / C * dt
        self.temp = max(20.0, min(100.0, self.temp))

        if self.mode == "auto":
            err = self.temp - self.target
            self.integral += err * dt
            self.integral = max(-500, min(500, self.integral))
            deriv = (err - self.prev_err) / dt
            self.prev_err = err
            p = self.Kp * err
            i = self.Ki * self.integral
            d = self.Kd * deriv
            self.duty = max(0, min(100, p + i + d))
            return p, i, d
        return 0, 0, 0


dummy = DummySim()


def handle_dummy_cmd(cmd):
    if "=" not in cmd:
        return
    k, v = cmd.split("=", 1)
    k, v = k.strip(), v.strip()
    try:
        if k == "target":
            dummy.target = float(v)
        elif k == "Kp":
            dummy.Kp = float(v)
        elif k == "Ki":
            dummy.Ki = float(v)
        elif k == "Kd":
            dummy.Kd = float(v)
        elif k == "mode":
            dummy.mode = v
            if v == "auto":
                dummy.integral = 0
                dummy.prev_err = 0
        elif k == "duty":
            dummy.duty = float(v)
    except:
        pass


# ============================================================
#  Background loop
# ============================================================
async def reader_loop():
    while True:
        if dummy_mode:
            p, i, d = dummy.step()
            line = f"D,{int(time.time() * 1000)},{dummy.temp:.2f},{dummy.target},{dummy.duty:.1f},{dummy.mode},{p:.2f},{i:.2f},{d:.2f}"
            parse_data_line(line)
            await broadcast()
            await asyncio.sleep(0.25)
        else:
            line = serial_readline()
            if line:
                if line.startswith("D,"):
                    parse_data_line(line)
                    await broadcast()
                elif line.startswith("S,"):
                    parse_status_line(line)
            await asyncio.sleep(0.02)


async def broadcast():
    global ws_clients
    if not ws_clients:
        return

    at_peaks = len(state.at_peaks)
    at_valleys = len(state.at_valleys)
    at_has_result = bool(state.at_result)

    msg = json.dumps({
        "temp": state.temp,
        "target": state.target,
        "duty": state.duty,
        "mode": state.mode,
        "p": state.p_term,
        "i": state.i_term,
        "d": state.d_term,
        "connected": state.connected or dummy_mode,
        "manual_active": state.manual_active,
        "autotune_active": state.autotune_active,
        "at_peaks": at_peaks,
        "at_valleys": at_valleys,
        "at_cycles_target": state.at_cycles_target,
        "at_has_result": at_has_result,
    })
    dead = set()
    for ws in ws_clients:
        try:
            await ws.send_text(msg)
        except:
            dead.add(ws)
    ws_clients -= dead


# ============================================================
#  FastAPI
# ============================================================
app = FastAPI(title="PID Fan Controller")
static_dir = Path(__file__).parent / "static"
if static_dir.exists():
    app.mount("/static", StaticFiles(directory=str(static_dir)), name="static")


@app.on_event("startup")
async def startup():
    asyncio.create_task(reader_loop())
    if not dummy_mode:
        await asyncio.sleep(1)
        serial_send("status")


@app.get("/")
async def index():
    return FileResponse(str(static_dir / "index.html"))


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    await ws.accept()
    ws_clients.add(ws)
    try:
        while True:
            data = await ws.receive_text()
            try:
                msg = json.loads(data)
                cmd = msg.get("cmd", "")
                if cmd:
                    if dummy_mode:
                        handle_dummy_cmd(cmd)
                    else:
                        serial_send(cmd)
            except:
                pass
    except WebSocketDisconnect:
        ws_clients.discard(ws)


# --- REST API ---

@app.post("/api/cmd")
async def api_cmd(body: dict):
    cmd = body.get("cmd", "")
    if not cmd:
        return JSONResponse({"ok": False})
    if dummy_mode:
        handle_dummy_cmd(cmd)
    else:
        serial_send(cmd)
    return JSONResponse({"ok": True})


@app.get("/api/status")
async def api_status():
    return JSONResponse({
        "temp": state.temp, "target": state.target, "duty": state.duty,
        "mode": state.mode,
        "Kp": state.Kp, "Ki": state.Ki, "Kd": state.Kd,
        "freq": state.freq, "interval": state.interval,
        "connected": state.connected or dummy_mode,
        "manual_active": state.manual_active,
        "autotune_active": state.autotune_active,
    })


@app.get("/api/history")
async def api_history(last: int = 600):
    h = list(state.history)
    return JSONResponse(h[-last:] if len(h) > last else h)


# --- Manual mode ---

@app.post("/api/manual/on")
async def manual_on(body: dict = {}):
    if state.autotune_active:
        return JSONResponse({"ok": False, "error": "autotune active"})
    state.manual_active = True
    duty = body.get("duty", 0)
    serial_send("mode=manual")
    serial_send(f"duty={duty}")
    if dummy_mode:
        handle_dummy_cmd("mode=manual")
        handle_dummy_cmd(f"duty={duty}")
    return JSONResponse({"ok": True})


@app.post("/api/manual/off")
async def manual_off():
    state.manual_active = False
    serial_send("mode=auto")
    if dummy_mode:
        handle_dummy_cmd("mode=auto")
    return JSONResponse({"ok": True})


@app.post("/api/manual/duty")
async def manual_duty(body: dict):
    if not state.manual_active:
        return JSONResponse({"ok": False, "error": "not in manual"})
    duty = body.get("duty", 0)
    serial_send(f"duty={duty}")
    if dummy_mode:
        handle_dummy_cmd(f"duty={duty}")
    return JSONResponse({"ok": True})


# --- Autotune ---

@app.post("/api/autotune/start")
async def at_start(body: dict = {}):
    if state.manual_active:
        return JSONResponse({"ok": False, "error": "manual active"})
    if state.autotune_active:
        return JSONResponse({"ok": False, "error": "already running"})
    relay_hi = body.get("relay_hi", 100)
    relay_lo = body.get("relay_lo", 0)
    noise_band = body.get("noise_band", 1.0)
    cycles = body.get("cycles", 5)
    autotune_start(relay_hi, relay_lo, noise_band, cycles)
    return JSONResponse({"ok": True})


@app.post("/api/autotune/stop")
async def at_stop():
    autotune_stop()
    return JSONResponse({"ok": True})


@app.get("/api/autotune/result")
async def at_result():
    return JSONResponse({
        "active": state.autotune_active,
        "result": state.at_result,
    })


@app.post("/api/autotune/apply")
async def at_apply(body: dict):
    tuning = body.get("type", "no_overshoot")
    r = state.at_result.get(tuning)
    if not r:
        return JSONResponse({"ok": False, "error": "no result"})

    for k, v in r.items():
        serial_send(f"{k}={v}")
        if dummy_mode:
            handle_dummy_cmd(f"{k}={v}")
        await asyncio.sleep(0.05)

    serial_send("mode=auto")
    if dummy_mode:
        handle_dummy_cmd("mode=auto")
    state.manual_active = False
    state.at_result = {}
    return JSONResponse({"ok": True, "applied": r})


@app.post("/api/autotune/discard")
async def at_discard():
    serial_send("mode=auto")
    if dummy_mode:
        handle_dummy_cmd("mode=auto")
    state.manual_active = False
    state.at_result = {}
    return JSONResponse({"ok": True})


# ============================================================
#  Entry
# ============================================================
if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--dummy", action="store_true")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--server-port", type=int, default=8000)
    args = parser.parse_args()

    dummy_mode = args.dummy

    if dummy_mode:
        print("=== DUMMY MODE ===")
        state.connected = True
        state.port = "dummy"
    else:
        if not args.port:
            import serial.tools.list_ports
            ports = list(serial.tools.list_ports.comports())
            pico = [p for p in ports if any(x in p.device.lower() for x in ("ttyacm", "usbmodem", "usbserial"))]
            if pico:
                args.port = pico[0].device
                print(f"Auto-detected: {args.port}")
            else:
                print("Ports:")
                for p in ports:
                    print(f"  {p.device}: {p.description}")
                print("\npython server.py --port <PORT>")
                print("python server.py --dummy")
                exit(1)

        print(f"Connecting {args.port}...")
        if serial_connect(args.port, args.baud):
            print(f"OK: {args.port}")
        else:
            print("Failed")
            exit(1)

    print(f"http://localhost:{args.server_port}")
    uvicorn.run(app, host=args.host, port=args.server_port, log_level="warning")
