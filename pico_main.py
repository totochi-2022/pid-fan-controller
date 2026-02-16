"""
Pico PID Fan Controller
========================
Hardware:
  MAX6675:  SCK=GP2, SO=GP4, CS=GP5  (SPI0)
  Fan PWM:  GP16 -> MOSFET SIG
  OLED:     SDA=GP0, SCL=GP1  (I2C0, SSD1315/SSD1306, optional)

Modes:
  auto   - PID temperature control (default on boot)
  manual - Fixed duty output, no temperature control

Serial: USB 115200bps, LF terminated

Data output (every control cycle):
  D,<ms>,<temp>,<target>,<duty%>,<mode>,<P>,<I>,<D_term>

Commands:
  target=60.0       target temperature [C]
  Kp=5.0            PID gains
  Ki=0.3
  Kd=1.0
  freq=25000        PWM frequency [Hz]
  interval=250      control interval [ms]
  mode=auto         PID control mode (default)
  mode=manual       manual duty mode
  duty=50           set duty [%] (manual: immediate, auto: ignored)
  status            print all parameters
  reset_pid         reset PID integral/derivative state
  oled=on/off       enable/disable OLED

Response:
  D,  -> data line
  OK, -> command accepted
  NG, -> command rejected
  E,  -> error
  S,  -> status

Set DUMMY_MODE = True to test without hardware.
"""

from machine import Pin, SPI, PWM, I2C
import sys
import select
import time

# ============================================================
#  Config
# ============================================================
DUMMY_MODE = False
OLED_ENABLED = True

# ============================================================
#  Hardware
# ============================================================
spi = SPI(0, baudrate=1000000, polarity=0, phase=0,
          sck=Pin(2), mosi=Pin(3), miso=Pin(4))
cs = Pin(5, Pin.OUT, value=1)
fan_pwm = PWM(Pin(16))

# ============================================================
#  OLED (optional)
# ============================================================
oled = None


def init_oled():
    global oled
    try:
        import ssd1306
        i2c = I2C(0, sda=Pin(0), scl=Pin(1), freq=400000)
        devices = i2c.scan()
        if 0x3C not in devices and 0x3D not in devices:
            print("OK,oled=not_found")
            return
        oled = ssd1306.SSD1306_I2C(128, 64, i2c)
        print("OK,oled=ready")
    except Exception as e:
        print(f"OK,oled=error:{e}")


def draw_big_char(fb, ch, x, y):
    import framebuf
    small = bytearray(8)
    small_fb = framebuf.FrameBuffer(small, 8, 8, framebuf.MONO_VLSB)
    small_fb.fill(0)
    small_fb.text(ch, 0, 0, 1)
    for sy in range(8):
        for sx in range(8):
            if small_fb.pixel(sx, sy):
                fb.fill_rect(x + sx * 2, y + sy * 2, 2, 2, 1)


def draw_big_text(fb, text, x, y):
    for i, ch in enumerate(text):
        draw_big_char(fb, ch, x + i * 16, y)


oled_cycle = 0
OLED_SKIP = 2


def update_oled(temp, target, duty_pct, mode):
    global oled_cycle
    if oled is None:
        return
    oled_cycle += 1
    if oled_cycle < OLED_SKIP:
        return
    oled_cycle = 0
    try:
        oled.fill(0)
        t_str = f"{temp:.1f}" if temp is not None else "ERR"
        draw_big_text(oled, t_str, 0, 0)
        oled.text("C", 112, 4, 1)
        oled.text(f"SET:{target:.1f}C", 0, 22, 1)
        oled.text(mode.upper(), 96, 22, 1)
        oled.text(f"FAN:{duty_pct:.0f}%", 0, 36, 1)
        oled.rect(0, 58, 128, 6, 1)
        w = int(duty_pct / 100.0 * 126)
        if w > 0:
            oled.fill_rect(1, 59, w, 4, 1)
        oled.show()
    except:
        pass


def oled_message(line1, line2=""):
    if oled is None:
        return
    try:
        oled.fill(0)
        oled.text(line1, 0, 16, 1)
        if line2:
            oled.text(line2, 0, 32, 1)
        oled.show()
    except:
        pass


# ============================================================
#  Parameters
# ============================================================
params = {
    "target":   60.0,
    "Kp":       5.0,
    "Ki":       0.3,
    "Kd":       1.0,
    "freq":     25000,
    "interval": 250,
    "mode":     "auto",
}

manual_duty = 0.0
current_duty_pct = 0.0

# PID state
pid_integral = 0.0
pid_prev_err = 0.0
pid_p = 0.0
pid_i = 0.0
pid_d = 0.0

# Temperature filter
temp_buf = []
TEMP_FILTER_N = 8

# Dummy
dummy_temp = 25.0

# Init
fan_pwm.freq(params["freq"])


# ============================================================
#  MAX6675
# ============================================================
def read_max6675():
    cs.value(0)
    time.sleep_us(10)
    raw = spi.read(2)
    cs.value(1)
    val = (raw[0] << 8) | raw[1]
    if val & 0x04:
        return None
    return (val >> 3) * 0.25


def read_temperature():
    global dummy_temp
    if DUMMY_MODE:
        heat = 0.5
        cool = current_duty_pct / 100.0 * 0.8
        dummy_temp += heat - cool
        dummy_temp = max(20.0, min(100.0, dummy_temp))
        return round(dummy_temp, 2)

    raw = read_max6675()
    if raw is None:
        return None
    temp_buf.append(raw)
    if len(temp_buf) > TEMP_FILTER_N:
        temp_buf.pop(0)
    return round(sum(temp_buf) / len(temp_buf), 2)


# ============================================================
#  Fan
# ============================================================
def set_fan_duty(pct):
    global current_duty_pct
    pct = max(0.0, min(100.0, pct))
    current_duty_pct = pct
    fan_pwm.duty_u16(int(pct / 100.0 * 65535))


# ============================================================
#  PID
# ============================================================
def pid_update(temp):
    global pid_integral, pid_prev_err, pid_p, pid_i, pid_d

    dt = params["interval"] / 1000.0
    err = temp - params["target"]

    pid_p = params["Kp"] * err

    pid_integral += err * dt
    pid_integral = max(-500.0, min(500.0, pid_integral))
    pid_i = params["Ki"] * pid_integral

    pid_d = params["Kd"] * (err - pid_prev_err) / dt if dt > 0 else 0.0
    pid_prev_err = err

    out = pid_p + pid_i + pid_d
    return max(0.0, min(100.0, out))


def reset_pid():
    global pid_integral, pid_prev_err, pid_p, pid_i, pid_d
    pid_integral = 0.0
    pid_prev_err = 0.0
    pid_p = 0.0
    pid_i = 0.0
    pid_d = 0.0


# ============================================================
#  Commands
# ============================================================
FLOAT_KEYS = {"target", "Kp", "Ki", "Kd"}
INT_KEYS = {"freq", "interval"}


def handle_command(line):
    global manual_duty, OLED_ENABLED, oled

    line = line.strip()
    if not line:
        return

    if line == "status":
        p = ",".join(f"{k}={v}" for k, v in params.items())
        o = "on" if (OLED_ENABLED and oled) else "off"
        print(f"S,{p},duty={manual_duty},oled={o}")
        return

    if line == "reset_pid":
        reset_pid()
        print("OK,reset_pid")
        return

    if "=" not in line:
        print(f"NG,unknown:{line}")
        return

    key, val = line.split("=", 1)
    key = key.strip()
    val = val.strip()

    if key == "mode":
        if val in ("auto", "manual"):
            old = params["mode"]
            params["mode"] = val
            if val == "auto" and old == "manual":
                reset_pid()
            elif val == "manual":
                set_fan_duty(manual_duty)
            print(f"OK,mode={val}")
        else:
            print(f"NG,invalid_mode:{val}")
        return

    if key == "duty":
        try:
            manual_duty = float(val)
            if params["mode"] == "manual":
                set_fan_duty(manual_duty)
            print(f"OK,duty={manual_duty}")
        except ValueError:
            print(f"NG,invalid:{val}")
        return

    if key == "oled":
        if val == "on":
            OLED_ENABLED = True
            if oled is None:
                init_oled()
            print("OK,oled=on")
        elif val == "off":
            OLED_ENABLED = False
            if oled:
                try:
                    oled.fill(0)
                    oled.show()
                except:
                    pass
            print("OK,oled=off")
        else:
            print(f"NG,invalid:{val}")
        return

    if key in FLOAT_KEYS:
        try:
            params[key] = float(val)
            print(f"OK,{key}={params[key]}")
        except ValueError:
            print(f"NG,invalid:{val}")
        return

    if key in INT_KEYS:
        try:
            params[key] = int(float(val))
            if key == "freq":
                fan_pwm.freq(params["freq"])
            print(f"OK,{key}={params[key]}")
        except ValueError:
            print(f"NG,invalid:{val}")
        return

    print(f"NG,unknown:{key}")


def check_serial():
    if select.select([sys.stdin], [], [], 0)[0]:
        try:
            line = sys.stdin.readline()
            if line:
                handle_command(line)
        except Exception as e:
            print(f"E,serial:{e}")


# ============================================================
#  Main
# ============================================================
def main():
    print("OK,boot")
    print(f"OK,dummy={DUMMY_MODE}")

    if OLED_ENABLED:
        init_oled()
    oled_message("PID Fan Ctrl", "Starting...")

    fan_pwm.freq(params["freq"])
    set_fan_duty(0)
    time.sleep(1)

    last = time.ticks_ms()

    while True:
        check_serial()

        now = time.ticks_ms()
        if time.ticks_diff(now, last) < params["interval"]:
            continue
        last = now

        temp = read_temperature()

        if temp is None:
            set_fan_duty(100)
            print("E,thermocouple_fault")
            if OLED_ENABLED:
                oled_message("TC ERROR!", "Fan=100%")
            continue

        mode = params["mode"]

        if mode == "auto":
            duty = pid_update(temp)
            set_fan_duty(duty)
        # manual: duty set by command, just keep outputting

        ms = time.ticks_ms()
        print(f"D,{ms},{temp},{params['target']},{current_duty_pct:.1f},{mode},{pid_p:.2f},{pid_i:.2f},{pid_d:.2f}")

        if OLED_ENABLED:
            update_oled(temp, params["target"], current_duty_pct, mode)


if __name__ == "__main__":
    main()
