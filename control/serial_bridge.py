"""USB-serial bridge (V3): radians <-> calibrated servo pulses for J1-J6 + Gripper, with limits, torque guard & NVS sync.

    python control/serial_bridge.py COM5 center       # horns off: all 7 servos to neutral
    python control/serial_bridge.py COM5 calibrate    # V3 jig-guided 2-point calibration + gripper + NVS flash
    python control/serial_bridge.py COM5 home | relax | status | demo | grip_open | grip_close
    python control/serial_bridge.py sim demo          # no hardware

Protocol (115200 baud, one line each):
    P,<u1>,...,<u6>[,<u7>]*<xor hex>   6- or 7-joint pulse targets
    G,<us|OPEN|CLOSE>                  gripper target
    J,<idx 0..6>,<us>                  single-joint calibration jog
    CAL,GET | CAL,SET,<i,c,min,max> | CAL,SAVE | CAL,RESET
    H home   R relax   E e-stop latch   C clear e-stop   K keep-alive   ? status
"""
from __future__ import annotations
import json, os, sys, threading, time
import numpy as np
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from control import kinematics as K

CAL = os.path.join(K.ROOT, "config", "calibration.json")


def frame(us):
    b = "P," + ",".join(str(int(round(u))) for u in us)
    c = 0
    for ch in b.encode(): c ^= ch
    return f"{b}*{c:02X}\n"


class FakeSerial:
    """Stands in for the board in tests and with port='sim'."""
    def __init__(self): self.sent = []; self.rx = []; self.is_open = True
    def write(self, b):
        s = b.decode()
        self.sent.append(s)
        if s.startswith("?"):
            self.rx.append(b"OK MICRO6 ACTIVE 1500 1500 1500 1500 1500 1500 1200\n")
        elif s.startswith("CAL,GET"):
            self.rx.append(b"OK CAL 1500:700:2300 1500:750:2250 1500:700:2300 1500:700:2300 1500:750:2250 1500:700:2300 1200:1000:2000\n")
        else:
            self.rx.append(b"OK\n")
    def readline(self): return self.rx.pop(0) if self.rx else b""
    def reset_input_buffer(self): self.rx.clear()
    def close(self): self.is_open = False


class Micro6Bridge:
    def __init__(self, port, cal=CAL, max_speed=(2.0, 2.0, 2.0, 3.5, 3.5, 3.5), keepalive=True, check_table=True,
                 payload=0.0, stiffness=None):
        """payload: kg in the jaws, for the torque guard. stiffness: six measured N*m/rad values turn on sag compensation."""
        with open(cal) as f: self.cal = json.load(f)
        j = self.cal["joints"]; g = lambda k: np.array([x[k] for x in j], float)
        self.sign, self.center, self.scale, self.min_us, self.max_us = g("sign"), g("center_us"), g("us_per_rad"), g("min_us"), g("max_us")
        grp = self.cal.get("gripper", {"open_us": 1200, "close_us": 1800, "min_us": 1000, "max_us": 2000, "center_us": 1200})
        self.grip_open_us = float(grp.get("open_us", 1200))
        self.grip_close_us = float(grp.get("close_us", 1800))
        self.grip_min_us = float(grp.get("min_us", 1000))
        self.grip_max_us = float(grp.get("max_us", 2000))
        self.grip_us = self.grip_open_us

        lo, hi = self.from_us(self.min_us), self.from_us(self.max_us)
        self.q_min, self.q_max = np.maximum(K.LOWER, np.minimum(lo, hi)), np.minimum(K.UPPER, np.maximum(lo, hi))
        self.max_speed, self.check_table = np.asarray(max_speed, float), check_table
        self.payload, self.stiffness = float(payload), None if stiffness is None else np.asarray(stiffness, float)
        self.q = np.zeros(6); self.active = self.estopped = False; self._t = time.monotonic(); self._lock = threading.RLock()
        if port == "sim":
            self.ser = FakeSerial()
        else:
            import serial                                   # pip install pyserial
            self.ser = serial.Serial(); self.ser.port, self.ser.baudrate, self.ser.timeout = port, 115200, 0.2
            self.ser.dtr = self.ser.rts = False             # do not hold the ESP32 in reset
            self.ser.open(); time.sleep(2.0); self.ser.reset_input_buffer()      # Mega resets on open
        self._run = keepalive
        if keepalive: threading.Thread(target=self._beat, daemon=True).start()

    # --------------------------------------------------------- conversions
    def to_us(self, q): return np.clip(self.center + self.sign * self.scale * np.asarray(q, float), self.min_us, self.max_us)
    def from_us(self, us): return self.sign * (np.asarray(us, float) - self.center) / self.scale

    def _us(self, q):
        """Pulses for J1-J6 (aimed a little high if sag compensation is on)."""
        return self.to_us(q if self.stiffness is None else q + K.sag_compensation(q, self.stiffness, self.payload))

    def _us7(self, q):
        """7-channel pulse vector: J1-J6 plus current gripper pulse."""
        return np.append(self._us(q), self.grip_us)

    # ------------------------------------------------------------ commands
    def _tx(self, s, reply=False):
        with self._lock:
            if reply: self.ser.reset_input_buffer()
            self.ser.write(s.encode())
            return self.ser.readline().decode(errors="replace").strip() if reply else None

    def _beat(self):
        while self._run:
            time.sleep(0.15)
            try:
                if self.active and self._run: self._tx("K\n")
            except Exception: return

    def _cmd(self, s):
        r = self._tx(s, True)
        if not r.startswith("OK"): raise RuntimeError(f"board replied {r!r}")
        return r

    def home(self):
        """All joints to 0 rad (arm straight up) and gripper open. Hold the arm near upright first."""
        if self.estopped: raise RuntimeError("E-stop latched; call clear_estop()")
        if self.active: return self.move_to(np.zeros(6))
        self.grip_us = self.grip_open_us
        self._cmd(frame(self._us7(np.zeros(6)))); self.q = np.zeros(6); self.active = True; self._t = time.monotonic()

    def set_gripper(self, value):
        """Set gripper: 0.0 (open) .. 1.0 (closed), or raw pulse width in microseconds (> 1.0)."""
        if self.estopped: raise RuntimeError("E-stop latched; call clear_estop()")
        if value <= 1.0:
            frac = float(np.clip(value, 0.0, 1.0))
            u = self.grip_open_us + frac * (self.grip_close_us - self.grip_open_us)
        else:
            u = float(value)
        self.grip_us = float(np.clip(u, self.grip_min_us, self.grip_max_us))
        self._cmd(f"G,{int(round(self.grip_us))}\n")
        self.active = True
        return self.grip_us

    def open_gripper(self): return self.set_gripper(0.0)
    def close_gripper(self): return self.set_gripper(1.0)

    def jog(self, idx, us):
        """Single-joint calibration jog (idx 0..6)."""
        if self.estopped: raise RuntimeError("E-stop latched; call clear_estop()")
        self._cmd(f"J,{int(idx)},{int(round(us))}\n")
        self.active = True

    def push_calibration(self):
        """Write current J1-J6 + gripper calibration & soft limits to firmware NVS/EEPROM."""
        for i in range(6):
            self._cmd(f"CAL,SET,{i},{int(round(self.center[i]))},{int(round(self.min_us[i]))},{int(round(self.max_us[i]))}\n")
        self._cmd(f"CAL,SET,6,{int(round(self.grip_open_us))},{int(round(self.grip_min_us))},{int(round(self.grip_max_us))}\n")
        self._cmd("CAL,SAVE\n")

    def pull_calibration(self):
        """Read firmware calibration string."""
        return self._cmd("CAL,GET\n")

    def relax(self):
        """PWM off. Servos go limp and stay cool; the arm will sag, so support it."""
        self._tx("R\n"); self.active = False

    def estop(self):
        self._tx("E\n"); self.active = False; self.estopped = True

    def clear_estop(self):
        self._cmd("C\n"); self.estopped = False

    def status(self): return self._tx("?\n", True)

    def stream(self, q):
        """One real-time target. Limits, table guard, torque guard and speed are enforced here; returns the angles really sent."""
        if self.estopped: raise RuntimeError("E-stop latched; call clear_estop()")
        if not self.active: raise RuntimeError("call home() before stream()")
        q = np.asarray(q, float)
        if q.shape != (6,) or not np.isfinite(q).all(): raise ValueError("q must be six finite radians")
        now = time.monotonic(); dt = float(np.clip(now - self._t, 0.0, 0.1)); self._t = now
        q = np.clip(q, self.q_min, self.q_max); step = self.max_speed * dt
        new = self.q + np.clip(q - self.q, -step, step)
        if self.check_table and K.table_clearance(new) < 0.004 and K.table_clearance(new) < K.table_clearance(self.q):
            return self.q.copy()
        load, was = np.abs(K.gravity_torque(np.array([new, self.q]), self.payload))
        if np.any((load > K.CONTINUOUS) & (load > was)):
            return self.q.copy()
        self.q = new; self._tx(frame(self._us7(new))); return new.copy()

    def move_to(self, q, hz=50, timeout=8.0):
        q = np.clip(q, self.q_min, self.q_max); t0 = time.monotonic()
        while np.abs(self.q - q).max() > 1e-3 and time.monotonic() - t0 < timeout:
            self.stream(q); time.sleep(1 / hz)
        return self.q.copy()

    def close(self):
        self._run = False
        try: self.relax()
        finally: self.ser.close()

    def save(self, path=CAL):
        for i, j in enumerate(self.cal["joints"]):
            j.update(sign=int(self.sign[i]), center_us=round(float(self.center[i]), 1),
                     us_per_rad=round(float(self.scale[i]), 2), min_us=int(self.min_us[i]), max_us=int(self.max_us[i]))
        self.cal["gripper"] = {
            "name": "GRIP", "gpio_esp32": 19, "pin_mega2560": 9,
            "open_us": int(round(self.grip_open_us)), "close_us": int(round(self.grip_close_us)),
            "min_us": int(round(self.grip_min_us)), "max_us": int(round(self.grip_max_us)),
            "center_us": int(round(self.grip_open_us)),
        }
        self.cal["calibrated"] = True
        with open(path, "w") as f: json.dump(self.cal, f, indent=1)


def calibrate(b):
    """V3 jig-guided calibration: zero jig (<= +-0.4 deg) + two-point +-45 deg scale + gripper + NVS flash."""
    print("Micro6-RL V3 Jig-Guided Calibration")
    print("Keys: z/x = -/+1 us (fine), a/d = -/+5 us, A/D = -/+25 us")
    print("      0 = set 0 deg (use P_cal_zero_jig_V3), + = set +45 deg, - = set -45 deg (use P_cal_angle_gauge_V3)")
    print("      l/u = set low/high soft limit, s = custom angle deg, f = flip sign, n = next joint, q = save & flash NVS")
    us = np.append(b.center.copy(), b.grip_open_us)
    b._cmd(frame(us)); b.active = True
    i = 0
    while i < 6:
        u_plus, u_minus = None, None
        while True:
            k = input(f"J{i+1} {us[i]:.0f} us (ctr={b.center[i]:.0f} scale={b.scale[i]:.1f}) > ").strip()
            d = {"z": -1, "x": 1, "a": -5, "d": 5, "A": -25, "D": 25}.get(k)
            if d:
                us[i] = np.clip(us[i] + d, 500, 2500); b._cmd(frame(us))
            elif k == "0":
                b.center[i] = us[i]; print(f"  J{i+1} center = {b.center[i]:.0f} us")
            elif k == "+":
                u_plus = us[i]; print(f"  J{i+1} +45 deg = {u_plus:.0f} us")
                if u_minus is not None:
                    b.scale[i] = abs(u_plus - u_minus) / (np.pi / 2.0)
                    b.sign[i] = 1 if u_plus > u_minus else -1
                    b.center[i] = 0.5 * (u_plus + u_minus)
                    print(f"  2-pt fit: ctr={b.center[i]:.1f} us, scale={b.scale[i]:.2f} us/rad, sign={int(b.sign[i])}")
            elif k == "-":
                u_minus = us[i]; print(f"  J{i+1} -45 deg = {u_minus:.0f} us")
                if u_plus is not None:
                    b.scale[i] = abs(u_plus - u_minus) / (np.pi / 2.0)
                    b.sign[i] = 1 if u_plus > u_minus else -1
                    b.center[i] = 0.5 * (u_plus + u_minus)
                    print(f"  2-pt fit: ctr={b.center[i]:.1f} us, scale={b.scale[i]:.2f} us/rad, sign={int(b.sign[i])}")
            elif k == "l": b.min_us[i] = us[i]
            elif k == "u": b.max_us[i] = us[i]
            elif k == "f": b.sign[i] *= -1
            elif k == "s":
                a = np.radians(float(input("  measured joint angle, deg: ")))
                if abs(a) > 0.2: b.scale[i] = abs((us[i] - b.center[i]) / a); print(f"  {b.scale[i]:.1f} us/rad")
            elif k == "n": us[i] = b.center[i]; b._cmd(frame(us)); i += 1; break
            elif k == "q": i = 99; break
    if i == 6:
        print("Gripper calibration (o = set open, c = set closed, n/q = finish):")
        while True:
            k = input(f"GRIP {us[6]:.0f} us > ").strip()
            d = {"z": -1, "x": 1, "a": -5, "d": 5, "A": -25, "D": 25}.get(k)
            if d: us[6] = np.clip(us[6] + d, 500, 2500); b.set_gripper(us[6])
            elif k == "o": b.grip_open_us = us[6]; b.grip_min_us = min(b.grip_min_us, us[6])
            elif k == "c": b.grip_close_us = us[6]; b.grip_max_us = max(b.grip_max_us, us[6])
            elif k in ("n", "q"): break
    b.save()
    try: b.push_calibration(); print("saved", CAL, "and flashed to firmware NVS/EEPROM")
    except Exception as e: print("saved", CAL, "(firmware sync skipped:", e, ")")


if __name__ == "__main__":
    if len(sys.argv) < 3: sys.exit(__doc__)
    port, cmd = sys.argv[1:3]; b = Micro6Bridge(port)
    try:
        if cmd == "center":
            b._cmd(frame([1500, 1500, 1500, 1500, 1500, 1500, 1200])); b.active = True
            input("All 7 servos at neutral. Fit the horns, then press Enter to relax. ")
        elif cmd == "calibrate": calibrate(b)
        elif cmd == "home": b.home(); input("Holding home. Enter to relax. ")
        elif cmd == "grip_open": b.open_gripper(); input("Gripper open. Enter to relax. ")
        elif cmd == "grip_close": b.close_gripper(); input("Gripper closed. Enter to relax. ")
        elif cmd == "status": print(b.status())
        elif cmd == "relax": b.relax()
        elif cmd == "demo":
            b.home(); b.open_gripper(); time.sleep(0.5)
            for p in ([.17, 0, .15], [.14, .10, .15], [.14, -.10, .15], [.17, 0, .15]):
                ok, q, _ = K.reachable(p); print(p, "reachable" if ok else "skipped", np.degrees(b.move_to(q)).round(1) if ok else "")
            b.close_gripper(); time.sleep(0.3); b.open_gripper()
            b.move_to(np.zeros(6))
        else: sys.exit(__doc__)
    finally: b.close()
