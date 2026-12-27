"""USB-serial bridge: radians <-> calibrated servo pulses, with limits and rate limiting.

    python control/serial_bridge.py COM5 center       # horns off: all six servos to 1500 us
    python control/serial_bridge.py COM5 calibrate    # jog, set centre / scale / end stops
    python control/serial_bridge.py COM5 home | relax | status | demo
    python control/serial_bridge.py sim demo          # no hardware

Protocol (115200 baud, one line each):
    P,<us1>,...,<us6>*<xor hex>   pulse targets      H home   R relax   E e-stop latch
    C clear e-stop                K keep-alive       ? status
"""
from __future__ import annotations
import json, os, sys, threading, time
import numpy as np
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from control import kinematics as K

CAL = os.path.join(K.ROOT, "config", "calibration.json")


def frame(us):
    b = "P,"+",".join(str(int(round(u))) for u in us)
    c = 0
    for ch in b.encode(): c ^= ch
    return f"{b}*{c:02X}\n"


class FakeSerial:
    """Stands in for the board in tests and with port='sim'."""
    def __init__(self): self.sent = []; self.rx = []; self.is_open = True
    def write(self, b): self.sent.append(b.decode()); self.rx.append(b"OK\n")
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
    def to_us(self, q): return np.clip(self.center+self.sign*self.scale*np.asarray(q, float), self.min_us, self.max_us)
    def from_us(self, us): return self.sign*(np.asarray(us, float)-self.center)/self.scale

    def _us(self, q):
        """Pulses for q, aimed a little high if sag compensation is on."""
        return self.to_us(q if self.stiffness is None else q+K.sag_compensation(q, self.stiffness, self.payload))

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

    def home(self):
        """All joints to 0 rad (arm straight up). Hold the arm near upright first: servos jump on the first pulse."""
        if self.estopped: raise RuntimeError("E-stop latched; call clear_estop()")
        if self.active: return self.move_to(np.zeros(6))
        self._cmd(frame(self._us(np.zeros(6)))); self.q = np.zeros(6); self.active = True; self._t = time.monotonic()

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
        now = time.monotonic(); dt = float(np.clip(now-self._t, 0.0, 0.1)); self._t = now
        q = np.clip(q, self.q_min, self.q_max); step = self.max_speed*dt
        new = self.q+np.clip(q-self.q, -step, step)
        if self.check_table and K.table_clearance(new) < 0.004 and K.table_clearance(new) < K.table_clearance(self.q):
            return self.q.copy()
        load, was = np.abs(K.gravity_torque(np.array([new, self.q]), self.payload))
        if np.any((load > K.CONTINUOUS) & (load > was)):                    # too heavy to hold here: only allow moves that unload the joint
            return self.q.copy()
        self.q = new; self._tx(frame(self._us(new))); return new.copy()

    def move_to(self, q, hz=50, timeout=8.0):
        q = np.clip(q, self.q_min, self.q_max); t0 = time.monotonic()
        while np.abs(self.q-q).max() > 1e-3 and time.monotonic()-t0 < timeout:
            self.stream(q); time.sleep(1/hz)
        return self.q.copy()

    def close(self):
        self._run = False
        try: self.relax()
        finally: self.ser.close()

    def save(self, path=CAL):
        for i, j in enumerate(self.cal["joints"]):
            j.update(sign=int(self.sign[i]), center_us=round(self.center[i], 1), us_per_rad=round(self.scale[i], 2), min_us=int(self.min_us[i]), max_us=int(self.max_us[i]))
        self.cal["calibrated"] = True
        with open(path, "w") as f: json.dump(self.cal, f, indent=1)


def calibrate(b):
    print("Per joint: a/d = -/+5 us, A/D = -/+25 us, 0 = this is 0 deg, l/u = this is the low/high end stop,\n"
          "s = this is a known angle (sets scale), f = flip sign, n = next joint, q = save and quit.\nSupport the arm.")
    us = b.center.copy(); b._cmd(frame(us)); b.active = True; i = 0
    while i < 6:
        k = input(f"J{i+1} {us[i]:.0f} us > ").strip()
        d = {"a": -5, "d": 5, "A": -25, "D": 25}.get(k)
        if d: us[i] = np.clip(us[i]+d, 500, 2500); b._cmd(frame(us))
        elif k == "0": b.center[i] = us[i]
        elif k == "l": b.min_us[i] = us[i]
        elif k == "u": b.max_us[i] = us[i]
        elif k == "f": b.sign[i] *= -1
        elif k == "s":
            a = np.radians(float(input("  measured joint angle, deg: ")))
            if abs(a) > 0.2: b.scale[i] = abs((us[i]-b.center[i])/a); print(f"  {b.scale[i]:.1f} us/rad")
        elif k == "n": us[i] = b.center[i]; b._cmd(frame(us)); i += 1
        elif k == "q": break
    b.save(); print("saved", CAL)


if __name__ == "__main__":
    if len(sys.argv) < 3: sys.exit(__doc__)
    port, cmd = sys.argv[1:3]; b = Micro6Bridge(port)
    try:
        if cmd == "center":
            b._cmd(frame([1500]*6)); b.active = True; input("All servos at 1500 us. Fit the horns, then press Enter to relax. ")
        elif cmd == "calibrate": calibrate(b)
        elif cmd == "home": b.home(); input("Holding home. Enter to relax. ")
        elif cmd == "status": print(b.status())
        elif cmd == "relax": b.relax()
        elif cmd == "demo":
            b.home(); time.sleep(1)
            for p in ([.17, 0, .15], [.14, .10, .15], [.14, -.10, .15], [.17, 0, .15]):
                ok, q, _ = K.reachable(p); print(p, "reachable" if ok else "skipped", np.degrees(b.move_to(q)).round(1) if ok else "")
            b.move_to(np.zeros(6))
        else: sys.exit(__doc__)
    finally: b.close()
