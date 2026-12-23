"""Worst-case joint torque, bending stress and tipping check. Prints Markdown."""
import os, sys
import numpy as np
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from control import kinematics as K

def worst(payload=0.0, n=400_000):
    rng = np.random.default_rng(1); q = rng.uniform(K.LOWER, K.UPPER, (n, 6))
    q[: n//2, 1] = np.radians(75); q[: n//4, 2:] *= 0.15          # dense sampling near full stretch
    t = np.abs(K.gravity_torque(q, payload))
    w = t.max(0)
    return w

if __name__ == "__main__":
    w = worst(); t90 = abs(K.gravity_torque(np.array([0, np.pi/2, 0, 0, 0, 0.]))); w = np.maximum(w, t90)
    print("| Joint | Servo | Worst gravity torque (N·m) | Usable (N·m) | Safety factor |\n|---|---|---|---|---|")
    for i in range(6):
        sf = K.USABLE[i]/w[i] if w[i] > 1e-6 else np.inf
        print(f"| J{i+1} | {'MG996R' if i < 3 else 'MS18'} | {w[i]:.4f} | {K.USABLE[i]:.2f} | {'n/a (vertical axis)' if i == 0 else 'n/a (load sits on the axis)' if sf > 1e4 else f'{sf:.1f}×'} |")
    lo, hi = 0.0, 0.5
    for _ in range(40):
        m = (lo+hi)/2; h = np.array([0, np.pi/2, 0, 0, 0, 0.]); tt = np.maximum(abs(K.gravity_torque(h, m)), 0)
        h3 = tt; ok = np.all(K.USABLE/np.maximum(h3, 1e-9) >= 2.0); lo, hi = (m, hi) if ok else (lo, m)
    print(f"\npayload at the grip point that keeps SF 2.0: {lo*1000:.0f} g")
    h = np.array([0, np.pi/2, 0, 0, 0, 0.]); R, p = K.joint_frames(h); c = p+np.einsum("nij,nj->ni", R, K.COM)
    base = K.ROBOT["links"]["base_link"]["mass"]; edge = 0.054; x = np.abs(c[:, 0])
    print(f"tipping over the short side: overturning {9.81*np.sum(K.MASS*np.clip(x-edge, 0, None)):.3f} N·m, restoring {9.81*(base*edge+np.sum(K.MASS*np.clip(edge-x, 0, None))):.3f} N·m")
    s = 6*w[1]/(2*5e-3*0.024**2)/1e6
    print(f"upper-arm ear bending at the J2 worst case: {s:.2f} MPa; at MG996R stall (0.98 N·m): {6*0.98/(2*5e-3*0.024**2)/1e6:.2f} MPa (PLA is about 35 MPa along the layers)")
