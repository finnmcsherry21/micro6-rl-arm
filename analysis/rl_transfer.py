"""How far off target the real arm ends up when the commanded angles are exactly right.

    python analysis/rl_transfer.py            # writes docs/analysis/rl_transfer.png and rl_transfer.json

There are no joint encoders, so a policy never sees sag, gear play or calibration error. This drives the servo model in
rl/env.py to exact joint targets, so everything left over is an error no open-loop policy can take out.
"""
import json, os, sys
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..")); sys.path.insert(0, ROOT)
from control import kinematics as K
from rl.env import Micro6ReachEnv
OUT = ROOT+"/docs/analysis"; N = int(sys.argv[1]) if len(sys.argv) > 1 else 400
z = (0., 0.); BASE = dict(noise=z)
NOSAG = dict(stiff_big=(1e9, 1e9), stiff_small=(1e9, 1e9)); NOPLAY = dict(backlash_big=z, backlash_small=z)
NOCAL = dict(offset=z, gain=(1., 1.)); NODEAD = dict(deadband_big=z, deadband_small=z)
CAL = dict(offset=(-np.radians(.5), np.radians(.5)), gain=(.99, 1.01))          # ASSUMED result of a careful calibration
CASES = {  # label: (overrides, sag compensation)
 "only sag": ({**NOPLAY, **NOCAL, **NODEAD}, False), "only gear play": ({**NOSAG, **NOCAL, **NODEAD}, False),
 "only dead band": ({**NOSAG, **NOPLAY, **NOCAL}, False), "only calibration error (±2°)": ({**NOSAG, **NOPLAY, **NODEAD}, False),
 "everything": ({}, False), "everything, sag compensation": ({}, True),
 "everything, calibrated to ±0.5°": (CAL, False), "calibrated and sag compensation": (CAL, True)}

def run(over, comp):
    env = Micro6ReachEnv(dr={**BASE, **over}, sag_compensation=comp); e = []
    for k in range(N):
        env.reset(seed=k); rng = np.random.default_rng(10_000+k)
        while True:
            q = rng.uniform(K.LOWER, K.UPPER)*.85
            if K.table_clearance(q) > .03: break
        env.goal = K.fk(q); env.cmd = np.array(q); env.queue = [env.cmd.copy()]*(env.latency+1)      # new target; the servo model has to travel there
        for _ in range(60): *_, i = env.step(np.zeros(6))
        assert np.allclose(env.cmd, q); e.append(1e3*i["pos_err"])
    return np.array(e)

R = {}; E = []
for n, (o, c) in CASES.items():
    e = run(o, c); E.append(e); R[n] = dict(median_mm=round(float(np.median(e)), 1), p90_mm=round(float(np.percentile(e, 90)), 1), within_15mm_percent=round(100*float((e < 15).mean())))
    print(f"{n:36s}", R[n], flush=True)
json.dump(dict(targets=N, cases=R), open(OUT+"/rl_transfer.json", "w"), indent=1, ensure_ascii=False)
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": .3, "axes.axisbelow": True})
fig, ax = plt.subplots(figsize=(10, 4.6), dpi=160); y = np.arange(len(E))[::-1]
b = ax.boxplot(E, positions=y, orientation="horizontal", whis=(10, 90), showfliers=False, widths=.55, patch_artist=True, medianprops=dict(color="k"))
for k, p in enumerate(b["boxes"]): p.set_facecolor("#4c78a8" if k < 4 else "#e45756" if k == 4 else "#54a24b")
ax.axvline(15, c="k", ls=":", lw=1.2); hi = max(np.percentile(e, 90) for e in E)
for k, r in enumerate(R.values()): ax.text(hi*1.03, y[k], f"{r['within_15mm_percent']} % within 15 mm", va="center", fontsize=9)
ax.set(yticks=y, yticklabels=list(R), xlim=(0, hi*1.32), xlabel="mm from the target after settling (box: middle half, whiskers: 10 to 90 %)", title=f"Tip error with perfect commands, {N} random targets")
fig.tight_layout(); fig.savefig(OUT+"/rl_transfer.png")
