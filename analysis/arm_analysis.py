"""Torque, payload, sag, vibration, power and heat numbers for docs/ENGINEERING_ANALYSIS.md.

    python analysis/fea_links.py && python analysis/arm_analysis.py      # writes docs/analysis/*.png and arm.json

Values marked ASSUMED are engineering guesses, not data. Change them here once the arm has been measured.
"""
import json, os, sys
import numpy as np, mujoco as mj, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from scipy.linalg import eigh
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..")); sys.path.insert(0, ROOT)
from control import kinematics as K
OUT = ROOT+"/docs/analysis"; FEA = json.load(open(OUT+"/fea.json")); R = {}
BIG = np.array([1, 1, 1, 0, 0, 0], bool); w = np.where
FLAT = np.array([0, np.pi/2, 0, 0, 0, 0.]); LIM = np.array([0, np.radians(75), np.radians(15), 0, 0, 0.])
STALL = K.STALL                                                 # N.m: MG996R at 6.0 V, MS18 interpolated to 5.2 V (sellers' data)
CONT = K.CONTINUOUS                                             # ASSUMED 40 % of stall may be held for minutes
KJ = {"soft": w(BIG, 6., 1.), "middle": w(BIG, 12., 1.8), "stiff": w(BIG, 25., 4.)}      # N.m/rad ASSUMED servo loop + gears
PLAY = {"low": np.radians(w(BIG, .25, .5)), "high": np.radians(w(BIG, 1., 2.))}          # rad ASSUMED total play
plt.rcParams.update({"font.size": 9, "axes.grid": True, "grid.alpha": .3, "axes.axisbelow": True})

# ------------------------------------------------------------------ 1 torque
rng = np.random.default_rng(1); n = 200_000; Q = rng.uniform(K.LOWER, K.UPPER, (n, 6)); Q[:n//2, 1] = np.radians(75); Q[:n//4, 2:] *= .15; Q[0] = FLAT
hold = np.abs(K.gravity_torque(Q)).max(0)
m = mj.MjModel.from_xml_path(ROOT+"/urdf/micro6_arm.urdf"); m.dof_damping[:] = 0; m.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONSTRAINT; d = mj.MjData(m)
SPEED, ACC = np.array([2, 2, 2, 3.5, 3.5, 3.5]), np.array([30., 30, 30, 60, 60, 60])          # bridge speed limit, firmware ramp
def dynamic(acc, N=40_000):
    r = np.random.default_rng(2); t = np.zeros((N, 6))
    for i in range(N):
        d.qpos[:] = Q[i*2] if i % 2 else FLAT+[r.uniform(-1, 1), 0, 0, 0, 0, 0]; d.qvel[:] = SPEED*r.choice([-1, 0, 1], 6)
        d.qacc[:] = acc*r.choice([-1, 0, 1], 6); mj.mj_inverse(m, d); t[i] = d.qfrc_inverse
    return np.abs(t)
def step_acc(): return SPEED/.02                               # old firmware: full speed inside one 20 ms pulse
one = np.zeros((6, 2))
for j in range(6):                                             # one joint ramping, others still
    for k, a in enumerate((ACC, step_acc())):
        d.qpos[:] = FLAT; d.qvel[:] = 0; d.qacc[:] = 0; d.qacc[j] = -a[j]; mj.mj_inverse(m, d); up = abs(d.qfrc_inverse[j]); d.qacc[j] = a[j]; mj.mj_inverse(m, d); one[j, k] = max(up, abs(d.qfrc_inverse[j]))
allj = dynamic(ACC).max(0)
pay = np.linspace(0, .15, 61); T2 = np.array([abs(K.gravity_torque(FLAT, p)) for p in pay])
def payload(lim): return float(np.interp(0, -(lim/np.maximum(T2, 1e-9)).min(1)+1, pay))
R["torque"] = {"hold_Nm": hold.round(4).tolist(), "stall_Nm": STALL.round(3).tolist(), "continuous_Nm": CONT.round(3).tolist(), "one_joint_ramp_Nm": one[:, 0].round(3).tolist(),
   "one_joint_no_ramp_Nm": one[:, 1].round(3).tolist(), "all_joints_worst_Nm": allj.round(3).tolist(), "SF_stall_hold": (STALL/np.maximum(hold, 1e-6)).round(2).tolist(), "SF_cont_hold": (CONT/np.maximum(hold, 1e-6)).round(2).tolist(), "SF_stall_all_joints": (STALL/allj).round(2).tolist()}
R["payload_g"] = {"usable_SF2": round(1e3*payload(K.USABLE/2), 1), "continuous_SF1": round(1e3*payload(CONT), 1), "continuous_30pct_SF1": round(1e3*payload(.3*STALL), 1), "usable_SF1.5": round(1e3*payload(K.USABLE/1.5), 1)}
Rf, pf = K.joint_frames(FLAT); xc = (pf+np.einsum("nij,nj->ni", Rf, K.COM))[:, 0]; xs = xc.copy(); xs[2:] -= .025; xs[1] -= .0125
R["option_upper_arm_25mm_shorter_J2_Nm"] = round(float((K.MASS[1:]*9.81*xs[1:]).sum()), 3)
fig, ax = plt.subplots(1, 3, figsize=(15, 4.4), dpi=160); x = np.arange(6)
for k, (v, l, c) in enumerate(((hold, "holding still, worst pose", "#4c78a8"), (allj, "all joints ramping at once, worst case", "#f58518"))): ax[0].bar(x+(k-.5)*.36, v/STALL*100, .34, label=l, color=c)
ax[0].axhline(40, c="k", ls="--", lw=1); ax[0].text(5.5, 42, "minutes-long hold (assumed 40 %)", ha="right", fontsize=7.5); ax[0].set(xticks=x, xticklabels=[f"J{i+1}" for i in x], ylabel="% of stall torque", ylim=(0, 105), title="Load on each servo"); ax[0].legend(fontsize=7.5)
ax[1].plot(pay*1e3, T2[:, 1], lw=2); [ax[1].axhline(v, ls=s, c=c, lw=1, label=l) for v, s, c, l in ((STALL[1], "-", "r", "stall"), (.65, "--", "orange", "usable, short moves (0.65)"), (CONT[1], "--", "k", "hold for minutes (0.43, assumed)"))]
ax[1].set(xlabel="payload at the grip point (g)", ylabel="J2 torque (N·m)", ylim=(0, 1.2), title="J2, arm straight out"); ax[1].legend(fontsize=7.5)

# -------------------------------------------------------------------- 2 sag
zj = [.115, .225, .280, .320, .368]; z2, z3 = .115, .225; tip = float(K.fk(np.zeros(6))[2, 3]); LEV = np.array([0, tip-z2, tip-z3, 0, tip-.320, 0])
tau = abs(K.gravity_torque(FLAT)); f = lambda n, k="hold": FEA[n][k]["fine"]
def links(s=""):
    k = "hold"+s; return {"shoulder bracket": f("shoulder_bracket", k)["dx_mm"]+f("shoulder_bracket", k)["rot_rad"]*(tip-z2)*1e3, "upper arm": f("upper_arm", k)["dx_mm"]+f("upper_arm", k)["rot_rad"]*(tip-z3)*1e3, "forearm": f("forearm", k)["dx_mm"]+f("forearm", k)["rot_rad"]*(tip-.262)*1e3}
sag = {k: (tau/v*LEV*1e3) for k, v in KJ.items()}; play = {k: float((v*LEV).sum()*1e3) for k, v in PLAY.items()}
R["sag_mm"] = {"printed_links": {k: round(v, 2) for k, v in links().items()}, "printed_links_servo_screws_loose": {k: round(v, 2) for k, v in links("_servo_ignored").items()}, "joints_J2_J3_J5": {k: [round(float(v[i]), 2) for i in (1, 2, 4)] for k, v in sag.items()}, "joints_total": {k: round(float(v.sum()), 1) for k, v in sag.items()}, "play_total_J2_J3_J5": {k: round(v, 1) for k, v in play.items()}}
lab = ["printed\nlinks", "same, servo\nscrews loose", "servo give\n(stiff)", "servo give\n(middle)", "servo give\n(soft)", "gear play\n(low)", "gear play\n(high)"]
val = [sum(links().values()), sum(links("_servo_ignored").values()), sag["stiff"].sum(), sag["middle"].sum(), sag["soft"].sum(), play["low"], play["high"]]
b = ax[2].bar(range(7), val, color=["#54a24b"]*2+["#e45756"]*3+["#b279a2"]*2); ax[2].bar_label(b, fmt="%.1f", fontsize=8); ax[2].set_xticks(range(7), lab, fontsize=7); ax[2].set(ylabel="mm at the grip point", title="Where the tip error comes from (arm straight out)"); ax[2].axhline(15, c="k", ls=":", lw=1); ax[2].text(0, 15.3, "RL success radius 15 mm", fontsize=7.5)
fig.tight_layout(); fig.savefig(OUT+"/torque_and_sag.png"); plt.close(fig)

# -------------------------------------------------------------- 3 vibration
def modes(q, kj, arm=0.):
    d.qpos[:] = q; d.qvel[:] = 0; mj.mj_forward(m, d); M = np.zeros((6, 6)); [mj.mj_mulM(m, d, M[k], e) for k, e in enumerate(np.eye(6))]; return np.sqrt(eigh(np.diag(kj), M+np.diag(w(BIG, arm, arm/30)), eigvals_only=True))/2/np.pi
R["modes_Hz"] = {p: {k: modes(q, v).round(1).tolist() for k, v in KJ.items()} for p, q in (("straight_out", FLAT), ("upright", FLAT*0), ("bent", np.array([0, .5, 1., 0, .5, 0])))}
R["first_mode_with_rotor_inertia_0.005"] = modes(FLAT, KJ["middle"], .005)[0].round(1).item()
ks = np.linspace(4, 30, 60); fig, ax = plt.subplots(1, 3, figsize=(15, 4.2), dpi=160)
for nme, q in (("straight out", FLAT), ("upright", FLAT*0), ("bent", np.array([0, .5, 1., 0, .5, 0]))): ax[0].plot(ks, [modes(q, w(BIG, k, k*.15))[0] for k in ks], label=nme)
ax[0].axhline(20, c="k", ls="--", lw=1); ax[0].text(4, 20.4, "20 Hz: policy steps", fontsize=7.5); ax[0].axhline(50, c="r", ls="--", lw=1); ax[0].text(4, 50.5, "50 Hz: servo pulses", fontsize=7.5)
ax[0].set(xlabel="MG996R joint stiffness (N·m/rad), assumed", ylabel="first natural frequency (Hz)", ylim=(0, 56), title="Wobble frequency"); ax[0].legend(fontsize=7.5)

# ------------------------------------------------------------------ 4 power
I_ST, I_RUN = {"MG": 2.5, "MS": 1.45}, {"MG": .9, "MS": .5}      # A, sellers' data (MG stall 1.4-2.5, MS18 stall 1.3-1.6 at 4.8-6 V)
old = {"J1": 2.5, "J2": 2.5, "J3": 2.5, "J4+J5+J6": 3*1.45, "gripper": 1.45}; new = {"J1": 2.5, "J2": 2.5, "J3": 2.5, "J4+J5": 2*1.45, "J6+gripper": 2*1.45}
V = {"J1": 6, "J2": 6, "J3": 6}; eff, vb = .85, 10.8
inp = lambda r: sum(V.get(k, 5.2)*i for k, i in r.items())/eff/vb
run = 3*.9*6+4*.5*5.2
R["power"] = {"rail_stall_A_before": old, "rail_stall_A_after": new, "battery_all_stalled_A": round(inp(new), 1), "battery_all_running_A": round(run/eff/vb, 1), "battery_J1_J2_stalled_rest_running_A": round((2*2.5*6+.9*6+4*.5*5.2)/eff/vb, 1)}
RL = {"servo lead 0.3 m, 26 AWG, 2 cores": .080, "Dupont 0.30 m, 28 AWG, 2 cores": .128, "contacts (6 x 20 mOhm, ASSUMED)": .12}; r = sum(RL.values())
R["wiring"] = {**RL, "total_ohm": round(r, 3), "drop_at_stall_V": round(2.5*r, 2), "drop_at_stall_doubled_V": round(2.5*(r-.064-.06), 2), "ground_shift_at_stall_V": round(1.25*r, 2), "cap_dip_V": round(2.5*100e-6/1000e-6, 2)}
i = np.arange(5); ax[1].bar(i-.18, list(old.values()), .34, label="before", color="#e45756"); ax[1].bar(i+.18, list(new.values()), .34, label="now", color="#54a24b")
ax[1].axhline(3, c="r", lw=1); ax[1].text(-.4, 3.05, "LM2596 limit, short peaks", fontsize=7.5); ax[1].axhline(2, c="k", ls="--", lw=1); ax[1].text(-.4, 2.05, "LM2596 continuous", fontsize=7.5)
ax[1].set_xticks(i, ["J1", "J2", "J3", "J4 J5 (+J6)", "gripper (+J6)"], fontsize=8); ax[1].set(ylabel="A, every servo on the board stalled", title="Load on each converter"); ax[1].legend(fontsize=7.5)

# ------------------------------------------------------------------- 5 heat
def heat(watts, t, amb=25.):                                      # ASSUMED two lumps: motor 11 J/K, case 36 J/K, 8 K/W between, 15 K/W case to air
    T = np.array([amb, amb]); o = []; dt = t[1]-t[0]
    for _ in t:
        o.append(T.copy()); q = (T[0]-T[1])/8; T = T+dt*np.array([(watts-q)/11, (q-(T[1]-amb)/15)/36])
    return np.array(o)
Rm = 6/2.5; Ih = hold[1]/STALL[1]*2.5; Ph = Ih**2*Rm; t = np.arange(0, 3600, 1.); H, S = heat(Ph, t), heat(15., t)
first = lambda a, v: float(t[np.argmax(a > v)]) if (a > v).any() else None
R["heat"] = {"J2_hold_A": round(Ih, 2), "J2_hold_W": round(Ph, 2), "hold_motor_C": round(H[-1, 0], 1), "hold_case_C": round(H[-1, 1], 1), "stall_W": 15.0, "stall_motor_130C_s": first(S[:, 0], 130), "stall_case_55C_s": first(S[:, 1], 55)}
ax[2].plot(t/60, H[:, 1], label="J2 holding straight out: case", c="#4c78a8"); ax[2].plot(t/60, S[:, 0], label="stalled: motor", c="#e45756"); ax[2].plot(t/60, S[:, 1], label="stalled: case", c="#f58518")
ax[2].axhline(55, c="k", ls="--", lw=1); ax[2].text(20, 57, "PLA pocket softens", fontsize=7.5, ha="right"); ax[2].axhline(130, c="r", ls="--", lw=1); ax[2].text(20, 132, "motor winding damage", fontsize=7.5, ha="right"); ax[2].set(xlim=(0, 20), ylim=(20, 180), xlabel="minutes", ylabel="°C in a 25 °C room", title="MG996R heat (estimate)"); ax[2].legend(fontsize=7.5, loc="center right")
fig.tight_layout(); fig.savefig(OUT+"/vibration_power_heat.png"); plt.close(fig)

# ----------------------------------------------------- 6 screws, hub, tipping
MB = f("shoulder_bracket", "stall"); Mst = FEA["shoulder_bracket"]["stall"]["M_Nmm"]+FEA["shoulder_bracket"]["stall"]["F_N"]*44
F_ins = Mst*(12+6)/(2*6**2+2*18**2)
base = K.ROBOT["links"]["base_link"]["mass"]; edge = .054; xa = np.abs(xc)
R["joints"] = {"M2_horn_screw_shear_N_at_stall": round(1079/(4*7.3), 1), "PLA_bearing_MPa_under_horn_screw": round(1079/(4*7.3)/(2*5), 1), "bracket_screw_pull_N_at_J2_stall": round(F_ins, 1),
  "tipping_Nm": round(9.81*float((K.MASS*np.clip(xa-edge, 0, None)).sum()), 3), "restoring_Nm": round(9.81*float(base*edge+(K.MASS*np.clip(edge-xa, 0, None)).sum()), 3)}
json.dump(R, open(OUT+"/arm.json", "w"), indent=1); print(json.dumps(R, indent=1))
