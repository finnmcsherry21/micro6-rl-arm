"""Evaluate a checkpoint, save a rollout, or run it on the real arm.

    python rl/eval.py runs/x/policy.zip --episodes 200
    python rl/eval.py ik --episodes 200                    # closed-form baseline
    python rl/eval.py runs/x/policy.zip --csv rollout.csv
    python rl/eval.py runs/x/policy.zip --port COM5        # REAL ARM: hand on the E-stop
"""
import argparse, os, sys, time
import numpy as np
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from rl.env import Micro6ReachEnv
from control import kinematics as K


def load(path):
    if path == "ik":
        def f(o, env):
            J = K.jacobian(env.cmd)[:3]; e = env.goal[:3, 3]-K.fk(env.cmd)[:3, 3]
            return np.clip(J.T@np.linalg.solve(J@J.T+1e-4*np.eye(3), e)/env.max_delta, -1, 1)
        return f
    if path.endswith(".npz"):
        z = np.load(path); return lambda o, env: np.tanh(z["W"]@((o-z["mu"])/z["sd"]))
    from stable_baselines3 import PPO, SAC
    for A in (SAC, PPO):
        try: m = A.load(path, device="cpu"); break
        except Exception as ex: err = ex
    else: raise err
    return lambda o, env: m.predict(o, deterministic=True)[0]


if __name__ == "__main__":
    p = argparse.ArgumentParser(); p.add_argument("policy"); p.add_argument("--episodes", type=int, default=100)
    p.add_argument("--mode", choices=["reach", "pose"], default="reach"); p.add_argument("--no-dr", action="store_true")
    p.add_argument("--csv"); p.add_argument("--port"); p.add_argument("--seed", type=int, default=5000)
    p.add_argument("--sag-compensation", action="store_true", help="aim high by the sag expected from K.STIFFNESS (measure it first)")
    a = p.parse_args(); pi = load(a.policy)
    env = Micro6ReachEnv(mode=a.mode, domain_randomization=not a.no_dr and not a.port, sag_compensation=a.sag_compensation); bridge = None
    if a.port:
        from control.serial_bridge import Micro6Bridge
        bridge = Micro6Bridge(a.port, stiffness=K.STIFFNESS if a.sag_compensation else None); env.lower, env.upper = np.maximum(env.lower, bridge.q_min), np.minimum(env.upper, bridge.q_max)
        bridge.home(); time.sleep(2.0); a.episodes = min(a.episodes, 5)
    err, ok, rows, ret = [], [], [], []
    try:
        for ep in range(a.episodes):
            o, i = env.reset(seed=a.seed+ep, options={"q0": env.cmd} if bridge and ep else ({"q0": np.zeros(6)} if bridge else None)); R = 0; done = False
            while not done:
                t0 = time.time(); o, r, te, tr, i = env.step(pi(o, env)); R += r; done = te or tr
                if bridge:
                    bridge.stream(env.cmd); time.sleep(max(0, env.dt-(time.time()-t0)))
                if a.csv: rows.append([ep, env.t, *env.cmd, *i["tcp"], *env.goal[:3, 3], i["pos_err"]])
            err.append(i["pos_err"]); ok.append(i["is_success"]); ret.append(R)
    finally:
        if bridge: bridge.home(); time.sleep(2.0); bridge.relax(); bridge.close()
    print(f"{a.episodes} episodes: success {100*np.mean(ok):.1f} %  final error median {1000*np.median(err):.1f} mm, 90th pct {1000*np.percentile(err, 90):.1f} mm  return {np.mean(ret):.1f}")
    if a.csv:
        np.savetxt(a.csv, rows, delimiter=",", fmt="%.5f", comments="", header="ep,t,q1,q2,q3,q4,q5,q6,x,y,z,gx,gy,gz,err"); print("wrote", a.csv)
