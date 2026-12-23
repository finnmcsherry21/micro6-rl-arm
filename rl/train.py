"""Train a reaching policy.

    python rl/train.py --algo sac --steps 200000          # Stable-Baselines3
    python rl/train.py --algo ppo --steps 2000000 --envs 8
    python rl/train.py --algo ars --iters 200             # NumPy only, no other installs

Writes runs/<name>/policy.zip (SB3) or runs/<name>/policy.npz (ARS).
"""
import argparse, os, sys, time
import numpy as np
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from rl.env import Micro6ReachEnv


def make(a, rank=0):
    def f():
        e = Micro6ReachEnv(mode=a.mode, reward=a.reward, domain_randomization=not a.no_dr)
        try:
            from stable_baselines3.common.monitor import Monitor
            return Monitor(e, info_keywords=("is_success",))
        except ImportError:
            return e
    return f


def train_sb3(a, out):
    from stable_baselines3 import PPO, SAC
    from stable_baselines3.common.vec_env import DummyVecEnv, SubprocVecEnv
    env = (SubprocVecEnv if a.algo == "ppo" and a.envs > 1 else DummyVecEnv)([make(a, i) for i in range(a.envs)])
    kw = dict(verbose=1, seed=a.seed, device=a.device)
    if a.algo == "sac":
        m = SAC("MlpPolicy", env, learning_rate=7e-4, gamma=0.95, batch_size=256, buffer_size=300_000, learning_starts=2000,
                train_freq=1, gradient_steps=a.grad_steps, policy_kwargs=dict(net_arch=[256, 256]), **kw)
    else:
        m = PPO("MlpPolicy", env, n_steps=512, batch_size=512, gamma=0.95, gae_lambda=0.9, ent_coef=0.0, learning_rate=3e-4,
                policy_kwargs=dict(net_arch=[256, 256], log_std_init=-0.7), **kw)
    m.learn(a.steps, log_interval=20); m.save(os.path.join(out, "policy.zip")); print("saved", out+"/policy.zip")


def rollout(W, mu, sd, env, seed):
    o, _ = env.reset(seed=seed); R = 0
    while True:
        o, r, te, tr, info = env.step(np.tanh(W@((o-mu)/sd))); R += r
        if te or tr: return R, info


def train_ars(a, out):
    """Augmented random search (Mania 2018), linear policy. A smoke-test learner, not a strong one."""
    env = Micro6ReachEnv(mode=a.mode, reward=a.reward, domain_randomization=not a.no_dr, max_steps=60)
    rng = np.random.default_rng(a.seed); n = env.observation_space.shape[0]; W = np.zeros((6, n)); obs = []
    for s in range(20):
        o, _ = env.reset(seed=s)
        for _ in range(20): o, *_ = env.step(rng.uniform(-1, 1, 6)); obs.append(o)
    mu, sd = np.mean(obs, 0), np.std(obs, 0)+1e-3; N, top, nu, lr = 16, 8, 0.05, 0.04; seed = 10_000
    for it in range(a.iters):
        D = rng.normal(size=(N, 6, n)); res = []
        for k in range(N):
            sds = [seed+k*4+j for j in range(4)]
            res.append([np.mean([rollout(W+g*nu*D[k], mu, sd, env, s)[0] for s in sds]) for g in (1, -1)])
        seed += N*4; res = np.array(res); idx = np.argsort(-res.max(1))[:top]
        W += lr/(top*(res[idx].std()+1e-6))*sum((res[i, 0]-res[i, 1])*D[i] for i in idx)
        if it % 10 == 0 or it == a.iters-1:
            ev = [rollout(W, mu, sd, env, s)[1] for s in range(1000, 1030)]
            print(f"iter {it:4d}  mean final error {1000*np.mean([e['pos_err'] for e in ev]):6.1f} mm  success {100*np.mean([e['is_success'] for e in ev]):.0f} %", flush=True)
    np.savez(os.path.join(out, "policy.npz"), W=W, mu=mu, sd=sd, mode=a.mode); print("saved", out+"/policy.npz")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--algo", choices=["sac", "ppo", "ars"], default="sac"); p.add_argument("--steps", type=int, default=200_000)
    p.add_argument("--iters", type=int, default=200); p.add_argument("--envs", type=int, default=4); p.add_argument("--grad-steps", type=int, default=2)
    p.add_argument("--mode", choices=["reach", "pose"], default="reach"); p.add_argument("--reward", choices=["dense", "sparse"], default="dense")
    p.add_argument("--no-dr", action="store_true"); p.add_argument("--device", default="auto"); p.add_argument("--seed", type=int, default=0); p.add_argument("--name")
    a = p.parse_args(); out = os.path.join("runs", a.name or f"{a.algo}_{a.mode}_{time.strftime('%m%d_%H%M%S')}"); os.makedirs(out, exist_ok=True)
    if a.algo != "ars":
        try: import stable_baselines3  # noqa
        except ImportError:
            print("stable-baselines3 is not installed: falling back to the NumPy ARS demo"); a.algo = "ars"
    (train_ars if a.algo == "ars" else train_sb3)(a, out)
