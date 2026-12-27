"""Micro6ReachEnv: 6-DOF reaching / pose-tracking environment (Gymnasium API).

* Forward kinematics are the exact CAD kinematics (control/kinematics.py).
* Actions are 6 normalised joint-angle deltas in [-1, 1].
* Joints follow a hobby-servo model: command latency, the firmware's speed and acceleration ramp, slew limit,
  first-order lag, dead band, sag under gravity, gear play that hangs to the loaded side, horn calibration offset
  and position noise, all randomised per episode. Ranges and sources: docs/ENGINEERING_ANALYSIS.md.
* The model is kinematic (no contact forces). Use urdf/micro6_arm.urdf in MuJoCo/Isaac for dynamics.

Works without gymnasium installed; subclasses gymnasium.Env when it is.
"""
from __future__ import annotations
import os, sys
import numpy as np
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from control import kinematics as K
try:
    import gymnasium as gym
    from gymnasium import spaces
    _Base = gym.Env
except ImportError:                                  # tiny stand-in, same call signatures
    gym = None
    class _Base:
        metadata = {}
        def reset(self, *, seed=None, options=None):
            if seed is not None or getattr(self, "np_random", None) is None:
                self.np_random = np.random.default_rng(seed)
        def close(self): pass
    class spaces:
        class Box:
            def __init__(self, low, high, shape=None, dtype=np.float32):
                self.shape = shape or np.shape(low); self.dtype = dtype
                self.low = np.broadcast_to(np.asarray(low, dtype), self.shape); self.high = np.broadcast_to(np.asarray(high, dtype), self.shape)
                self._r = np.random.default_rng()
            def seed(self, s=None): self._r = np.random.default_rng(s)
            def sample(self): return self._r.uniform(np.maximum(self.low, -1), np.minimum(self.high, 1)).astype(self.dtype)
            def contains(self, x): return np.shape(x) == self.shape and bool(np.all(x >= self.low) and np.all(x <= self.high))

DR_DEFAULT = dict(                    # uniform ranges, drawn once per episode
    latency_steps=(0, 2),             # whole 50 ms control ticks
    tau_big=(0.04, 0.12), tau_small=(0.02, 0.07),        # first-order lag, s
    slew_big=(3.0, 5.5), slew_small=(5.0, 10.0),         # rad/s
    backlash_big=(0.004, 0.018), backlash_small=(0.009, 0.035),   # total play, rad (0.25-1 / 0.5-2 deg)
    stiff_big=(6.0, 25.0), stiff_small=(1.0, 4.0),       # N*m per rad the holding servo gives way (assumed)
    deadband_big=(0.0016, 0.008), deadband_small=(0.006, 0.014),   # rad: 1-5 us and about 4-9 us
    offset=(-0.035, 0.035),           # +-2 deg calibration error
    gain=(0.97, 1.03),                # us-per-degree error
    noise=(0.0, 0.003))               # joint position jitter, rad

FW_SPEED, FW_ACC = np.array([4.71]*3+[7.85]*3), np.array([30.]*3+[60.]*3)      # firmware ramp, rad/s and rad/s^2
PLAY_LOAD = np.array([.010]*3+[.003]*3)        # N*m that is enough to push the gears to one side of their play (assumed)


class Micro6ReachEnv(_Base):
    metadata = {"render_modes": ["ansi"], "render_fps": 20}

    def __init__(self, mode="reach", reward="dense", domain_randomization=True, dr=None, dt=0.05,
                 max_steps=100, max_delta_deg=(5, 5, 5, 8, 8, 8), success_pos=0.015, success_rot_deg=12.0,
                 joint_limits=None, terminate_on_success=False, render_mode=None, sag_compensation=False):
        assert mode in ("reach", "pose") and reward in ("dense", "sparse")
        self.mode, self.reward_type, self.dt, self.max_steps = mode, reward, dt, max_steps
        self.dr = {**DR_DEFAULT, **(dr or {})} if domain_randomization else None
        self.max_delta = np.radians(max_delta_deg); self.sag_compensation = sag_compensation     # same option as the bridge
        self.success_pos, self.success_rot = success_pos, np.radians(success_rot_deg)
        lim = np.array([K.LOWER, K.UPPER]) if joint_limits is None else np.asarray(joint_limits, float)
        self.lower, self.upper = np.maximum(lim[0], K.LOWER), np.minimum(lim[1], K.UPPER)
        self.terminate_on_success, self.render_mode = terminate_on_success, render_mode
        self.big = np.array([1, 1, 1, 0, 0, 0], bool)
        n = 6+6+3+3+6+(6 if mode == "pose" else 0)
        self.observation_space = spaces.Box(-np.inf, np.inf, (n,), np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, (6,), np.float32)
        self.np_random = None

    # -------------------------------------------------------------- episode
    def _u(self, key): return self.np_random.uniform(*self.dr[key])

    def _randomise(self):
        s = np.where
        if self.dr is None:
            self.latency = 0; self.tau = s(self.big, 0.08, 0.04); self.slew = s(self.big, 4.0, 8.0)
            self.backlash = np.zeros(6); self.offset = np.zeros(6); self.gain = np.ones(6); self.noise = 0.0
            self.stiff = np.full(6, np.inf); self.deadband = np.zeros(6); return
        self.latency = int(self.np_random.integers(self.dr["latency_steps"][0], self.dr["latency_steps"][1]+1))
        self.tau = s(self.big, self._u("tau_big"), self._u("tau_small"))
        self.slew = s(self.big, self._u("slew_big"), self._u("slew_small"))
        self.backlash = s(self.big, self._u("backlash_big"), self._u("backlash_small"))
        self.stiff = s(self.big, self._u("stiff_big"), self._u("stiff_small"))
        self.deadband = s(self.big, self._u("deadband_big"), self._u("deadband_small"))
        self.offset = self.np_random.uniform(*self.dr["offset"], 6)
        self.gain = self.np_random.uniform(*self.dr["gain"], 6); self.noise = self._u("noise")

    def _sample_q(self, spread=0.85):
        for _ in range(200):
            q = self.np_random.uniform(self.lower, self.upper)*spread
            if K.table_clearance(q) > 0.015:
                return q
        return np.zeros(6)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        o = options or {}
        self._randomise()
        self.cmd = np.array(o.get("q0", self._sample_q(0.5)), float)
        self.queue = [self.cmd.copy()]*(self.latency+1)
        self.fw = self._aim(self.cmd); self.fw_vel = np.zeros(6)      # pulse the firmware is sending, as an angle
        self.motor = self.gain*self.fw+self.offset       # gear side
        self.q = self.motor.copy(); self._settle(); self.q_prev = self.cmd.copy(); self.vel = np.zeros(6)
        if "goal" in o:
            g = np.asarray(o["goal"], float)
            self.goal = g if g.shape == (4, 4) else np.block([[np.eye(3), g[:3, None]], [np.zeros((1, 3)), np.ones((1, 1))]])
        else:
            self.goal = K.fk(self._sample_q())             # always reachable by construction
        self.t = 0; self.last_action = np.zeros(6); self.blocked = False
        return self._obs(), self._info()

    def _aim(self, q): return q+K.sag_compensation(q) if self.sag_compensation else q.copy()

    def _settle(self):
        """Output angle from motor angle: gravity sag, then gear play. A loaded joint rests on one side of its play."""
        half, tau = self.backlash/2, K.gravity_torque(self.q)
        mid = self.motor-tau/self.stiff
        self.q = np.where(np.abs(tau) > PLAY_LOAD, mid-half*np.sign(tau), np.clip(self.q, mid-half, mid+half))

    # ------------------------------------------------------------------ step
    def step(self, action):
        a = np.clip(np.asarray(action, float).reshape(6), -1, 1)
        want = np.clip(self.cmd+a*self.max_delta, self.lower, self.upper)
        self.blocked = bool(K.table_clearance(want) < 0.004 and K.table_clearance(want) < K.table_clearance(self.cmd))
        if not self.blocked:                               # same guard as control/serial_bridge.py
            self.cmd = want
        self.queue.append(self.cmd.copy()); target = self.queue.pop(0)
        target = self._aim(target); n = 5; h = self.dt/n
        for _ in range(n):
            e = target-self.fw                             # firmware: accelerate, cruise, slow down in time
            want_v = np.sign(e)*np.minimum(FW_SPEED, np.sqrt((FW_ACC*h/2)**2+2*FW_ACC*np.abs(e))-FW_ACC*h/2)
            self.fw_vel = self.fw_vel+np.clip(want_v-self.fw_vel, -FW_ACC*h, FW_ACC*h)
            done = (np.abs(e) <= FW_ACC*h*h) & (np.abs(self.fw_vel) <= FW_ACC*h)
            self.fw_vel = np.where(done, 0.0, self.fw_vel); self.fw = np.where(done, target, self.fw+self.fw_vel*h)
            e = self.gain*self.fw+self.offset-self.motor   # servo: ignores errors inside its dead band
            self.motor = self.motor+np.where(np.abs(e) > self.deadband, np.clip(e/self.tau, -self.slew, self.slew), 0.0)*h
        self._settle()
        if self.noise:
            self.q = self.q+self.np_random.normal(0, self.noise, 6)*0.5
        self.vel = (self.cmd-self.q_prev)/self.dt; self.q_prev = self.cmd.copy()
        self.t += 1
        info = self._info(); r = self._reward(info, a); self.last_action = a
        term = bool(self.terminate_on_success and info["is_success"])
        return self._obs(), float(r), term, self.t >= self.max_steps, info

    def _reward(self, info, a):
        d, th = info["pos_err"], info["rot_err"]
        if self.reward_type == "sparse":
            r = 0.0 if info["is_success"] else -1.0
        else:
            r = -4.0*d+0.6*np.exp(-(d/0.03)**2)+0.6*np.exp(-(d/0.01)**2)
            if self.mode == "pose":
                r += -0.15*th+0.4*np.exp(-(th/0.25)**2)*np.exp(-(d/0.05)**2)
            r -= 0.01*np.square(a).sum()+0.02*np.square(a-self.last_action).sum()
        return r-(0.2 if self.blocked else 0.0)

    # ----------------------------------------------------------- observation
    def _obs(self):
        """Only what the real arm can know: there are no joint encoders, so angles are the COMMANDED ones."""
        T = K.fk(self.cmd); e = self.goal[:3, 3]-T[:3, 3]
        o = [self.cmd/(np.pi/2), self.vel/4.0, T[:3, 3]*4, e*10, self.last_action]
        if self.mode == "pose":
            o += [K.rot_error(self.goal[:3, :3], T[:3, :3]), self.goal[:3, 2]]
        return np.concatenate(o).astype(np.float32)

    def _info(self):
        T = K.fk(self.q); d = float(np.linalg.norm(self.goal[:3, 3]-T[:3, 3]))
        th = float(np.linalg.norm(K.rot_error(self.goal[:3, :3], T[:3, :3])))
        ok = d < self.success_pos and (self.mode == "reach" or th < self.success_rot)
        return dict(pos_err=d, rot_err=th, is_success=bool(ok), q_true=self.q.copy(), q_cmd=self.cmd.copy(), tcp=T[:3, 3].copy(), blocked=self.blocked)

    def render(self):
        i = self._info(); return f"t={self.t:3d} err={i['pos_err']*1000:6.1f} mm tcp={np.round(i['tcp'], 3)} cmd_deg={np.round(np.degrees(self.cmd), 1)}"


if gym is not None:
    try: gym.register("Micro6Reach-v0", entry_point="rl.env:Micro6ReachEnv")
    except Exception: pass
