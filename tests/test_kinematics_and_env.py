"""python -m pytest -q"""
import json, os, subprocess, sys
import xml.etree.ElementTree as ET
import numpy as np, pytest
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..")); sys.path.insert(0, ROOT)
from control import kinematics as K
from control.serial_bridge import Micro6Bridge, frame
from rl.env import Micro6ReachEnv
RNG = np.random.default_rng(0)
Q = RNG.uniform(K.LOWER, K.UPPER, (200, 6))


def test_fk_known_poses():
    assert np.allclose(K.fk(np.zeros(6))[:3, 3], [0, 0, 0.422], atol=1e-9)
    # J2 +90 deg (kinematic only) lays the arm along +X at shoulder height
    assert np.allclose(K.fk([0, np.pi/2, 0, 0, 0, 0])[:3, 3], [0.307, 0, 0.115], atol=1e-9)
    assert np.allclose(K.fk([np.pi/2, np.pi/2, 0, 0, 0, 0])[:3, 3], [0, 0.307, 0.115], atol=1e-9)
    # elbow +90 deg: 110 up, 197 out
    assert np.allclose(K.fk([0, 0, np.pi/2, 0, 0, 0])[:3, 3], [0.197, 0, 0.225], atol=1e-9)


def test_fk_batch_and_rigid():
    T = K.fk(Q); assert np.allclose(T, np.stack([K.fk(q) for q in Q]))
    R = T[:, :3, :3]; assert np.allclose(R@R.transpose(0, 2, 1), np.eye(3), atol=1e-12) and np.allclose(np.linalg.det(R), 1)


def test_jacobian_matches_finite_difference():
    for q in Q[:20]:
        J = K.jacobian(q); h = 1e-6
        for i in range(6):
            d = np.zeros(6); d[i] = h; A, B = K.fk(q+d), K.fk(q-d)
            assert np.allclose((A[:3, 3]-B[:3, 3])/(2*h), J[:3, i], atol=1e-7)
            assert np.allclose(K.rot_error(A[:3, :3], B[:3, :3])/(2*h), J[3:, i], atol=1e-5)


def test_ik_position():
    n = 0
    for q in Q[:60]:
        p = K.fk(q)[:3, 3]; s, ok, info = K.ik(p); n += ok
        if ok: assert np.linalg.norm(K.fk(s)[:3, 3]-p) < 6e-4 and K.within_limits(s)
    assert n == 60


def test_ik_full_pose():
    n = 0
    for q in Q[:40]:
        T = K.fk(q); s, ok, info = K.ik(T, orientation=True, restarts=100); n += ok
        if ok: assert np.linalg.norm(K.fk(s)[:3, 3]-T[:3, 3]) < 6e-4
    assert n >= 38       # 95 %: a few poses sit on joint limits and need more restarts


def test_unreachable_is_reported(): assert not K.reachable([0.6, 0, 0.2], restarts=3)[0]


def _urdf_fk(q):
    r = ET.parse(ROOT+"/urdf/micro6_arm.urdf").getroot(); kids = {j.find("parent").get("link"): j for j in r.findall("joint") if j.get("name") != "tool0_fixed"}
    T = np.eye(4); link = "base_link"; k = 0
    while link in kids:
        j = kids[link]; O = np.eye(4); O[:3, 3] = [float(x) for x in j.find("origin").get("xyz").split()]; T = T@O
        if j.get("type") == "revolute":
            M = np.eye(4); M[:3, :3] = K._rot([float(x) for x in j.find("axis").get("xyz").split()], q[k]); T = T@M; k += 1
        link = j.find("child").get("link")
    assert k == 6 and link == "tcp"; return T


def test_urdf_matches_fk():
    for q in Q[:50]: assert np.allclose(_urdf_fk(q), K.fk(q), atol=1e-6)


def test_urdf_limits_mass_and_meshes():
    r = ET.parse(ROOT+"/urdf/micro6_arm.urdf").getroot()
    L = [j.find("limit") for j in r.findall("joint") if j.get("type") == "revolute"]
    assert np.allclose([float(x.get("lower")) for x in L], K.LOWER, atol=1e-5) and np.allclose([float(x.get("upper")) for x in L], K.UPPER, atol=1e-5)
    for l in r.findall("link"):
        i = l.find("inertial")
        if i is None: continue
        assert abs(float(i.find("mass").get("value"))-K.ROBOT["links"][l.get("name")]["mass"]) < 1e-5
        a = i.find("inertia"); g = lambda k: float(a.get(k)); I = np.array([[g("ixx"), g("ixy"), g("ixz")], [g("ixy"), g("iyy"), g("iyz")], [g("ixz"), g("iyz"), g("izz")]])
        e = np.linalg.eigvalsh(I); assert e[0] > 0 and e[0]+e[1] > e[2]*0.999
    for m in r.iter("mesh"): assert os.path.exists(os.path.join(ROOT, "urdf", m.get("filename")))


def test_mujoco_agrees():
    mj = pytest.importorskip("mujoco"); m = mj.MjModel.from_xml_path(ROOT+"/urdf/micro6_arm.urdf"); d = mj.MjData(m)
    b = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "tcp"); m.dof_damping[:] = 0
    for q in Q[:30]:
        d.qpos[:] = q; d.qvel[:] = 0; mj.mj_forward(m, d)
        assert np.allclose(d.xpos[b], K.fk(q)[:3, 3], atol=1e-6)
        assert np.allclose(d.qfrc_bias, K.gravity_torque(q), atol=2e-5)      # independent gravity-torque check


def test_torque_margin():
    t = np.abs(K.gravity_torque(np.vstack([RNG.uniform(K.LOWER, K.UPPER, (50_000, 6)), [[0, np.pi/2, 0, 0, 0, 0]]]))).max(0)
    assert np.all(K.USABLE >= 2.2*t)


@pytest.mark.parametrize("mode", ["reach", "pose"])
@pytest.mark.parametrize("reward", ["dense", "sparse"])
def test_env_loop(mode, reward):
    e = Micro6ReachEnv(mode=mode, reward=reward); o, i = e.reset(seed=3); assert o.shape == e.observation_space.shape and o.dtype == np.float32
    n = 0
    while True:
        o, r, te, tr, i = e.step(e.action_space.sample()); n += 1
        assert np.isfinite(o).all() and np.isfinite(r) and K.within_limits(e.cmd)
        if te or tr: break
    assert n == e.max_steps


def test_env_seed_is_reproducible():
    def roll():
        e = Micro6ReachEnv(); o, _ = e.reset(seed=11); return np.array([e.step(np.sin(np.arange(6)+k))[0] for k in range(30)])
    assert np.array_equal(roll(), roll())


def test_env_goal_is_solvable_and_reward_ordered():
    e = Micro6ReachEnv(domain_randomization=False); ok = 0; rs = []
    for s in range(20):
        e.reset(seed=s)
        for _ in range(100):
            J = K.jacobian(e.cmd)[:3]; err = e.goal[:3, 3]-K.fk(e.cmd)[:3, 3]
            _, r, _, _, i = e.step(np.clip(J.T@np.linalg.solve(J@J.T+1e-4*np.eye(3), err)/e.max_delta, -1, 1))
        ok += i["is_success"]; rs.append(r)
    assert ok >= 18 and np.median(rs) > 1.0


def test_gymnasium_checker():
    pytest.importorskip("gymnasium"); from gymnasium.utils.env_checker import check_env; check_env(Micro6ReachEnv(), skip_render_check=True)


def test_env_without_gymnasium():
    code = "import sys; sys.modules['gymnasium']=None\nfrom rl.env import *\nassert gym is None\ne=Micro6ReachEnv(); e.reset(seed=1)\nfor _ in range(5): e.step(e.action_space.sample())"
    subprocess.run([sys.executable, "-c", code], cwd=ROOT, check=True)


def test_bridge_limits_rate_and_estop():
    b = Micro6Bridge("sim", keepalive=False)
    assert np.allclose(b.from_us(b.to_us(np.full(6, .3))), .3)
    with pytest.raises(RuntimeError): b.stream(np.zeros(6))
    b.home(); s = b.ser.sent[-1]; assert s == frame([1500]*6)
    q = b.stream(np.full(6, 9.0)); assert np.all(np.abs(q) <= b.max_speed*0.1+1e-9)
    with pytest.raises(ValueError): b.stream([np.nan]*6)
    b.q = b.q_max.copy(); assert np.all(b.to_us(b.q_max+1) <= b.max_us)
    b.estop(); assert b.ser.sent[-1] == "E\n"
    with pytest.raises(RuntimeError): b.stream(np.zeros(6))
    b.clear_estop(); b.close(); assert b.ser.sent[-1] == "R\n"


def test_sag_and_compensation():
    dr = dict(latency_steps=(0, 0), offset=(0, 0), gain=(1, 1), noise=(0, 0), backlash_big=(0, 0), backlash_small=(0, 0), deadband_big=(0, 0), deadband_small=(0, 0), stiff_big=(12, 12), stiff_small=(1.8, 1.8))
    q0 = np.array([0, 1.2, .2, 0, .2, 0]); z = []
    for comp in (False, True):
        e = Micro6ReachEnv(dr=dr, sag_compensation=comp); e.reset(seed=0, options={"q0": q0})
        for _ in range(20): *_, i = e.step(np.zeros(6))
        z.append(K.fk(q0)[2, 3]-i["tcp"][2])
    assert 0.004 < z[0] < 0.015 and abs(z[1]) < 0.001       # sags by millimetres, and the compensation takes it out


def test_bridge_torque_guard_and_sag_compensation():
    b = Micro6Bridge("sim", keepalive=False, payload=0.10); b.home(); out = np.array([0, 1.2, 0, 0, 0, 0])
    for _ in range(400): b._t -= .02; b.stream(out)
    assert np.all(np.abs(K.gravity_torque(b.q, .10)) <= K.CONTINUOUS+1e-9) and b.q[1] > .3      # stops where the load gets too heavy
    q = b.q.copy(); b._t -= .02; assert b.stream(np.zeros(6))[1] < q[1]                             # and can still come back
    assert np.array_equal(b._us(q), b.to_us(q)); b.stiffness = K.STIFFNESS; assert b._us(q)[1] < b.to_us(q)[1]


@pytest.mark.parametrize("board", ["esp32_micro6", "mega2560_micro6"])
def test_firmware_ramp(board, tmp_path):
    """Builds the real ramp() from the sketch on the PC: no overshoot, limits kept, stops on target."""
    import re, shutil
    if not shutil.which("g++"): pytest.skip("no g++")
    s = open(f"{ROOT}/firmware/{board}/{board}.ino").read(); pick = lambda r: re.search(r, s, re.S|re.M).group(0)
    c = ["#include <cmath>", "#include <cstdio>", "#include <cstdint>", "#include <algorithm>", "using std::min;", "const uint8_t N = 6; const int US_MIN = 500, US_MAX = 2500;", "template<class T> T constrain(T v, T l, T h) { return v < l ? l : v > h ? h : v; }",
         pick(r"^const float SLEW_US.*?;"), pick(r"^const float ACC_US.*?;"), pick(r"^float cur\[N\], vel\[N\];"), pick(r"^void ramp.*?^}"),
         "int main() { float goals[] = {2300, 700, 1500, 1503, 900}; for (int i = 0; i < 6; i++) { cur[i] = 1500; for (float g : goals) for (int k = 0; k < 150; k++) { if (g == 900 && k > 12) g = 2000; ramp(i, g); printf(\"%d %g %g %g\\n\", i, g, cur[i], vel[i]); } } }"]
    (tmp_path/"r.cpp").write_text("\n".join(c)); subprocess.run(["g++", "-o", str(tmp_path/"r"), str(tmp_path/"r.cpp")], check=True)
    d = np.array([[float(x) for x in l.split()] for l in subprocess.run([str(tmp_path/"r")], capture_output=True, text=True, check=True).stdout.splitlines()])
    for i in range(6):
        r = d[d[:, 0] == i]; vmax, acc = (60, 7.6) if i < 3 else (100, 15.3); v = np.diff(np.r_[1500, r[:, 2]])
        assert np.abs(v).max() <= vmax+.01 and np.abs(np.diff(v)).max() <= acc*2+.01 and r[:, 2].max() <= 2300.01 and r[:, 2].min() >= 699.99
        for k in (150, 300, 450, 600, 750): assert r[k-1, 2] == r[k-1, 1] and r[k-1, 3] == 0
