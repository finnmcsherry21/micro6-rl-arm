"""Exact FK, damped-least-squares IK, gravity torque and workspace checks for Micro6-RL.

Everything is read from config/robot.json, which cad/generate_cad.py writes from the CAD,
so the kinematics, URDF and RL environment cannot drift from the printed parts.
Units: metres, radians, kg, N*m. Zero pose = arm straight up. TCP = grip point between the finger pads.
"""
from __future__ import annotations
import json, os
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
with open(os.path.join(ROOT, "config", "robot.json")) as _f:
    ROBOT = json.load(_f)
JOINT_NAMES = [j["name"] for j in ROBOT["joints"]]
AXES = np.array([j["axis"] for j in ROBOT["joints"]], float)
ORIGINS = np.array([j["xyz"] for j in ROBOT["joints"]], float)
LOWER = np.radians([j["lower"] for j in ROBOT["joints"]])
UPPER = np.radians([j["upper"] for j in ROBOT["joints"]])
TCP = np.array(ROBOT["tcp_xyz"], float)
FLANGE = np.array(ROBOT["flange_xyz"], float)
LINKS = [j["child"] for j in ROBOT["joints"]]
MASS = np.array([ROBOT["links"][k]["mass"] for k in LINKS])
COM = np.array([ROBOT["links"][k]["com"] for k in LINKS])
# Servo torque in N*m. Stall is the sellers' figure at our supply voltage: MG996R 11 kgf*cm at 6.0 V, MS18 about 1.57 kgf*cm at 5.2 V.
STALL = np.array([1.08, 1.08, 1.08, 0.154, 0.154, 0.154])
USABLE = np.array([0.65, 0.65, 0.65, 0.10, 0.10, 0.10])      # short moves only, about 60 % of stall
CONTINUOUS = 0.4*STALL                                      # holding still for minutes. 40 % is an assumption, not a data-sheet value
STIFFNESS = np.array([12., 12., 12., 1.8, 1.8, 1.8])        # N*m per rad a holding servo gives way. ASSUMED, measure it: docs/ENGINEERING_ANALYSIS.md
G = np.array([0.0, 0.0, -9.81])


def _rot(axis, q):
    """Batched rotation about a unit axis. q: (...,) -> (..., 3, 3)."""
    q = np.asarray(q, float); x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], float)
    s, c = np.sin(q)[..., None, None], np.cos(q)[..., None, None]
    return np.eye(3) + s*K + (1-c)*(K@K)


def joint_frames(q):
    """World rotation and origin of the six moving frames: (..., 6, 3, 3), (..., 6, 3)."""
    q = np.asarray(q, float)
    R = np.broadcast_to(np.eye(3), q.shape[:-1]+(3, 3)); p = np.zeros(q.shape[:-1]+(3,))
    Rs, ps = [], []
    for i in range(6):
        p = p + (R @ ORIGINS[i])
        R = R @ _rot(AXES[i], q[..., i])
        Rs.append(R); ps.append(p)
    return np.stack(Rs, -3), np.stack(ps, -2)


def fk(q, tool=TCP):
    """4x4 homogeneous transform base -> tool (batched over leading axes)."""
    R, p = joint_frames(q)
    T = np.zeros(R.shape[:-3]+(4, 4)); T[..., 3, 3] = 1
    T[..., :3, :3] = R[..., 5, :, :]
    T[..., :3, 3] = p[..., 5, :] + R[..., 5, :, :] @ np.asarray(tool, float)
    return T


def jacobian(q, tool=TCP):
    """6x6 geometric Jacobian [linear; angular] in the base frame."""
    R, p = joint_frames(q)
    e = p[5] + R[5] @ np.asarray(tool, float)
    a = np.einsum("nij,nj->ni", R, AXES)          # a joint's own rotation leaves its axis fixed
    return np.vstack([np.cross(a, e-p).T, a.T])


def rot_error(R_target, R):
    """Rotation vector (base frame) that takes R to R_target."""
    E = R_target @ R.T
    c = np.clip((np.trace(E)-1)/2, -1, 1); th = np.arccos(c)
    v = np.array([E[2, 1]-E[1, 2], E[0, 2]-E[2, 0], E[1, 0]-E[0, 1]])
    if th < 1e-6:
        return v/2
    if np.pi-th < 1e-4:                             # 180 deg: axis from the symmetric part
        A = (E+np.eye(3))/2; k = int(np.argmax(np.diag(A)))
        return th*A[:, k]/np.linalg.norm(A[:, k])
    return th*v/(2*np.sin(th))


def ik(target, q0=None, orientation=False, tol_pos=5e-4, tol_rot=np.radians(0.5), iters=80,
       restarts=40, damping=0.02, seed=0):
    """Damped-least-squares IK with joint limits.

    target: 3-vector (position only) or 4x4 pose. Returns (q, ok, info).
    """
    target = np.asarray(target, float)
    pt = target[:3, 3] if target.shape == (4, 4) else target
    Rt = target[:3, :3] if target.shape == (4, 4) else None
    use_rot = orientation and Rt is not None
    rng = np.random.default_rng(seed); best = (np.inf, None, None)
    for k in range(restarts):
        if k == 0:
            q = np.clip(np.zeros(6)+[0, .3, .6, 0, .4, 0] if q0 is None else np.array(q0, float), LOWER, UPPER)
        else:
            q = rng.uniform(LOWER*0.9, UPPER*0.9)
            if np.hypot(pt[0], pt[1]) > 1e-3:
                q[0] = np.clip(np.arctan2(pt[1], pt[0]), LOWER[0], UPPER[0])
        for _ in range(iters):
            T = fk(q); ep = pt-T[:3, 3]; J = jacobian(q)
            if use_rot:
                er = rot_error(Rt, T[:3, :3]); w = 0.10          # metres per radian weighting
                e = np.r_[ep, w*er]; J = np.vstack([J[:3], w*J[3:]])
            else:
                er = np.zeros(3); e = ep; J = J[:3]
            pe, re = np.linalg.norm(ep), np.linalg.norm(er)
            if pe+0.1*re < best[0]:
                best = (pe+0.1*re, q.copy(), (pe, re))
            if pe < tol_pos and re < tol_rot:
                return q, True, {"pos_err": pe, "rot_err": re, "restart": k}
            lam = damping*min(1.0, np.linalg.norm(e)/0.05)+1e-4
            free = np.ones(6, bool)
            for _ in range(3):                                   # active-set limit handling
                Jf = J*free
                dq = Jf.T @ np.linalg.solve(Jf@Jf.T+lam**2*np.eye(len(e)), e)
                hit = free & (((q >= UPPER-1e-9) & (dq > 0)) | ((q <= LOWER+1e-9) & (dq < 0)))
                if not hit.any():
                    break
                free &= ~hit
            dq *= min(1.0, 0.35/(np.abs(dq).max()+1e-12))
            q = np.clip(q+dq*free, LOWER, UPPER)
    return best[1], False, {"pos_err": best[2][0], "rot_err": best[2][1], "restart": restarts}


def gravity_torque(q, payload=0.0):
    """Holding torque each joint must supply against gravity. payload (kg) sits at the grip point."""
    q = np.asarray(q, float); R, p = joint_frames(q)
    a = np.einsum("...nij,nj->...ni", R, AXES)
    c = p + np.einsum("...nij,nj->...ni", R, COM)
    pay = p[..., 5, :] + R[..., 5, :, :] @ TCP
    # each joint carries every link further out, plus the payload; gravity acts along -Z only
    m = np.append(MASS, payload); c = np.concatenate([c, pay[..., None, :]], -2)*m[:, None]
    mass = np.cumsum(m[::-1])[::-1][:6, None]; mc = np.cumsum(c[..., ::-1, :], -2)[..., ::-1, :][..., :6, :]
    r = mc-mass*p                                                      # sum of m (c - p)
    return -(a[..., 0]*r[..., 1]-a[..., 1]*r[..., 0])*G[2]


def sag_compensation(q, stiffness=STIFFNESS, payload=0.0):
    """Extra angle to command so that a servo which gives way under gravity ends up at q."""
    return gravity_torque(q, payload)/np.asarray(stiffness, float)


# points that must stay above the table: elbow, J4, J5, J6 origins and TCP; radius of each body (m)
_CLEAR = np.array([0.034, 0.030, 0.026, 0.024, 0.010])   # last: fingertips reach 8 mm past the TCP


def table_clearance(q):
    """Smallest gap (m) between the arm's bounding spheres and the obstacle below it (table or base)."""
    _, p = joint_frames(q)
    tip = fk(q)[..., :3, 3]
    pts = np.concatenate([p[..., 2:, :], tip[..., None, :]], -2)
    r = np.linalg.norm(pts[..., :2], axis=-1)
    # base plate 6 mm thick inside r < 97 mm, turret/base 76 mm tall inside r < 52 mm
    floor = np.where(r < 0.052+_CLEAR, 0.076, np.where(r < 0.097, 0.006, 0.0))
    return (pts[..., 2]-floor-_CLEAR).min(-1)


def within_limits(q, eps=1e-9):
    q = np.asarray(q); return np.all((q >= LOWER-eps) & (q <= UPPER+eps), axis=-1)


def is_valid(q):
    return within_limits(q) & (table_clearance(q) > 0)


def reachable(point, **kw):
    """Workspace check: can the grip point reach this point in a table-safe pose?"""
    q, ok, info = ik(point, **kw)
    return bool(ok and is_valid(q)), q, info


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    print("zero-pose TCP (m):", fk(np.zeros(6))[:3, 3])
    print("IK to (0.18, 0.05, 0.12):", reachable([0.18, 0.05, 0.12]))
