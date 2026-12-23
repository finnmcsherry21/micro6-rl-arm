"""Interference + motion sweep on the real CAD meshes (exact manifold booleans)."""
import json, os, itertools, sys
import numpy as np, trimesh, manifold3d as m3
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
B = os.path.join(ROOT, "build_cache"); man = json.load(open(B+"/manifest.json")); R = json.load(open(ROOT+"/config/robot.json"))

def mf(path):
    m = trimesh.load(path); m.merge_vertices()
    return m3.Manifold(m3.Mesh(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.uint32)))
S = [(v, mf(os.path.join(B, v["file"]))) for v in man["vis"]]
bad = 0
for (v, m) in S:
    if m.is_empty(): print("not manifold:", v["name"]); bad += 1
print("== static fit, zero pose (all part pairs except screws in their own threads)")
hits = []
for (a, A), (b, Bm) in itertools.combinations([s for s in S if s[0]["kind"] != "screw"], 2):
    vol = (A ^ Bm).volume()
    if vol > 0.05: hits.append((a["name"], b["name"], round(vol, 2)))
print("   overlaps > 0.05 mm3:", hits or "none")
print("== screw heads vs printed parts / servos")
sh = []
for (a, A) in [s for s in S if s[0]["kind"] == "screw"]:
    for (b, Bm) in [s for s in S if s[0]["kind"] != "screw"]:
        vol = (A ^ Bm).volume()
        if vol > 0.3: sh.append((a["name"], b["name"], round(vol, 1)))
print("   screw overlaps:", sh or "none")
print("== gripper jaw sweep (each finger against everything on links 5 and 6, and each other)")
G = man["grip"]; bodies = {v["name"]: m for v, m in S}; FD = {"gripper_finger_drive", "GRIP_MS18_horn"}; FI = {"gripper_finger_idler"}
SP = [v["name"] for v, _ in S if v["kind"] == "screw" and v["link"] == "link6" and v["name"].endswith("M2x4")]
def spin(m, x, a): return m.transform(trimesh.transformations.rotation_matrix(np.radians(a), (0, 1, 0), (x, 0, G["z"]))[:3, :4])
rest = [(v["name"], m) for v, m in S if v["link"] in ("link5", "link6") and v["name"] not in FD | FI | set(SP)]
def jaws(a): return {n: spin(bodies[n], -G["x"], -a) for n in FD | set(SP)}, {n: spin(bodies[n], G["x"], a) for n in FI}
jb = []; 
for a in np.linspace(G["closed"], G["open"], 75):
    d, i = jaws(a)
    for n, m in {**d, **i}.items():
        for rn, rm in rest:
            if "GRIP_MS18" == rn and n == "GRIP_MS18_horn": continue
            vol = (m ^ rm).volume()
            if vol > .05: jb.append((round(a, 1), n, rn, round(vol, 2)))
    vol = (d["gripper_finger_drive"] ^ i["gripper_finger_idler"]).volume()
    if vol > .05: jb.append((round(a, 1), "finger", "finger", round(vol, 2)))
    if a in (G["closed"], G["open"]):
        print(f"   jaw {a:+.1f} deg: finger gap {d['gripper_finger_drive'].min_gap(i['gripper_finger_idler'], 60):.2f} mm; pad tip gap",
              round(2*(G["x"]-(np.cos(np.radians(-a))*(G["x"]-6)+np.sin(np.radians(-a))*40.5)), 1), "mm")
print("   contacts:", jb or "none")
links = {}
JAW = float(sys.argv[1]) if len(sys.argv) > 1 else G["open"]     # sweeps run with the jaws open (widest)
_d, _i = jaws(JAW)
S = [(v, {**_d, **_i}.get(v["name"], m)) for v, m in S]
for v, m in S: links[v["link"]] = links[v["link"]] + m if v["link"] in links else m
order = list(R["links"])
z = dict(man["frames"])
def T(q):
    M = {"base_link": np.eye(4)}; cur = np.eye(4)
    for j, qi in zip(R["joints"], q):
        o = np.array([0, 0, z[j["child"]]])
        cur = cur @ trimesh.transformations.rotation_matrix(np.radians(qi), j["axis"], o); M[j["child"]] = cur
    return M
def coll(q, skip=()):
    M = T(q); pos = {k: links[k].transform(M[k][:3, :4]) for k in order}; out = []
    for a, b in itertools.combinations(order, 2):
        if (a, b) in skip: continue
        vol = (pos[a] ^ pos[b]).volume()
        if vol > 1.0 : out.append((a, b, round(vol, 1)))
    return out
base = dict(((a, b), v) for a, b, v in coll([0]*6)); print("== zero-pose link overlaps (horn screws in horns):", base)
print("== single-joint sweeps")
CAD = {"J1": 90, "J2": 75, "J3": 110, "J4": 90, "J5": 85, "J6": 90}
for i, j in enumerate(R["joints"]):
    lim = CAD[j["name"]]; worst = []
    for a in np.linspace(-lim, lim, 37):
        q = [0]*6; q[i] = a
        for h in coll(q):
            if h[2] > base.get(h[:2], 0)+3: worst.append((round(a), *h))
    print("  ", j["name"], f"+-{lim}:", worst or "clear")
rng = np.random.default_rng(0); n = c = 0; pairs = {}
lo = np.array([j["lower"] for j in R["joints"]]); hi = np.array([j["upper"] for j in R["joints"]])
for _ in range(400):
    q = rng.uniform(lo, hi); h = [x for x in coll(q) if x[2] > base.get(x[:2], 0)+3]; n += 1; c += bool(h)
    for x in h: pairs[x[:2]] = pairs.get(x[:2], 0)+1
print(f"== random in-limit poses: {c}/{n} self-collide; pairs {pairs}")
