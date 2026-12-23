"""Build every STEP / STL file, the full STEP assembly and config/robot.json.

    python cad/generate_cad.py
"""
import json, os, sys
import numpy as np, trimesh, cadquery as cq
from scipy import ndimage
sys.path.insert(0, os.path.dirname(__file__))
import model as M

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
P = lambda *a: os.path.join(ROOT, *a)
for d in ("cad/parts", "print/stl", "config", "urdf/meshes", "build_cache"):
    os.makedirs(P(d), exist_ok=True)

RHO = 1.24e-6          # kg/mm3 PLA
WALL, INFILL = 1.7, 0.25   # 4 walls x ~0.42 mm, 25 % gyroid


def print_mass(mesh, h=0.5):
    """Mass, COM, inertia-about-COM of a printed part: solid shell + 25 % core."""
    v = mesh.voxelized(h).fill()
    m = np.pad(v.matrix, 1)
    dist = ndimage.distance_transform_edt(m) * h
    dens = np.where(dist <= WALL, 1.0, INFILL)[m]
    dens *= mesh.volume / (m.sum() * h**3)          # remove voxel volume bias
    idx = np.argwhere(m) - 1
    pts = trimesh.transform_points(idx, v.transform)
    w = dens * RHO * h**3
    return lump(w, pts)


def lump(w, pts):
    t = w.sum(); c = (w[:, None]*pts).sum(0)/t; r = pts-c
    I = np.array([[(w*(r[:, 1]**2+r[:, 2]**2)).sum(), -(w*r[:, 0]*r[:, 1]).sum(), -(w*r[:, 0]*r[:, 2]).sum()],
                  [0, (w*(r[:, 0]**2+r[:, 2]**2)).sum(), -(w*r[:, 1]*r[:, 2]).sum()],
                  [0, 0, (w*(r[:, 0]**2+r[:, 1]**2)).sum()]])
    I = I + np.triu(I, 1).T
    return t, c, I


def solid_mass(mesh, total):
    s = mesh.volume
    return total, mesh.center_mass, mesh.moment_inertia * (total/s)


def combine(items):
    t = sum(i[0] for i in items); c = sum(i[0]*i[1] for i in items)/t
    I = np.zeros((3, 3))
    for m, ci, Ii in items:
        d = ci-c
        I += Ii + m*(d@d*np.eye(3)-np.outer(d, d))
    return t, c, I


def tess(wp, path, tol=0.03, ang=0.12):
    cq.exporters.export(wp, path, tolerance=tol, angularTolerance=ang)
    m = trimesh.load(path); m.merge_vertices(); return m


def orient(wp, rots):
    for ax, deg in rots:
        wp = wp.rotate((0, 0, 0), ax, deg)
    b = wp.val().BoundingBox()
    return wp.translate((-b.xmin, -b.ymin, -b.zmin))


asm = cq.Assembly(name="micro6_rl_arm")
GRAY, AMBER = cq.Color(0.20, 0.21, 0.23), cq.Color(0.96, 0.58, 0.10)
SERVO, SERVO2 = cq.Color(0.07, 0.08, 0.10), cq.Color(0.12, 0.32, 0.72)
STEEL, WHITE = cq.Color(0.72, 0.74, 0.77), cq.Color(0.92, 0.92, 0.90)
links, parts, vis = {}, {}, []

for name, (fn, link, rots, accent) in M.PRINTED.items():
    wp = fn(); s = wp.val()
    n = len(wp.solids().vals()); assert s.isValid() and n == 1, (name, s.isValid(), n)
    pr = orient(wp, rots)
    cq.exporters.export(pr, P("cad/parts", name+".step"))
    pm = tess(pr, P("print/stl", name+".stl"))
    wm = tess(wp, P("build_cache", name+".stl"))
    assert pm.is_watertight, name
    m = print_mass(wm)
    links.setdefault(link, []).append(m)
    parts[name] = dict(link=link, grams=round(m[0]*1000, 1), bbox=[round(float(x), 1) for x in pm.extents],
                       volume_cm3=round(pm.volume/1000, 2), accent=accent)
    vis.append(dict(file=name+".stl", link=link, kind="accent" if accent else "print", name=name))
    asm.add(wp, name=name, color=AMBER if accent else GRAY)
    print(f"{name:20s} {m[0]*1000:6.1f} g  bbox {pm.extents.round(1)}")

for name, fn in M.COUPONS.items():
    wp = orient(fn(), []); assert wp.val().isValid(), name
    cq.exporters.export(wp, P("cad/parts", name+".step"))
    pm = tess(wp, P("print/stl", name+".stl")); assert pm.is_watertight, name
    parts[name] = dict(link=None, grams=round(print_mass(pm)[0]*1000, 1), bbox=[round(float(x), 1) for x in pm.extents],
                       volume_cm3=round(pm.volume/1000, 2), accent=False)

HARD = {"MG996R": (0.0530, 0.002), "MS18": (0.0085, 0.0005)}
for name, lk, body, mv, horn in M.servos():
    kind = name.split("_")[1]
    bm = tess(body, P("build_cache", name+".stl")); hm = tess(horn, P("build_cache", name+"_horn.stl"))
    links.setdefault(lk, []).append(solid_mass(bm, HARD[kind][0]))
    links.setdefault(mv, []).append(solid_mass(hm, HARD[kind][1]))
    vis += [dict(file=name+".stl", link=lk, kind="servo" if kind == "MG996R" else "micro", name=name),
            dict(file=name+"_horn.stl", link=mv, kind="horn", name=name+"_horn")]
    asm.add(body, name=name, color=SERVO if kind == "MG996R" else SERVO2)
    asm.add(horn, name=name+"_horn", color=WHITE)
brg = M.bearing6007(M.Z_BRG)
bm = tess(brg, P("build_cache", "bearing_6007.stl"))
links["base_link"].append(solid_mass(bm, 0.155))
vis.append(dict(file="bearing_6007.stl", link="base_link", kind="steel", name="bearing_6007"))
asm.add(brg, name="bearing_6007_35x62x14", color=STEEL)

SCREW_G = {"M2x4": .22, "M2x6": .27, "M2x8": .31, "M2x12": .4, "M3x8": .85, "M3x12": 1.03, "M4x14": 2.2}
screws = {}
for i, (lk, size, s) in enumerate(M.fasteners()):
    f = f"screw_{i:02d}_{size}.stl"
    sm = tess(s, P("build_cache", f), .05, .3)
    links[lk].append(solid_mass(sm, SCREW_G[size]/1000*1.35))   # +35 % for insert/nut/washer
    screws[size] = screws.get(size, 0)+1
    vis.append(dict(file=f, link=lk, kind="screw", name=f[:-4]))
    asm.add(s, name=f[:-4], color=STEEL)

asm.save(P("cad/micro6_arm_assembly.step"))

# ---- machine-readable robot description (single source for FK, URDF, env)
frames = {"base_link": 0.0}; js = []
for n, par, ch, ax, z, lo, hi in M.JOINTS:
    js.append(dict(name=n, parent=par, child=ch, axis=list(ax), xyz=[0, 0, round((z-frames[par])/1000, 6)],
                   lower=lo, upper=hi)); frames[ch] = z
order = ["base_link"]+[j[2] for j in M.JOINTS]
L = {}
for k in order:
    t, c, I = combine(links[k])
    L[k] = dict(mass=round(float(t), 5), com=[round(float(x), 6) for x in (c-np.array([0, 0, frames[k]]))/1000],
                inertia=[[float(f"{x:.4e}") for x in r] for r in I*1e-6])
    ms = [trimesh.load(P("build_cache", v["file"])) for v in vis if v["link"] == k]
    for grp, kinds in (("print", ("print",)), ("accent", ("accent",)), ("hardware", ("servo", "micro", "horn", "steel"))):
        sel = [m for m, v in zip(ms, [v for v in vis if v["link"] == k]) if v["kind"] in kinds]
        if sel:
            q = trimesh.util.concatenate(sel); q.apply_translation([0, 0, -frames[k]]); q.apply_scale(.001)
            q.export(P("urdf/meshes", f"{k}_{grp}.stl"))
json.dump(dict(name="micro6_rl_arm", units="m, kg, deg limits", joints=js, links=L,
               flange_xyz=[0, 0, M.T_FLANGE/1000], tcp_xyz=[0, 0, (M.T_FLANGE+M.GRASP)/1000]),
          open(P("config/robot.json"), "w"), indent=1)
json.dump(dict(parts=parts, screws=screws, vis=vis, frames=frames, grip=dict(x=M.G_X, z=M.G_ZC, closed=M.G_CLOSED, open=M.G_OPEN)), open(P("build_cache/manifest.json"), "w"), indent=1)
arm = sum(p["grams"] for n, p in parts.items() if p["link"]); cp = sum(p["grams"] for p in parts.values() if not p["link"])
print("screws", screws); print("PLA arm %.0f g, coupon %.0f g" % (arm, cp))
print({k: round(v["mass"]*1000, 1) for k, v in L.items()})
