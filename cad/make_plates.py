"""Pack all printed parts on P2S plates (256 x 256) and write + verify the 3MF files."""
import json, os, zipfile, itertools
import numpy as np, trimesh
from xml.etree import ElementTree as ET
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
S = os.path.join(ROOT, "print/stl"); BED, EDGE, GAP, H = 256, 6, 5, 1.0
PLATES = {
 "plate1_base_and_upper_arm": ["base_plate", "base_housing", "upper_arm"],
 "plate2_coupon_turret_and_wrist": ["coupon_bearing_ring", "coupon_hub_plug", "coupon_insert_and_servo", "turntable", "shoulder_bracket", "forearm",
   "wrist_bracket", "tool_bracket", "bearing_retainer", "hub_keeper", "tool_flange", "gripper_palm", "gripper_finger_drive", "gripper_finger_idler", "gripper_bush",
   "idler_bush_m4_J2", "idler_bush_m4_J3", "idler_bush_m3_J5"]}

def mask(m, pad):
    """Plan-view occupancy grid, dilated by pad mm."""
    from shapely.geometry import MultiPoint
    from shapely.ops import unary_union
    from shapely import contains_xy, polygons
    t = m.triangles[:, :, :2]
    ar = np.abs(np.cross(np.c_[t[:, 1]-t[:, 0], np.zeros(len(t))], np.c_[t[:, 2]-t[:, 0], np.zeros(len(t))])[:, 2])
    poly = unary_union(polygons(t[ar > 1e-6])).buffer(pad)
    x0, y0, x1, y1 = poly.bounds
    gx, gy = np.arange(np.floor(x0), np.ceil(x1)+1), np.arange(np.floor(y0), np.ceil(y1)+1)
    X, Y = np.meshgrid(gx, gy, indexing="ij")
    return contains_xy(poly.buffer(.7), X, Y), np.array([gx[0], gy[0]]), poly.buffer(-pad)

def pack(names):
    from scipy.signal import fftconvolve
    occ = np.zeros((BED+1, BED+1)); out = []
    lim = int(EDGE)
    border = np.ones_like(occ); border[lim:BED+1-lim, lim:BED+1-lim] = 0
    items = [(n, trimesh.load(f"{S}/{n}.stl")) for n in names]
    for _, m in items: m.merge_vertices()
    items.sort(key=lambda i: -np.prod(i[1].extents[:2]))
    for n, m in items:
        best = None
        for rot in (0, 90):
            q = m.copy(); q.apply_transform(trimesh.transformations.rotation_matrix(np.radians(rot), (0, 0, 1)))
            q.apply_translation([-q.bounds[0][0], -q.bounds[0][1], -q.bounds[0][2]])
            big, o, _ = mask(q, GAP); small, o2, _ = mask(q, 0)
            c1 = fftconvolve(occ, big[::-1, ::-1].astype(float), "full"); c2 = fftconvolve(border, small[::-1, ::-1].astype(float), "full")
            for tx in range(lim, BED-lim-int(q.extents[0])):
                for ty in range(lim, BED-lim-int(q.extents[1])):
                    if best and tx+ty*1.001+0.2*max(tx, ty) >= best[0]: continue
                    i1 = (int(o[0])+tx+big.shape[0]-1, int(o[1])+ty+big.shape[1]-1)
                    i2 = (int(o2[0])+tx+small.shape[0]-1, int(o2[1])+ty+small.shape[1]-1)
                    if i2[0] >= c2.shape[0] or i2[1] >= c2.shape[1] or c2[i2] > .5: continue
                    if i1[0] < c1.shape[0] and i1[1] < c1.shape[1] and i1[0] >= 0 and i1[1] >= 0 and c1[i1] > .5: continue
                    best = (tx+ty*1.001+0.2*max(tx, ty), q, tx, ty, small, o2)
        assert best, f"{n} does not fit"
        _, q, tx, ty, small, o2 = best; q.apply_translation([tx, ty, 0])
        ii = np.argwhere(small)+o2.astype(int)+[tx, ty]; ii = ii[(ii >= 0).all(1) & (ii <= BED).all(1)]; occ[ii[:, 0], ii[:, 1]] = 1
        out.append((n, q))
    return out

def write_3mf(path, items):
    ns = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"
    o, b = [], []
    for i, (n, m) in enumerate(items, 1):
        c = m.bounds[0]; v = m.vertices-c
        vs = "".join(f'<vertex x="{x:.4f}" y="{y:.4f}" z="{z:.4f}"/>' for x, y, z in v)
        ts = "".join(f'<triangle v1="{a}" v2="{b_}" v3="{c_}"/>' for a, b_, c_ in m.faces)
        o.append(f'<object id="{i}" name="{n}" type="model"><mesh><vertices>{vs}</vertices><triangles>{ts}</triangles></mesh></object>')
        b.append(f'<item objectid="{i}" transform="1 0 0 0 1 0 0 0 1 {c[0]:.4f} {c[1]:.4f} {c[2]:.4f}"/>')
    xml = (f'<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" xmlns="{ns}">'
           f'<metadata name="Title">{os.path.basename(path)[:-4]}</metadata><resources>{"".join(o)}</resources><build>{"".join(b)}</build></model>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", '<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr("_rels/.rels", '<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr("3D/3dmodel.model", xml)

def verify(path):
    N = "{http://schemas.microsoft.com/3dmanufacturing/core/2015/02}"
    z = zipfile.ZipFile(path); assert z.testzip() is None
    assert {"[Content_Types].xml", "_rels/.rels", "3D/3dmodel.model"} <= set(z.namelist())
    r = ET.fromstring(z.read("3D/3dmodel.model")); assert r.get("unit") == "millimeter"
    ob = {o.get("id"): o for o in r.iter(N+"object")}; P = []
    for it in r.iter(N+"item"):
        o = ob[it.get("objectid")]; t = np.array([float(x) for x in it.get("transform").split()]).reshape(4, 3)
        v = np.array([[float(a.get(k)) for k in "xyz"] for a in o.iter(N+"vertex")])@t[:3]+t[3]
        f = np.array([[int(a.get(k)) for k in ("v1", "v2", "v3")] for a in o.iter(N+"triangle")])
        m = trimesh.Trimesh(v, f, process=False); assert m.is_watertight, o.get("name")
        assert v[:, :2].min() >= 5 and v[:, :2].max() <= BED-5 and abs(v[:, 2].min()) < 1e-3 and v[:, 2].max() < 256
        P.append((o.get("name"), mask(m, 0)[2]))
    gap = min(a[1].distance(b[1]) for a, b in itertools.combinations(P, 2))
    assert gap >= 4, gap
    print(f"OK {os.path.basename(path)}: {len(P)} parts, min part gap {gap:.1f} mm, all on Z=0, edge margin >= 5 mm")

lay = {}
for k, names in PLATES.items():
    it = pack(names); f = f"{ROOT}/print/{k}.3mf"; write_3mf(f, it); verify(f)
    lay[k] = {n: m.bounds.tolist() for n, m in it}
    trimesh.util.concatenate([m for _, m in it]).export(f"{ROOT}/build_cache/{k}.stl")
    for n, m in it: m.export(f"{ROOT}/build_cache/placed_{n}.stl")
json.dump(lay, open(f"{ROOT}/build_cache/plates.json", "w"), indent=1)
