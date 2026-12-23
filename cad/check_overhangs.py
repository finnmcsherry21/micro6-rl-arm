"""List every flat/shallow downward face above the bed, in print orientation (>45 deg overhang)."""
import glob, os, numpy as np, trimesh
from shapely.ops import unary_union
from shapely import polygons
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
for f in sorted(glob.glob(ROOT+"/print/stl/*.stl")):
    m = trimesh.load(f); m.merge_vertices()
    sel = (m.face_normals[:, 2] < -0.72) & (m.triangles_center[:, 2] > 0.6)
    idx = np.flatnonzero(sel); out = []
    if len(idx):
        sub = m.submesh([idx], append=True)
        for c in sub.split(only_watertight=False):
            t = c.triangles[:, :, :2]; a = c.area
            if a < 3: continue
            try: r = unary_union(polygons(t)).minimum_rotated_rectangle.exterior.coords; e = sorted([np.hypot(r[i+1][0]-r[i][0], r[i+1][1]-r[i][1]) for i in (0, 1)])
            except Exception: e = [0, 0]
            out.append(f"z={c.bounds[0][2]:.1f} {e[0]:.1f}x{e[1]:.1f}")
    print(f"{os.path.basename(f)[:-4]:26s}", "; ".join(out) or "none")
