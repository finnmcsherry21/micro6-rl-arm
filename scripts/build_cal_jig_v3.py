"""Build V3 Calibration Jig parts for Micro6-RL arm using build123d.
Outputs:
  CAD/Parts/P_cal_zero_jig_V3.step
  CAD/Parts/P_cal_angle_gauge_V3.step
  CAD/Micro6_Arm_Plate03_CalJig_P2S_PLA_0.4_V3.3mf
  CAD/CalJig_V3.png
Units: mm. Nominal dimensions (Bambu P2S, 0.4 mm nozzle, PLA, zero supports).
"""
import math, os, json
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from build123d import (
    BuildPart, BuildSketch, BuildLine, Polyline, Circle, Rectangle,
    SlotOverall, Plane, Align, Mode, extrude, chamfer, Locations,
    export_step, export_stl, make_face
)

ROOT = "/workspace/micro6-rl-arm"
PARTS = os.path.join(ROOT, "CAD", "Parts")
os.makedirs(PARTS, exist_ok=True)


def make_zero_jig():
    """Upright Zero-Pose Alignment Frame (P_cal_zero_jig_V3).
    Registers on the flat base_housing top (OD 104 mm -> 104.4 mm slip pocket)
    and holds the 24.0 mm wide shoulder bracket + upper arm dead-vertical (0.0 deg)
    in a 24.6 mm reference slot spanning 150 mm of vertical height (<= +-0.23 deg accuracy).
    Printed flat on XY (thickness 12 mm in Z), zero overhangs, zero supports.
    """
    slot_w = 24.6        # 24.0 mm link width + 0.3 mm slip clearance per side
    arm_h = 155.0        # vertical span above base housing top
    outer_w = 124.0      # outer cradle width spanning 104.4 mm base housing + 9.8 mm walls
    collar_h = 22.0      # base housing registration collar height
    t = 12.0             # extrusion thickness (print Z)
    leg_w = 14.0         # upright frame column width

    with BuildPart() as p:
        with BuildSketch(Plane.XY):
            # Collar spanning base housing (y = 0 .. collar_h)
            with Locations((0, collar_h / 2.0)):
                Rectangle(outer_w, collar_h)
            # Cut 104.4 mm wide x 10 mm deep registration pocket at bottom (y = 0 .. 10)
            with Locations((0, 5.0)):
                Rectangle(104.4, 10.0, mode=Mode.SUBTRACT)
            # Two upright legs rising from collar_h to collar_h + arm_h
            for sx in (-1, 1):
                with Locations((sx * (slot_w / 2.0 + leg_w / 2.0), collar_h + arm_h / 2.0)):
                    Rectangle(leg_w, arm_h)
            # Gusset bridge between collar and upright legs
            with Locations((0, collar_h + 6.0)):
                Rectangle(slot_w + 2 * leg_w + 24.0, 12.0)
            # Cut clear central 24.6 mm reference slot from y = 10 up to top
            with Locations((0, 10.0 + (collar_h + arm_h - 10.0) / 2.0)):
                Rectangle(slot_w, collar_h + arm_h - 10.0, mode=Mode.SUBTRACT)
            # Lightening slots in both vertical legs
            for sx in (-1, 1):
                for sy in (collar_h + 45.0, collar_h + 105.0):
                    with Locations((sx * (slot_w / 2.0 + leg_w / 2.0), sy)):
                        SlotOverall(36.0, 5.0, rotation=90, mode=Mode.SUBTRACT)
        extrude(amount=t)
        # Back 4 mm tie-bar at top connecting both legs so the slot width cannot flex
        with BuildSketch(Plane.XY):
            with Locations((0, collar_h + arm_h - 7.0)):
                Rectangle(slot_w + 2 * leg_w, 14.0)
        extrude(amount=4.0, mode=Mode.ADD)
        try:
            bot_edges = p.edges().filter_by(lambda e: abs(e.center().Z) < 0.05)
            chamfer(bot_edges, length=0.5)
        except Exception:
            pass
    return p.part


def make_angle_gauge():
    """Precision 0 / +-45 / +-60 deg Two-Point Scale Calibration Protractor (P_cal_angle_gauge_V3).
    Flat reference base (100 mm), exact 45.000 deg and 60.000 deg edges,
    plus 24.4 mm (MG996R link) and 22.4 mm (MS18 wrist link) locating notches.
    Printed flat on XY (8 mm thick), zero supports.
    """
    t = 8.0
    y60 = 55.0 - 25.0 * math.tan(math.radians(60.0))  # 11.69873 mm -> exact 60 deg edge
    with BuildPart() as p:
        with BuildSketch(Plane.XY):
            pts = [
                (0.0, 0.0),
                (100.0, 0.0),
                (45.0, 55.0),
                (25.0, 55.0),
                (0.0, y60),
            ]
            with BuildLine():
                Polyline(*pts, close=True)
            make_face()
            with Locations((28.0, 3.0)):
                Rectangle(24.4, 6.0, mode=Mode.SUBTRACT)
            with Locations((66.0, 3.0)):
                Rectangle(22.4, 6.0, mode=Mode.SUBTRACT)
            with Locations((42.0, 26.0)):
                Circle(9.0, mode=Mode.SUBTRACT)
        extrude(amount=t)
        try:
            bot_edges = p.edges().filter_by(lambda e: abs(e.center().Z) < 0.05)
            chamfer(bot_edges, length=0.5)
        except Exception:
            pass
    return p.part


zero_jig = make_zero_jig()
angle_gauge = make_angle_gauge()

p1_step = os.path.join(PARTS, "P_cal_zero_jig_V3.step")
p2_step = os.path.join(PARTS, "P_cal_angle_gauge_V3.step")
export_step(zero_jig, p1_step)
export_step(angle_gauge, p2_step)

p1_stl = "/tmp/P_cal_zero_jig_V3.stl"
p2_stl = "/tmp/P_cal_angle_gauge_V3.stl"
export_stl(zero_jig, p1_stl, tolerance=0.02, angular_tolerance=0.1)
export_stl(angle_gauge, p2_stl, tolerance=0.02, angular_tolerance=0.1)

m1 = trimesh.load(p1_stl)
m2 = trimesh.load(p2_stl)
m1.apply_translation([-m1.bounds[0][0] + 15.0, -m1.bounds[0][1] + 40.0, -m1.bounds[0][2]])
m2.apply_translation([-m2.bounds[0][0] + 148.0, -m2.bounds[0][1] + 40.0, -m2.bounds[0][2]])

import zipfile
def export_3mf_plate(named_meshes, out_path):
    objs_xml, items_xml = [], []
    for oid, (name, mesh) in enumerate(named_meshes, start=1):
        vs = "\n".join(f'          <vertex x="{v[0]:.4f}" y="{v[1]:.4f}" z="{v[2]:.4f}"/>' for v in mesh.vertices)
        ts = "\n".join(f'          <triangle v1="{f[0]}" v2="{f[1]}" v3="{f[2]}"/>' for f in mesh.faces)
        objs_xml.append(f'    <object id="{oid}" name="{name}" type="model">\n      <mesh>\n        <vertices>\n{vs}\n        </vertices>\n        <triangles>\n{ts}\n        </triangles>\n      </mesh>\n    </object>')
        items_xml.append(f'    <item objectid="{oid}"/>')
    model_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n'
        '  <resources>\n' + "\n".join(objs_xml) + '\n  </resources>\n'
        '  <build>\n' + "\n".join(items_xml) + '\n  </build>\n'
        '</model>\n'
    )
    ct_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
        '</Types>'
    )
    rels_xml = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
        '</Relationships>'
    )
    with zipfile.ZipFile(out_path, "w", zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", ct_xml)
        zf.writestr("_rels/.rels", rels_xml)
        zf.writestr("3D/3dmodel.model", model_xml)

plate3_path = os.path.join(ROOT, "CAD", "Micro6_Arm_Plate03_CalJig_P2S_PLA_0.4_V3.3mf")
export_3mf_plate([("P_cal_zero_jig_V3", m1), ("P_cal_angle_gauge_V3", m2)], plate3_path)
all_v = np.vstack([m1.vertices, m2.vertices])
bounds = np.array([all_v.min(axis=0), all_v.max(axis=0)])
dims = bounds[1] - bounds[0]
info = {
    "P_cal_zero_jig_V3": {
        "watertight": bool(m1.is_watertight),
        "volume_cm3": round(float(m1.volume) / 1000.0, 2),
        "est_pla_g": round(float(m1.volume) / 1000.0 * 1.24 * 0.55, 1),
        "bbox_mm": [round(float(x), 1) for x in m1.extents],
    },
    "P_cal_angle_gauge_V3": {
        "watertight": bool(m2.is_watertight),
        "volume_cm3": round(float(m2.volume) / 1000.0, 2),
        "est_pla_g": round(float(m2.volume) / 1000.0 * 1.24 * 0.55, 1),
        "bbox_mm": [round(float(x), 1) for x in m2.extents],
    },
    "plate03_bbox_mm": [round(float(x), 1) for x in dims],
    "fits_p2s_256x256": bool(bounds[1][0] <= 256.0 and bounds[1][1] <= 256.0 and bounds[1][2] <= 256.0),
}
print(json.dumps(info, indent=2))

# Render clean isometric preview image
fig = plt.figure(figsize=(9, 5.2), dpi=180, facecolor="#f4f6f8")
ax = fig.add_subplot(111, projection="3d", facecolor="#f4f6f8")
for mesh, color in [(m1, "#1f7a8c"), (m2, "#e07a5f")]:
    verts = mesh.vertices[mesh.faces]
    poly = Poly3DCollection(verts, facecolor=color, edgecolor="#222222", linewidths=0.12, alpha=0.96)
    ax.add_collection3d(poly)
ax.set_xlim(0, 256); ax.set_ylim(0, 256); ax.set_zlim(0, 60)
ax.set_box_aspect([256, 256, 60])
ax.view_init(elev=38, azim=-60)
ax.set_xlabel("X (mm)"); ax.set_ylabel("Y (mm)"); ax.set_zlabel("Z (mm)")
ax.set_title("Micro6-RL V3 Calibration Jig Plate 03 (Bambu P2S 256x256, PLA, 0.4 mm, Zero Supports)", fontsize=10.5, fontweight="bold")
plt.tight_layout()
out_png = os.path.join(ROOT, "CAD", "CalJig_V3.png")
plt.savefig(out_png, dpi=180)
plt.close()
print("Saved:", out_png)
