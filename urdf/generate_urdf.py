"""Write urdf/micro6_arm.urdf from config/robot.json."""
import json, math, os
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
R = json.load(open(ROOT+"/config/robot.json"))
MAT = {"print": "charcoal", "accent": "amber", "hardware": "servo"}
# primitive collision shapes in each link frame: (type, size, xyz)
C = {"base_link": [("box", "0.160 0.108 0.006", "0 0 0.003"), ("cylinder", (0.044, 0.0595), "0 0 0.03575")],
     "link1": [("box", "0.024 0.056 0.058", "0 -0.0015 0.033")],
     "link2": [("box", "0.024 0.061 0.030", "0 -0.0005 0.016"), ("box", "0.024 0.034 0.096", "0 -0.009 0.079")],
     "link3": [("box", "0.024 0.061 0.040", "0 -0.0005 0.020")],
     "link4": [("box", "0.022 0.036 0.052", "0 -0.006 0.027")],
     "link5": [("box", "0.020 0.044 0.034", "0 -0.0065 0.016")],
     "link6": [("cylinder", (0.012, 0.0075), "0 0 0.00375"), ("box", "0.044 0.040 0.025", "-0.003 -0.010 0.0165"), ("box", "0.040 0.008 0.034", "0 0 0.045")]}
o = ['<?xml version="1.0"?>', '<!-- Generated from CAD by urdf/generate_urdf.py. Zero pose: arm straight up. -->', '<robot name="micro6_rl_arm">',
     '  <mujoco><compiler meshdir="meshes" strippath="true" balanceinertia="true" discardvisual="false" fusestatic="false"/></mujoco>',
     '  <material name="charcoal"><color rgba="0.24 0.25 0.28 1"/></material>', '  <material name="amber"><color rgba="0.98 0.58 0.08 1"/></material>',
     '  <material name="servo"><color rgba="0.10 0.20 0.45 1"/></material>']
for n, L in R["links"].items():
    I = L["inertia"]; c = " ".join(f"{x:.6f}" for x in L["com"])
    o += [f'  <link name="{n}">', f'    <inertial><origin xyz="{c}" rpy="0 0 0"/><mass value="{L["mass"]:.5f}"/>'
          f'<inertia ixx="{I[0][0]:.4e}" ixy="{I[0][1]:.4e}" ixz="{I[0][2]:.4e}" iyy="{I[1][1]:.4e}" iyz="{I[1][2]:.4e}" izz="{I[2][2]:.4e}"/></inertial>']
    for g, m in MAT.items():
        f = f"meshes/{n}_{g}.stl"
        if os.path.exists(f"{ROOT}/urdf/{f}"):
            o.append(f'    <visual><geometry><mesh filename="{f}"/></geometry><material name="{m}"/></visual>')
    for t, s, x in C[n]:
        geo = f'<box size="{s}"/>' if t == "box" else f'<cylinder radius="{s[0]}" length="{s[1]}"/>'
        o.append(f'    <collision><origin xyz="{x}" rpy="0 0 0"/><geometry>{geo}</geometry></collision>')
    o.append("  </link>")
for i, j in enumerate(R["joints"]):
    e, v = ((0.65, 5.0) if i < 3 else (0.10, 8.0))
    o += [f'  <joint name="{j["name"]}" type="revolute">', f'    <parent link="{j["parent"]}"/><child link="{j["child"]}"/>',
          f'    <origin xyz="{" ".join(str(x) for x in j["xyz"])}" rpy="0 0 0"/><axis xyz="{" ".join(map(str, j["axis"]))}"/>',
          f'    <limit lower="{math.radians(j["lower"]):.6f}" upper="{math.radians(j["upper"]):.6f}" effort="{e}" velocity="{v}"/>',
          f'    <dynamics damping="{0.02 if i < 3 else 0.003}" friction="{0.03 if i < 3 else 0.005}"/>', "  </joint>"]
for n, x in (("tool0", R["flange_xyz"]), ("tcp", R["tcp_xyz"])):
    o += [f'  <link name="{n}"/>', f'  <joint name="{n}_fixed" type="fixed"><parent link="link6"/><child link="{n}"/><origin xyz="{" ".join(map(str, x))}" rpy="0 0 0"/></joint>']
o.append("</robot>")
open(ROOT+"/urdf/micro6_arm.urdf", "w").write("\n".join(o)+"\n"); print("wrote urdf/micro6_arm.urdf")
