"""Render renders/*.png from the CAD meshes."""
import sys, os, json, numpy as np, trimesh
sys.path.insert(0, os.path.dirname(__file__))
from render_lib import *
OUT = ROOT+"/renders/"; os.makedirs(OUT, exist_ok=True)
VIS = MAN["vis"]; PARTS = {v["name"]: v for v in VIS}
which = sys.argv[1:] or ["iso", "ortho", "exploded", "plates"]

if "iso" in which:
    W, H = 2000, 1600
    s = Scene(W, H); q = [-28, 22, 62, 0, 50, -75]; M = fk(q)
    for v in VIS: s.add(v["file"], COL[v["kind"]], M[v["link"]])
    s.camera((62, 0, 138), (.62, -1.0, .50), 345, persp=True)
    im = s.shot(); d = ImageDraw.Draw(im)
    d.text((60, 50), "MICRO6-RL", font=font(64, True), fill=(25, 27, 32))
    d.text((62, 130), "6-axis desktop arm   3x MG996R + 4x MS18   two-finger gripper", font=font(28), fill=(80, 85, 95))
    x = 62
    for k, t in (("print", "PLA"), ("accent", "PLA accent"), ("servo", "MG996R"), ("micro", "MS18"), ("steel", "6007 bearing / screws")):
        c = tuple(int(255*a) for a in COL[k]); d.rounded_rectangle([x, H-78, x+30, H-48], 6, fill=c, outline=(120, 120, 120)); d.text((x+42, H-63), t, font=font(26), fill=(50, 54, 60), anchor="lm"); x += 42+int(d.textlength(t, font=font(26)))+44
    im.save(OUT+"assembly_iso.png")

def dim(d, a, b, off, text, horiz, f):
    k = (185, 30, 30)
    if horiz:
        y = off; d.line([a[0], a[1], a[0], y+8*np.sign(y-a[1])], fill=(150, 150, 150), width=1); d.line([b[0], b[1], b[0], y+8*np.sign(y-b[1])], fill=(150, 150, 150), width=1)
        d.line([a[0], y, b[0], y], fill=k, width=2)
        for x, sg in ((min(a[0], b[0]), 1), (max(a[0], b[0]), -1)): d.polygon([(x, y), (x+12*sg, y-5), (x+12*sg, y+5)], fill=k)
        p = ((a[0]+b[0])/2, y)
    else:
        x = off; d.line([a[0], a[1], x, a[1]], fill=(170, 170, 170), width=1); d.line([b[0], b[1], x, b[1]], fill=(170, 170, 170), width=1)
        d.line([x, a[1], x, b[1]], fill=k, width=2)
        for y, sg in ((min(a[1], b[1]), 1), (max(a[1], b[1]), -1)): d.polygon([(x, y), (x-5, y+12*sg), (x+5, y+12*sg)], fill=k)
        p = (x, (a[1]+b[1])/2)
    bb = d.textbbox(p, text, font=f, anchor="mm"); d.rectangle([bb[0]-6, bb[1]-4, bb[2]+6, bb[3]+4], fill="white"); d.text(p, text, font=f, fill=k, anchor="mm")

if "ortho" in which:
    W, H = 2400, 1800; sheet = Image.new("RGB", (W, H), "white"); D = ImageDraw.Draw(sheet); f = font(24); fr = MAN["frames"]
    zt = fr["link6"]+5; tip = zt+49; top = zt+57.2
    def view(w, h, c, dr, height, up=(0, 0, 1)):
        s = Scene(w, h, bg=(1, 1, 1)); s.r.GradientBackgroundOff(); s.r.SetBackground(1, 1, 1)
        for v in VIS: s.add(v["file"], COL[v["kind"]])
        s.camera(c, dr, height, up); return s, s.shot()
    vh, sc = 1500, 1500/480.
    s, im = view(760, vh, (0, 0, 212), (1, 0, 0), 480); ox, oy = 60, 130; sheet.paste(im, (ox, oy)); D = ImageDraw.Draw(sheet)
    P = lambda p: tuple(np.add(s.px(p), (ox, oy)))
    dim(D, P((0, -54, 0)), P((0, 54, 0)), P((0, 0, 0))[1]+45, "108", True, f)
    z = [("J1", fr["link1"]), ("J2", fr["link2"]), ("J3", fr["link3"]), ("J4", fr["link4"]), ("J5", fr["link5"]), ("J6", fr["link6"])]
    ax = P((0, 60, 0))[0]
    for n, h in z:
        y = P((0, 0, h))[1]; D.line([ax-60, y, ax+30, y], fill=(20, 90, 190), width=2); D.text((ax+38, y), n, font=font(24, True), fill=(20, 90, 190), anchor="lm")
    s, im = view(1000, vh, (0, 0, 212), (0, -1, 0), 480); ox2 = 820; sheet.paste(im, (ox2, oy)); D = ImageDraw.Draw(sheet)
    P2 = lambda p: tuple(np.add(s.px(p), (ox2, oy)))
    dim(D, P2((-80, 0, 0)), P2((80, 0, 0)), P2((0, 0, 0))[1]+45, "160", True, f)
    x1 = P2((70, 0, 0))[0]+60
    pts = [0, fr["link2"], fr["link3"], fr["link5"], zt, tip]
    for a, b in zip(pts[:-1], pts[1:]): dim(D, P2((12, 0, a)), P2((12, 0, b)), x1, f"{b-a:.0f}", False, f)
    dim(D, P2((12, 0, fr["link2"])), P2((12, 0, zt)), x1+75, f"{zt-fr['link2']:.0f} reach to tool face", False, font(22)) if False else None
    dim(D, P2((-12, 0, 0)), P2((-12, 0, top)), P2((-80, 0, 0))[0]-25, f"{top:.0f}", False, f)
    dim(D, P2((-12, 0, fr["link2"])), P2((-12, 0, zt)), P2((-80, 0, 0))[0]+75, f"{zt-fr['link2']:.0f}", False, f)
    s, im = view(640, 480, (0, 0, 100), (0, 0, 1), 140, (0, 1, 0)); ox3, oy3 = 1740, 170; sheet.paste(im, (ox3, oy3)); D = ImageDraw.Draw(sheet)
    P3 = lambda p: tuple(np.add(s.px(p), (ox3, oy3)))
    dim(D, P3((-52, 0, 0)), P3((52, 0, 0)), oy3+480+18, "base dia 104", True, f)
    for t, p in (("FRONT", (480, 95)), ("SIDE", (1320, 95)), ("TOP", (2060, 95))): D.text(p, t, font=font(32, True), fill=(30, 33, 38), anchor="mm")
    tx, ty = 1790, 800
    D.rounded_rectangle([tx-30, ty-30, W-40, ty+760], 10, outline=(150, 155, 165), width=2)
    D.text((tx, ty), "MICRO6-RL", font=font(40, True), fill=(20, 22, 26)); ty += 66
    D.text((tx, ty), "Zero pose, dimensions in mm", font=font(24), fill=(80, 85, 95)); ty += 60
    for a, b in (("J1 base yaw", "±90°"), ("J2 shoulder pitch", "±75°"), ("J3 elbow pitch", "±90°"), ("J4 wrist roll", "±90°"), ("J5 wrist pitch", "±85°"), ("J6 tool roll", "±90°"), ("", ""),
                 ("J2 to tool face", f"{zt-fr['link2']:.0f}"), ("J2 to grip point", f"{tip-fr['link2']:.0f}"), ("Height, arm straight up", f"{top:.0f}"), ("Jaw opening", "0 to 50"), ("Shoulder height", f"{fr['link2']:.0f}"),
                 ("Arm mass, no base", f"{sum(v['mass'] for k, v in ROB['links'].items() if k != 'base_link')*1000:.0f} g"), ("Total mass", f"{sum(v['mass'] for v in ROB['links'].values())*1000:.0f} g")):
        D.text((tx, ty), a, font=font(25), fill=(40, 44, 50)); D.text((W-70, ty), b, font=font(25, True), fill=(20, 22, 26), anchor="ra"); ty += 44
    sheet.save(OUT+"assembly_ortho.png")

EXP = {"base_plate": (0, 0, 0), "J1_MG996R": (0, 0, 62), "J1_MG996R_horn": (0, 0, 78), "base_housing": (0, 0, 118), "hub_keeper": (0, 0, 172), "bearing_6007": (0, 0, 190),
  "bearing_retainer": (0, 0, 206), "turntable": (0, 0, 222), "shoulder_bracket": (0, 0, 268), "J2_MG996R": (0, 95, 268), "J2_MG996R_horn": (0, 110, 268), "idler_bush_m4_J2": (0, -45, 268),
  "upper_arm": (0, 0, 345), "J3_MG996R": (0, 95, 345), "J3_MG996R_horn": (0, 110, 345), "idler_bush_m4_J3": (0, -45, 345), "forearm": (0, 0, 408), "J4_MS18": (0, 0, 452), "J4_MS18_horn": (0, 0, 466),
  "wrist_bracket": (0, 0, 492), "J5_MS18": (0, 62, 492), "J5_MS18_horn": (0, 76, 492), "idler_bush_m3_J5": (0, -30, 492), "tool_bracket": (0, 0, 545), "J6_MS18": (0, 0, 590), "J6_MS18_horn": (0, 0, 602),
  "tool_flange": (0, 0, 622), "gripper_palm": (0, 0, 640), "GRIP_MS18": (0, -52, 640), "GRIP_MS18_horn": (0, 26, 676), "gripper_finger_drive": (-10, 40, 690), "gripper_finger_idler": (10, 40, 690), "gripper_bush": (10, 66, 690)}
if "exploded" in which:
    W, H = 1700, 2650; s = Scene(W, H)
    for v in VIS:
        if v["kind"] == "screw": continue
        s.add(v["file"], COL[v["kind"]], trans(EXP[v["name"]]))
    # pivot screws only
    s.camera((0, 25, 540), (.80, -.95, .42), 1190)
    im = s.shot(); d = ImageDraw.Draw(im); f = font(27)
    d.text((50, 40), "MICRO6-RL", font=font(56, True), fill=(25, 27, 32)); d.text((52, 108), "Exploded view (screws not shown)", font=font(28), fill=(80, 85, 95))
    fr = MAN["frames"]
    L = [("base_plate", "Base plate", (60, -50, 6), "l"), ("J1_MG996R", "MG996R (J1)", (-10, -10, 25), "l"), ("base_housing", "Base housing", (0, -44, 45), "l"), ("hub_keeper", "Hub keeper", (0, -19, 47), "l"),
         ("bearing_6007", "6007 bearing 35x62x14", (0, -31, 55), "l"), ("bearing_retainer", "Bearing retainer", (0, -44, 64), "l"), ("turntable", "Turntable", (0, -32, 69), "l"),
         ("shoulder_bracket", "Shoulder bracket", (12, -15, 73), "l"), ("J2_MG996R", "MG996R (J2)", (10, 10, 90), "r"), ("idler_bush_m4_J2", "M4 idler bush", (0, -34, 115), "l"),
         ("upper_arm", "Upper arm", (12, -15, 175), "l"), ("J3_MG996R", "MG996R (J3)", (10, 10, 200), "r"), ("idler_bush_m4_J3", "M4 idler bush", (0, -34, 225), "l"),
         ("forearm", "Forearm", (12, -28, 250), "l"), ("J4_MS18", "MS18 (J4)", (6, 0, 262), "r"), ("wrist_bracket", "Wrist bracket", (11, -20, 290), "l"), ("J5_MS18", "MS18 (J5)", (6, 0, 312), "r"),
         ("tool_bracket", "Tool bracket", (10, -26, 335), "l"), ("J6_MS18", "MS18 (J6)", (6, 0, 350), "r"), ("tool_flange", "Tool flange", (0, -12, 370), "l"), ("gripper_palm", "Gripper palm", (-12, -11, 384), "l"), ("GRIP_MS18", "MS18 (gripper)", (-8, -28, 388), "l"), ("gripper_finger_drive", "Drive finger", (-14, -.4, 402), "l"), ("gripper_finger_idler", "Idler finger", (14, 0, 424), "r"), ("gripper_bush", "Gripper bush", (18, 6, 388), "r")]
    for side in "lr":
        it = sorted([(s.px(np.add(p, EXP[n])), t) for n, t, p, sd in L if sd == side], key=lambda a: a[0][1]); last = 150
        for tip, t in it:
            y = max(tip[1], last+58); last = y
            label(d, (60, y) if side == "l" else (W-60, y), tip, t, f, anchor="lm" if side == "l" else "rm")
    # redraw labels on top of leaders is implicit (label after line)
    im.save(OUT+"assembly_exploded.png")

if "plates" in which:
    lay = json.load(open(B+"/plates.json")); n = len(lay); S = 1100; W, H = n*(S+80)+60, S+430
    sheet = Image.new("RGB", (W, H), "white"); 
    pal = [(.27, .55, .80), (.95, .60, .15), (.36, .66, .45), (.75, .40, .42), (.55, .47, .75), (.45, .62, .68)]
    for i, (k, it) in enumerate(lay.items()):
        s = Scene(S, S, bg=(.93, .94, .95)); s.r.GradientBackgroundOff(); s.r.SetBackground(.93, .94, .95)
        for j, nme in enumerate(it): s.add(B+f"/placed_{nme}.stl", COL["accent"] if MAN["parts"][nme]["accent"] else pal[(j*2+j//3) % 6] if False else (.40, .47, .56))
        s.camera((128, 128, 0), (0, 0, 1), 262, (0, 1, 0)); im = s.shot(); d = ImageDraw.Draw(im)
        a, b = s.px((0, 0, 0)), s.px((256, 256, 0)); d.rectangle([a[0], b[1], b[0], a[1]], outline=(60, 65, 75), width=3)
        for g in range(32, 256, 32):
            pass
        for g, (nme, bb) in enumerate(it.items(), 1):
            m = trimesh.load(B+f"/placed_{nme}.stl"); t = m.triangles[(m.triangles[:, :, 2].max(1) < .01)]
            c3 = t.mean(1); a = np.abs(np.cross(t[:, 1]-t[:, 0], t[:, 2]-t[:, 0])[:, 2]); kk = np.argmin(np.linalg.norm(c3[:, :2]-m.bounds[:, :2].mean(0), axis=1)+(a < 6)*30)
            if nme == "bearing_retainer": p = (m.bounds[0][0]+8, m.bounds[:, 1].mean())
            elif nme == "coupon_bearing_ring": p = (m.bounds[0][0]+3, m.bounds[:, 1].mean())
            elif nme in ("hub_keeper", "coupon_hub_plug"): p = (m.bounds[0][0]+5, m.bounds[:, 1].mean())
            elif nme == "base_housing": p = (m.bounds[:, 0].mean(), m.bounds[0][1]+13)
            else: p = c3[kk][:2]
            c = s.px((*p, 0)); r = 15; d.ellipse([c[0]-r, c[1]-r, c[0]+r, c[1]+r], fill=(255, 255, 255), outline=(20, 22, 26), width=2)
            d.text(c, str(g), font=font(18, True), fill=(20, 22, 26), anchor="mm")
        ox = 60+i*(S+80); sheet.paste(im, (ox, 130)); D = ImageDraw.Draw(sheet)
        D.text((ox, 60), f"Plate {i+1}: {k.split('_', 1)[1].replace('_', ' ').replace('coupon turret', 'coupon, turret')}", font=font(34, True), fill=(20, 22, 26), anchor="lm")
        D.text((ox, 104), f"{len(it)} parts, Bambu P2S 256 x 256 mm, PLA, no supports", font=font(23), fill=(80, 85, 95), anchor="lm")
        for g, nme in enumerate(it, 1):
            D.text((ox+((g-1)//6)*370, 130+S+30+((g-1) % 6)*44), f"{g}  {nme.replace('_', ' ')}", font=font(24), fill=(30, 33, 38), anchor="lm")
    sheet.save(OUT+"plate_layout.png")
