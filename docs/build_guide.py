"""Build docs/ASSEMBLY_GUIDE.pdf: line-art steps rendered from the CAD meshes."""
import io, os, sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"))
from render_lib import *
from reportlab.pdfgen import canvas
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
pdfmetrics.registerFont(TTFont("R", FR)); pdfmetrics.registerFont(TTFont("B", FB))
PW, PH = 612, 792; NEW = (1.0, .80, .48); V = {v["name"]: v for v in MAN["vis"]}
c = canvas.Canvas(ROOT+"/docs/ASSEMBLY_GUIDE.pdf", pagesize=(PW, PH)); c.setTitle("MICRO6-RL assembly guide"); page = [0]

def T(x, y, s, size=11, b=False, a="l", col=0):
    c.setFont("B" if b else "R", size); c.setFillGray(col); {"l": c.drawString, "c": c.drawCentredString, "r": c.drawRightString}[a](x, y, s)
def para(x, y, lines, size=10, lead=15):
    for l in lines:
        b = l.startswith("*"); T(x, y, l.lstrip("*"), size, b); y -= lead
    return y
def end():
    page[0] += 1
    if page[0] > 1: T(PW/2, 26, str(page[0]), 10, True, "c")
    c.showPage()
def step(n, title):
    T(40, PH-86, str(n), 58, True); T(92 if n < 10 else 134, PH-68, title, 19, True)
def box(x, y, w, h, r=10, lw=1.4, fill=None):
    c.setLineWidth(lw); c.setStrokeGray(0)
    if fill is not None: c.setFillGray(fill)
    c.roundRect(x, y, w, h, r, fill=int(fill is not None))
def arrow(p, q, w=2.2, dash=False, head=8):
    p, q = np.array(p, float), np.array(q, float); d = (q-p)/np.linalg.norm(q-p); n = np.array([-d[1], d[0]])
    c.setStrokeGray(0); c.setFillGray(0); c.setLineWidth(w); c.setDash(4, 3) if dash else c.setDash()
    e = q-d*head; c.line(*p, *e); c.setDash(); k = c.beginPath(); k.moveTo(*q); k.lineTo(*(e+n*head*.5)); k.lineTo(*(e-n*head*.5)); k.close(); c.drawPath(k, fill=1, stroke=0)
def lead(p, q):
    c.setLineWidth(.8); c.setStrokeGray(.25); c.setDash(); c.line(*p, *q); c.setFillGray(0); c.circle(*q, 1.8, fill=1, stroke=0)
def tag(x, y, s, size=10, a="c", to=None):
    w = pdfmetrics.stringWidth(s, "B", size)+12; x0 = {"c": x-w/2, "l": x, "r": x-w}[a]
    if to is not None: lead((min(max(to[0], x0), x0+w), y+size*.35), to)
    c.setFillGray(1); c.setStrokeGray(0); c.setLineWidth(1); c.roundRect(x0, y-5, w, size+8, 5, fill=1); T(x0+6, y, s, size, True)

class Art:
    """items: [(vis name, offset, is_new)]. Draws into the page box and maps world points to page points."""
    def __init__(s, items, bx, center, dr, height, up=(0, 0, 1), px=2.6, frame=False, raw=False):
        s.raw = raw
        x, y, w, h = bx; W, H = int(w*px), int(h*px); sc = Scene(W, H, line=True, ss=2)
        for it in items:
            n, off = it[0], it[1]; f = V[n]["file"] if n in V and not s.raw else ROOT+"/print/stl/"+n+".stl"
            sc.add(f, None, trans(off), shade=NEW if len(it) > 2 and it[2] else ((.86, .87, .89) if n in V and V[n]["kind"] in ("servo", "micro", "steel") else (1, 1, 1)))
        sc.camera(center, dr, height, up); im = sc.shot(); s.sc, s.bx, s.px = sc, bx, px
        b = io.BytesIO(); im.save(b, "PNG"); b.seek(0); c.drawImage(ImageReader(b), x, y, w, h)
        if frame: box(x, y, w, h)
    def __call__(s, p):
        X, Y = s.sc.px(p); x, y, w, h = s.bx; return x+X/s.px, y+h-Y/s.px

def screws(size, link=None, pred=lambda v: True):
    return [v["name"] for v in MAN["vis"] if v["kind"] == "screw" and v["name"].endswith(size) and (link is None or v["link"] == link) and pred(v)]
def ctr(n):
    b = poly(V[n]["file"]).GetBounds(); return np.array([(b[0]+b[1])/2, (b[2]+b[3])/2, (b[4]+b[5])/2])
Z = MAN["frames"]; ISO = (.85, -1, .55); O = (0, 0, 0)
ALL = [v["name"] for v in MAN["vis"]]

def by_z(names, lo, hi): return [n for n in names if lo <= ctr(n)[2] <= hi]

# ------------------------------------------------------------------ 1 cover
T(PW/2, PH-104, "MICRO6-RL", 62, True, "c"); T(PW/2, PH-132, "6-axis desktop arm for reinforcement learning", 14, a="c")
Art([(n, O) for n in ALL], (56, 170, 500, 470), (0, 0, 212), (.75, -1, .38), 460)
for i, (a, b) in enumerate((("12 h 15 min", "print time (estimate)"), ("3 to 4 h", "build time (estimate)"), ("340 g", "PLA, 2 plates"), ("1", "person"))):
    x = 40+i*135; box(x, 74, 126, 62); T(x+63, 109, a, 15, True, "c"); T(x+63, 88, b, 8.6, a="c")
end()

# ------------------------------------------------------------ 2 tools, safety
T(40, PH-70, "You need", 24, True)
def icon(i, name, sub, draw):
    x = 40+(i % 4)*135; y = PH-215-(i//4)*140; box(x, y, 126, 126); c.saveState(); c.translate(x+63, y+78); c.setLineWidth(2.4); c.setStrokeGray(0); c.setFillGray(1); c.setLineCap(1); draw(); c.restoreState(); T(x+63, y+24, name, 10, True, "c"); T(x+63, y+11, sub, 8.2, a="c")
def hexkey(): c.setLineWidth(6); c.line(-22, 26, -22, -18); c.line(-22, -18, 28, -18)
def iron(): c.setLineWidth(9); c.line(8, 8, 30, 30); c.setLineWidth(3); c.line(8, 8, -16, -16); c.setLineWidth(1.6); c.rect(-30, -26, 12, 9); c.line(-30, -21.5, -18, -21.5)
def cal(): c.rect(-34, 8, 68, 10); c.line(-28, 8, -28, -20); c.line(-20, 8, -28, -20); c.rect(-4, 3, 26, 20, fill=1); c.line(0, 3, 0, -20); c.line(8, 3, 0, -20)
def drv(): c.setLineWidth(12); c.line(-28, 24, -10, 8); c.setLineWidth(3); c.line(-10, 8, 26, -22)
def twz(): c.setLineWidth(2.6); c.line(-30, 22, 28, -14); c.line(-30, 22, 26, -20); c.circle(-30, 22, 3)
def mm(): c.roundRect(-20, -28, 40, 58, 5); c.rect(-14, 10, 28, 14); c.circle(0, -8, 9); c.line(0, -8, 5, -2)
def cut(): c.setLineWidth(5); c.line(-26, -24, 6, 8); c.line(8, -26, -12, 8); c.setLineWidth(3); c.line(6, 8, 0, 26); c.line(-12, 8, 0, 26)
def clamp(): c.setLineWidth(5); c.line(-20, 24, -20, -22); c.line(-20, 24, 18, 24); c.line(-20, -22, 18, -22); c.setLineWidth(3); c.line(14, -22, 14, 6); c.line(6, 6, 22, 6)
for i, a in enumerate((("Hex keys", "1.5, 2.5, 3 mm", hexkey), ("Soldering iron", "M2 + M3 insert tips", iron), ("Calipers", "to check fits", cal), ("Phillips driver", "small, for horn screws", drv),
                       ("Tweezers", "to hold M2 nuts", twz), ("Multimeter", "to set each LM2596", mm), ("Wire stripper", "", cut), ("2 clamps", "base to the desk", clamp))): icon(i, *a)
box(40, 96, 532, 290, 12, 3)
c.setFillGray(0); q = c.beginPath(); q.moveTo(64, 318); q.lineTo(92, 366); q.lineTo(120, 318); q.close(); c.drawPath(q, fill=1); T(92, 325, "!", 28, True, "c", 1)
T(134, 344, "CENTER ALL 7 SERVOS TO 90° FIRST", 18, True); T(134, 324, "Do this before you screw any horn on.", 12)
para(64, 292, ["*1.  Power one servo at a time and run:   python control/serial_bridge.py PORT center",
  "*2.  Fit the horn while the servo holds 1500 us. Then cut power.", "",
  "•  Clamp the base before any motion. It can walk or tip when the arm stops fast.",
  "•  Never power servos from the ESP32 or Arduino. Never use the bare-lead mains cord.",
  "•  The E-stop button stops the servo pulses only. Unplug the battery to cut power.",
  "•  When the servos relax, the arm drops. Hold it up first.",
  "•  Servos and LM2596 boards get hot. Relax the arm between runs; PLA softens near 55 °C.",
  "•  Inserts go in at about 220 °C. Burn risk."], 10.2, 19)
end()

# ------------------------------------------------------------------ 3 parts
T(40, PH-62, "Printed parts", 22, True); P = MAN["parts"]
G = [("base_plate", 1), ("base_housing", 1), ("bearing_retainer", 1), ("hub_keeper", 1), ("turntable", 1), ("shoulder_bracket", 1), ("upper_arm", 1), ("forearm", 1), ("wrist_bracket", 1), ("tool_bracket", 1), ("tool_flange", 1), ("idler_bush_m4_J2", 2), ("idler_bush_m3_J5", 2), ("gripper_palm", 1), ("gripper_finger_drive", 1), ("gripper_finger_idler", 1), ("coupon_insert_and_servo", 1)]
NM = {"idler_bush_m4_J2": "bush M4", "idler_bush_m3_J5": "bush M3", "gripper_finger_drive": "drive finger", "gripper_finger_idler": "idler finger", "coupon_insert_and_servo": "coupon (3 pcs)"}
for i, (n, q_) in enumerate(G):
    x = 40+(i % 6)*89.2; y = PH-174-(i//6)*106; box(x, y, 85, 101, 7, .9); e = np.array(P[n]["bbox"])
    Art([(n, O)], (x+4, y+19, 77, 66), e/2, (.7, -1, .9), max(np.hypot(e[0], e[1])*.94, e[2]*1.6), px=3.4, raw=True)
    T(x+42, y+8, NM.get(n, n.replace("_", " ")), 7.4, True, "c"); T(x+8, y+86, f"{q_}×", 12, True)
T(40, 374, "Hardware", 22, True)
def sk(L, d):       # socket screw icon
    c.setLineWidth(1.2); c.setFillGray(1); c.rect(-L/2-d*.9, -d*.85, d*.95, d*1.7, fill=1); c.rect(-L/2, -d/2, L, d, fill=1)
    k = -L/2+2.5
    while k < L/2: c.line(k, -d/2, k+1.2, d/2); k += 3
def ins(L, d): c.setLineWidth(1.2); c.rect(-L/2, -d/2, L, d); [c.line(-L/2+k*L/8, -d/2, -L/2+k*L/8, d/2) for k in (1, 2, 3, 5, 6, 7)]
def nut(r): 
    c.setLineWidth(1.4); k = c.beginPath(); [(k.moveTo if a == 0 else k.lineTo)(r*np.cos(a*np.pi/3), r*np.sin(a*np.pi/3)) for a in range(6)]; k.close(); c.drawPath(k); c.circle(0, 0, r*.5)
def wash(r): c.setLineWidth(1.4); c.circle(0, 0, r); c.circle(0, 0, r*.48)
def ring(): c.setLineWidth(1.6); c.circle(0, 0, 18); c.circle(0, 0, 15); c.circle(0, 0, 11.5); c.circle(0, 0, 9); [c.circle(13.2*np.cos(a*.785), 13.2*np.sin(a*.785), 1.6) for a in range(8)]
S = MAN["screws"]; H = [(S["M2x4"], "M2×4", lambda: sk(8, 5)), (S["M2x6"], "M2×6", lambda: sk(12, 5)), (S["M2x8"], "M2×8", lambda: sk(16, 5)), (S["M2x12"], "M2×12", lambda: sk(24, 5)), (S["M3x8"], "M3×8", lambda: sk(18, 8)), (S["M3x12"], "M3×12", lambda: sk(26, 8)), (S["M4x14"], "M4×14", lambda: sk(30, 11)),
  (8, "M2×4 insert", lambda: ins(12, 9)), (8, "M3×4 insert", lambda: ins(12, 12)), (17, "M3×6 insert", lambda: ins(18, 12)), (8, "M2 nut", lambda: nut(7)), (1, "M3 nut", lambda: nut(9)), (2, "M4 nut", lambda: nut(12)),
  (12, "M3 washer", lambda: wash(9)), (1, "6007 bearing", ring), (3, "MG996R + horn", "J1_MG996R"), (4, "MS18 + horn", "J4_MS18"), (1, "ESP32 DevKit", None), (5, "LM2596", None)]
def chip(w, h): c.setLineWidth(1.4); c.rect(-w/2, -h/2, w, h); c.rect(-w/5, -h/4, w*.4, h/2); [c.line(-w/2+3+k*(w-6)/7, s_*h/2, -w/2+3+k*(w-6)/7, s_*(h/2+3)) for k in range(8) for s_ in (-1, 1)]
for i, (q_, n, d) in enumerate(H):
    x = 40+(i % 7)*76.4; y = 262-(i//7)*98; box(x, y, 72.5, 92, 7, .9)
    if isinstance(d, str):
        m = ctr(d); Art([(d, O), (d+"_horn", O)], (x+3, y+20, 66, 56), m+[0, 0, 4], (.7, -1, .5), 62 if "MG" in d else 38, px=3)
    else:
        c.saveState(); c.translate(x+37, y+44); (d or (lambda: chip(48, 22) if "ESP" in n else chip(36, 20)))(); c.restoreState()
    T(x+36, y+8, n, 7.2, True, "c"); T(x+7, y+76, f"{q_}×", 12, True)
T(40, 48, "Also: 5 A blade fuse + holder, 5× 1000 µF capacitor, tactile button, lever connectors, Dupont wires, breadboard.", 8.6)
end()

# ----------------------------------------------------------------- 4 coupon
step(1, "Print the coupon first")
T(92, PH-88, "Open plate 2, keep the three coupon parts, delete the rest, print. About 1 hour.", 10.5)
Art([("coupon_bearing_ring", (0, 0, 0)), ("coupon_hub_plug", (17, 17, 0)), ("coupon_insert_and_servo", (92, 15, 0))], (40, 430, 532, 240), (92, 32, 0), (.25, -1, 1.25), 104)
box(40, 212, 256, 200); box(316, 212, 256, 200)
T(54, 388, "Bearing ring and plug", 13, True)
para(54, 366, ["Drop the 6007 bearing into the ring.", "It stops at the step that fits:", "62.3 (top) / 62.2 / 62.1 / 62.0 mm.", "", "Slide the plug into the bearing bore:", "34.7 (top) / 34.8 / 34.9 / 35.0 mm.", "", "*CAD uses 62.1 and 34.9."], 10, 17)
T(330, 388, "Insert and servo block", 13, True)
para(330, 366, ["M3 insert holes: 4.0 / 4.1 / 4.2 mm.", "M2 insert holes: 3.0 / 3.1 / 3.2 mm.", "Pick the one that goes in straight", "with no bulge. *".replace("*", ""), "", "Both servo bodies must pass their", "window without force.", "*CAD uses 4.1 and 3.1."], 10, 17)
box(40, 92, 532, 102, 10, 2.4); T(56, 170, "Fit is off?", 13, True)
para(56, 150, ["Change brg_od, brg_id, m3_ins, m2_ins or pocket in FIT (cad/model.py), then run", "cad/generate_cad.py and cad/make_plates.py. Only then print the full plates.",
               "*Bambu Studio: PLA Basic, 0.20 mm, 4 walls, 25 % gyroid, no supports, fan off for 3 layers."], 9.8, 17)
end()

# ---------------------------------------------------------------- 5 inserts
step(2, "Inserts and nuts")
T(92, PH-88, "Insert tip at about 220 °C. Push to 90 % depth, finish flush with a flat plate, let it cool.", 10.5)
def cell(i, name, n, dr, up, height, tags, off=O, flip=None):
    x = 40+(i % 2)*271; y = 478-(i//2)*205; box(x, y, 261, 198, 9, 1); b = poly(V[n]["file"]).GetBounds(); m = [(b[0]+b[1])/2, (b[2]+b[3])/2, (b[4]+b[5])/2]
    A = Art([(n, O)], (x+4, y+4, 253, 170), m, dr, height, up); T(x+10, y+181, name, 11, True)
    for (s_, p, tx, ty) in tags: tag(x+tx, y+ty, s_, 8.6, "l" if tx < 130 else "r", A(p))
oy = -9.17
cell(0, "Base plate", "base_plate", (.6, -1, .9), (0, 0, 1), 128, [("4× M3×6", (-34.9, -5, 31), 10, 158), ("4× M3×4", (33.9, 33.9, 6), 251, 158)])
cell(1, "Base housing", "base_housing", (.6, -1, .9), (0, 0, 1), 118, [("4× M3×6", (0, -37.3, 62), 10, 158)])
cell(2, "Turntable, both faces", "turntable", (.5, -1, -.75), (0, 0, 1), 80, [("4× M2×4", (9.9, -9.9, 48.6), 10, 12), ("4× M3×4 (top face)", (32, 0, 71), 251, 158)])
cell(3, "Shoulder bracket + upper arm", "upper_arm", (.75, 1, .35), (0, 0, 1), 170, [("4× M3×6 each", (5, 7.4, Z["link3"]-34.9), 251, 60), ("M4 nut each", (0, -20, Z["link3"]), 10, 150)])
cell(4, "Wrist bracket", "wrist_bracket", (.95, 1, .35), (0, 0, 1), 66, [("2× M2 nut (slide in)", (11, -11, Z["link5"]-19.1), 10, 12), ("M3 nut", (0, -20, Z["link5"]), 10, 150)])
x = 311; y = 68; box(x, y, 261, 198, 9, 1); T(x+10, y+181, "Tool flange + gripper palm", 11, True)
A = Art([("tool_flange", O)], (x+4, y+4, 112, 165), (0, 0, Z["link6"]+2.5), (.5, -1, 1.1), 40); tag(x+10, y+150, "4× M2×4", 8.6, "l", A((-6, 6, Z["link6"]+5)))
A = Art([("gripper_palm", O)], (x+112, y+4, 145, 165), (-3, -4, Z["link6"]+17), (.5, 1, .7), 58); tag(x+251, y+150, "1× M3×6", 8.6, "r", A((MAN["grip"]["x"], -.7, MAN["grip"]["z"])))
end()

# --------------------------------------------------------- 6 base 3a, 3b
step(3, "Base, 6007 bearing and J1 servo")
A = Art([("base_plate", O), ("J1_MG996R", (0, 0, 48), 1), ("J1_MG996R_horn", (0, 0, 74), 1)]+[(n, (0, 0, 74)) for n in screws("M3x12", "base_link")], (40, 385, 300, 300), (0, 0, 62), ISO, 178)
arrow(A((-10, 0, 46)), A((-10, 0, 30))); tag(48, 660, "A", 14, "l"); tag(330, 610, "4× M3×12 + washer", 9.5, "r", A(ctr(screws("M3x12", "base_link")[3])+[0, 0, 74])); tag(330, 640, "centered servo + horn", 9.5, "r", A((8, 0, 122)))
para(352, 640, ["*A", "Drop the J1 servo between the posts.", "The shaft sits over the plate centre.", "Lead goes out through the tunnel.", "Fit 4 screws, then the horn."], 10, 16)
E = dict(turntable=70, bearing_retainer=44, bearing_6007=20, hub_keeper=-14)
A = Art([(k, (0, 0, v), k in ("turntable", "hub_keeper")) for k, v in E.items()]+[(n, (0, 0, -34)) for n in screws("M2x6", "link1")], (240, 60, 332, 320), (0, 0, 78), (.85, -1, .30), 176)
tag(250, 350, "B", 14, "l"); tag(566, 330, "turntable", 9.5, "r", A((28, -10, 138))); tag(566, 268, "retainer", 9.5, "r", A((40, -12, 107))); tag(566, 200, "6007 bearing", 9.5, "r", A((28, -10, 76))); tag(566, 142, "hub keeper", 9.5, "r", A((18, -5, 32))); tag(566, 92, "4× M2×6", 9.5, "r", A((9.9, 9.9, 10)))
arrow(A((-48, 0, 125)), A((-48, 0, 40)))
para(44, 320, ["*B", "Slide the retainer over the hub,", "then press the bearing on.", "Push on the INNER ring only.", "Lock it with the hub keeper."], 10, 16)
end()

# --------------------------------------------------------------- 7 base 3c
step(3, "Base, continued")
sub = ["turntable", "bearing_retainer", "bearing_6007", "hub_keeper"]
rs = [n for n in screws("M3x8", "base_link") if ctr(n)[2] > 40]; fs = [n for n in screws("M3x8", "base_link") if ctr(n)[2] < 40]; hs = [n for n in screws("M2x8", "link1")]
A = Art([("base_plate", O), ("J1_MG996R", O), ("J1_MG996R_horn", O), ("base_housing", (0, 0, 62), 1)]+[(n, (0, 0, 118), 1) for n in sub]+[(n, (0, 0, 142)) for n in rs]+[(n, (0, 0, 78)) for n in fs]+[(n, (0, 0, 168)) for n in hs], (40, 126, 532, 556), (0, 0, 118), (.85, -1, .42), 285)
tag(48, 652, "C", 14, "l"); tag(48, 430, "D", 14, "l")
tag(566, 640, "3rd:  4× M2×8 into the horn", 10, "r", A(ctr(hs[0])+[0, 0, 170])); tag(566, 560, "1st:  4× M3×8", 10, "r", A(ctr(rs[0])+[0, 0, 144])); tag(566, 330, "2nd:  4× M3×8", 10, "r", A(ctr(fs[3])+[0, 0, 80]))
arrow(A((-62, 0, 178)), A((-62, 0, 140))); arrow(A((-66, 0, 90)), A((-66, 0, 40)))
para(48, 104, ["*C   Press the bearing into the housing (push on the OUTER ring), then screw the retainer down.", "*D   Lower onto the plate, rear slot over the lead. ", "     Turn the turntable until its slots line up with the horn holes. The rim notch faces front, away from the lead slot.",
  "     It must spin freely by hand before you fit the horn screws."], 9.3, 16)
end()

# ---------------------------------------------------------------- 8 step 4
base = ["base_plate", "base_housing", "bearing_retainer", "turntable"]+rs+fs
step(4, "Shoulder bracket and J2 servo")
bs = screws("M3x8", "link1"); f2 = screws("M3x12", "link1")
A = Art([(n, O) for n in base]+[("shoulder_bracket", (0, 0, 38), 1), ("J2_MG996R", (78, 0, 38), 1), ("J2_MG996R_horn", (78, 0, 38))]+[(n, (0, 0, 66)) for n in bs]+[(n, (78, 32, 38)) for n in f2], (40, 130, 532, 550), (24, 0, 92), (.62, -1, .42), 262)
arrow(A((-24, -28, 116)), A((-24, -28, 82))); arrow(A((52, -10, 126)), A((22, -10, 126)))
tag(48, 640, "4× M3×8", 10, "l", A(ctr(bs[0])+[0, 0, 70])); tag(566, 640, "4× M3×12 + washer", 10, "r", A(ctr(f2[3])+[78, 34, 38])); tag(566, 330, "slide in from the side", 10, "r", A((88, -19, 120)))
para(48, 104, ["Bolt the bracket on first. Seen from the front (rim notch side), its closed wall is on the left.", "Slide the J2 servo in sideways, shaft at the top. Fit 4 screws, then the centered horn."], 10, 17)
end()

# ---------------------------------------------------------------- 9 step 5
step(5, "Upper arm and J3 servo")
b4 = base+["shoulder_bracket", "J2_MG996R", "J2_MG996R_horn"]+bs+f2
h2 = [n for n in screws("M2x8", "link2")]; m4 = screws("M4x14", "link1"); f3 = screws("M3x12", "link2")
A = Art([(n, O) for n in b4]+[("upper_arm", (0, 0, 46), 1), ("idler_bush_m4_J2", (0, -42, 0), 1), ("J3_MG996R", (70, 0, 46), 1), ("J3_MG996R_horn", (70, 0, 46))]+[(n, (0, -66, 0)) for n in m4]+[(n, (0, 42, 0)) for n in h2]+[(n, (70, 32, 46)) for n in f3], (40, 130, 532, 555), (14, 0, 152), (.78, -1, .30), 330)
arrow(A((-26, 0, 205)), A((-26, 0, 160))); arrow(A((48, 0, 262)), A((20, 0, 262)))
tag(48, 420, "bush, then M4×14", 10, "l", A((0, -80, 115))); tag(566, 255, "4× M2×8 into the horn", 10, "r", A(ctr(h2[0])+[0, 44, 0])); tag(566, 640, "4× M3×12 + washer", 10, "r", A(ctr(f3[3])+[70, 34, 46])); tag(48, 640, "upper arm", 10, "l", A((-12, -10, 235)))
para(48, 104, ["Slide the arm down over the J2 servo, straight up. The bush goes through the ear and clamps to the bracket.", "Tighten the M4 fully: the arm turns on the bush, not on the screw. Then fit the J3 servo and its horn."], 9.6, 17)
end()

# --------------------------------------------------------------- 10 step 6
step(6, "Forearm and J4 servo")
b5 = ["upper_arm", "J3_MG996R", "J3_MG996R_horn"]+f3; h3 = screws("M2x8", "link3"); m43 = screws("M4x14", "link2"); f4 = screws("M2x12", "link3")
A = Art([(n, O) for n in b5]+[("forearm", (0, 0, 44), 1), ("J4_MS18", (0, 0, 84), 1), ("J4_MS18_horn", (0, 0, 96), 1), ("idler_bush_m4_J3", (0, -34, 0), 1)]+[(n, (0, -56, 0)) for n in m43]+[(n, (0, 34, 0)) for n in h3]+[(n, (0, 0, 104)) for n in f4], (40, 130, 532, 555), (0, 0, 265), (.85, -1, .34), 262)
arrow(A((-26, -30, 290)), A((-26, -30, 250))); arrow(A((0, 26, 352)), A((0, 26, 322)))
tag(48, 330, "bush, then M4×14", 10, "l", A((0, -72, 225))); tag(566, 330, "4× M2×8 into the horn", 10, "r", A(ctr(h3[0])+[0, 36, 0])); tag(48, 650, "2× M2×12 + M2 nut below", 10, "l", A(ctr(f4[0])+[0, 0, 106])); tag(566, 610, "centered servo + horn", 10, "r", A((0, 6, 375)))
para(48, 104, ["Same joint as step 5. Then thread the J4 lead through the deck and drop the servo in from above.", "The servo body points to the bush side. Hold the two M2 nuts under the deck with tweezers."], 10, 17)
end()

# --------------------------------------------------------------- 11 step 7
step(7, "Wrist, J5 and J6")
z4 = Z["link4"]; z5 = Z["link5"]; z6 = Z["link6"]
w1 = [n for n in screws("M2x6", "link4")]; f5 = screws("M2x12", "link4"); p5 = screws("M3x12", "link4"); h5 = screws("M2x6", "link5"); f6 = screws("M2x12", "link5"); h6 = [n for n in screws("M2x6", "link6") if ctr(n)[2] < z6+4]; ptr = [n for n in screws("M2x6", "link6") if ctr(n)[2] >= z6+4]
A = Art([("forearm", O), ("J4_MS18", O), ("J4_MS18_horn", O), ("wrist_bracket", (0, 0, 26), 1), ("J5_MS18", (44, 0, 26), 1), ("J5_MS18_horn", (44, 0, 26))]+[(n, (0, 0, 60)) for n in w1]+[(n, (44, 20, 26)) for n in f5], (40, 330, 262, 345), (12, 0, 300), (.72, -1, .34), 150)
tag(46, 650, "A", 14, "l"); arrow(A((-14, -20, 306)), A((-14, -20, 290))); arrow(A((34, -8, 345)), A((16, -8, 345)))
tag(296, 380, "2× M2×6", 9, "r", A(ctr(w1[1])+[0, 0, 60])); tag(296, 640, "2× M2×12", 9, "r", A(ctr(f5[1])+[44, 22, 26]))
b6 = ["wrist_bracket", "J5_MS18", "J5_MS18_horn"]+f5
A = Art([(n, O) for n in b6]+[("tool_bracket", (0, 0, 30), 1), ("idler_bush_m3_J5", (0, -20, 0), 1), ("J6_MS18", (0, 0, 58), 1), ("J6_MS18_horn", (0, 0, 66), 1), ("tool_flange", (0, 0, 76), 1)]+[(n, (0, -36, 0)) for n in p5]+[(n, (0, 20, 0)) for n in h5]+[(n, (0, 0, 72)) for n in f6]+[(n, (0, 0, 92)) for n in h6], (306, 150, 268, 525), (0, 0, 380), (.85, -1, .30), 238)
tag(312, 650, "B", 14, "l"); arrow(A((-16, -26, 365)), A((-16, -26, 340)))
tag(568, 610, "2× M2×6", 9, "r", A(ctr(h6[1])+[0, 0, 93])); tag(568, 470, "2× M2×12 + nut", 9, "r", A(ctr(f6[1])+[0, 0, 74])); tag(312, 215, "bush, M3×12", 9, "l", A((0, -52, z5))); tag(568, 250, "2× M2×6", 9, "r", A(ctr(h5[0])+[0, 22, 0]))
para(44, 300, ["*A", "Screw the wrist bracket to the J4 horn.", "Drive straight down past the open side.", "Then slide the J5 servo in.", "", "*B", "Slide the tool bracket over J5.", "Add the bush, M3×12 and horn screws.", "Drop in J6 from above, then the flange."], 9.6, 15.5)
para(48, 104, ["Leave a loose loop of lead at every joint. Extend leads with male-female Dupont wires.", "Turn each joint gently by hand through its full range. Nothing may rub or pull."], 10, 17)
end()

# ------------------------------------------------------------- 12 gripper
step(8, "Gripper")
GX, GZ = MAN["grip"]["x"], MAN["grip"]["z"]; gs = screws("M2x8", "link6"); g4 = screws("M2x4", "link6"); g3 = screws("M3x12", "link6")
FR = (.42, 1, .42)
A = Art([("tool_bracket", O), ("J6_MS18", O), ("J6_MS18_horn", O), ("tool_flange", O), ("gripper_palm", (0, 0, 24), 1), ("GRIP_MS18", (0, -44, 24), 1)]+[(n, (0, 0, 46)) for n in ptr]+[(n, (0, 20, 24)) for n in gs], (40, 385, 300, 295), (0, -8, 383), FR, 128)
tag(46, 655, "A", 14, "l"); arrow(A((-20, 4, 398)), A((-20, 4, 378)))
tag(334, 655, "4× M2×6", 9.5, "r", A(ctr(ptr[2])+[0, 0, 48])); tag(334, 440, "2× M2×8, nuts behind", 9.5, "r", A(ctr(gs[0])+[0, 22, 24])); tag(46, 560, "MS18", 9.5, "l", A((8, -56, GZ+28)))
para(352, 640, ["*A", "Screw the palm to the tool flange first.", "The insert in the palm faces you.", "Push the servo in from behind.", "The shaft ends up opposite the insert.", "Fit 2 screws with nuts on the back.", "", "Center the servo: plug it into the J6 pin", "and run  serial_bridge.py PORT center", "", "Fit the double-arm horn upright,", "in line with the finger. Add its screw."], 9.4, 15.5)
A = Art([("tool_flange", O), ("gripper_palm", O), ("GRIP_MS18", O), ("GRIP_MS18_horn", O), ("gripper_finger_drive", (0, 36, 0), 1), ("gripper_finger_idler", (0, 36, 0), 1), ("gripper_bush", (0, 58, 0), 1)]+[(n, (0, 74, 0)) for n in g3]+[(n, (0, 58, 0)) for n in g4]+[(n, O) for n in ptr+gs], (240, 60, 332, 320), (0, 24, 396), (.62, 1, .42), 120)
tag(250, 350, "B", 14, "l"); tag(566, 350, "drive finger", 9.5, "r", A((-GX+4, 40, GZ+34))); tag(566, 72, "2× M2×4 into the horn", 9.5, "r", A(ctr(g4[0])+[0, 60, 0])); tag(250, 300, "idler finger", 9.5, "l", A((GX, 40, GZ+22))); tag(250, 72, "bush, then M3×12", 9.5, "l", A(ctr(g3[0])+[0, 76, 0]))
para(44, 330, ["*B", "Hold both fingers with the tips together", "and the teeth meshed.", "Push them on as a pair.", "The horn drops into the slot in the", "drive finger.", "Tighten the bush: the idler finger", "must still swing freely.", "", "*Move the jaws by hand:", "tips touch when closed,", "about 50 mm apart when open."], 9.4, 15.5)
end()

# -------------------------------------------------------------- 13 wiring
step(9, "Wiring")
def blk(x, y, w, h, l, fill=1):
    box(x, y, w, h, 6, 1.4, fill)
    for i, (s_, z_, b_) in enumerate(l): T(x+w/2, y+h-13-i*12, s_, z_, b_, "c")
def wire(pts, w=2.2, g=0, dash=None):
    c.setLineWidth(w); c.setStrokeGray(g); c.setDash(*dash) if dash else c.setDash(); k = c.beginPath(); k.moveTo(*pts[0]); [k.lineTo(*p) for p in pts[1:]]; c.drawPath(k); c.setDash()
def dot(x, y, g=0): c.setFillGray(g); c.setStrokeGray(g); c.circle(x, y, 3, fill=1)
GN = .55
blk(40, 588, 112, 54, [("Battery pack", 10, True), ("3S, 9-12.6 V, 5 A", 8.4, False), ("DC barrel lead", 8.4, False)]); blk(186, 606, 74, 36, [("5 A fuse", 10, True), ("at battery +", 8, False)])
wire([(152, 624), (186, 624)])
col = [("J1", "5.8 V"), ("J2", "5.8 V"), ("J3", "5.8 V"), ("J4-J6", "5.2 V"), ("gripper", "5.2 V")]
wire([(260, 624), (566, 624), (566, 570), (62, 570)]); wire([(152, 598), (556, 598), (556, 556), (62, 556)], g=GN)
T(300, 630, "+ 12 V", 8.6, True); T(300, 604, "GND", 8.6, True, col=.35); T(536, 610, "one 1:5 lever connector each", 7.8, a="r")
for i, (j, v) in enumerate(col):
    x = 44+i*107; xp, xg = x+15, x+77; m_ = (xp+xg)/2
    wire([(xp, 570), (xp, 520)]); dot(xp, 570); wire([(xg, 556), (xg, 520)], g=GN); dot(xg, 556, GN)
    blk(x, 474, 92, 46, [("LM2596", 10.5, True), (f"set to {v}", 9.5, True)])
    wire([(xp, 474), (xp, 372)]); wire([(xg, 474), (xg, 372)], g=GN)
    wire([(xp, 436), (m_-6, 436)], 1.4); wire([(m_+7, 436), (xg, 436)], 1.4, GN); c.setLineWidth(2.4); c.setStrokeGray(0); c.line(m_-5, 427, m_-5, 445); a_ = c.beginPath(); a_.arc(m_+3, 425, m_+21, 447, 130, 100); c.drawPath(a_)
    dot(xp, 436); dot(xg, 436, GN); T(m_+2, 450, "1000 µF", 7.6, True, "c"); T(m_-13, 440, "+", 9, True, "c")
    blk(x, 326, 92, 46, [("MG996R" if i < 3 else ("3× MS18" if i == 3 else "MS18"), 10.5, True), (j, 10.5, True)])
blk(40, 176, 392, 70, [("", 6, False), ("ESP32 DevKit V1", 12, True), ("powered by USB from the laptop only", 8.6, False)])
pins = [("GPIO13", 0), ("GPIO25", 1), ("GPIO26", 2)]
for n_, i in pins:
    x = 44+i*107+46; wire([(x, 326), (x, 246)], 1.6, 0, (3, 2)); T(x-5, 252, n_, 8.4, True, "r")
wire([(411, 326), (411, 246)], 1.6, 0, (3, 2)); T(406, 252, "27 / 32 / 33", 8.4, True, "r"); wire([(500, 326), (500, 232), (432, 232)], 1.6, 0, (3, 2)); T(494, 238, "GPIO19", 8.4, True, "r")
wire([(546, 326), (546, 208), (432, 208)], g=GN); T(541, 214, "GND to ESP32 GND", 8.4, True, "r", .3)
blk(462, 146, 110, 40, [("E-stop button", 9.6, True), ("GPIO4 to GND", 8.6, False)]); wire([(462, 176), (432, 190)], 1.6, 0, (3, 2))
T(40, 158, "Solid black = +      grey = GND      dashed = signal", 8.6, True)
para(40, 138, ["*1. Set every LM2596 with the multimeter BEFORE a servo is connected.", "2. Capacitor stripe goes to GND. Wrong way round, it can burst.", "3. The gripper has its own LM2596, because a servo that is squeezing draws a lot of current. It uses all 5 boards.", "    The current firmware drives J1-J6 only. GPIO19 is reserved for the gripper until it is added.",
  "4. Dupont wire is thin. Use two in parallel and keep the power runs under 15 cm, or use thicker wire if you have it.", "5. If the LM2596 boards have bare pads, they need soldered leads."], 8.7, 14.5)
end()

# ------------------------------------------------------------- 13 power-up
step(10, "First power-up")
Art([(n, O) for n in ALL], (392, 330, 180, 340), (0, 0, 214), (.75, -1, .3), 460)
rows = [("1", "Flash", ["Open firmware/esp32_micro6 in the Arduino IDE.", "Board: DOIT ESP32 DEVKIT V1. Upload."]),
 ("2", "Clamp and lift", ["Clamp the base. Hold the arm straight up.", "The first pulse makes the servos jump to centre."]),
 ("3", "Test the E-stop", ["Battery in. Run:  serial_bridge.py PORT home", "Press the button. The arm must go limp."]),
 ("4", "Calibrate", ["Run:  serial_bridge.py PORT calibrate", "Set 0°, scale and end stops for each joint.", "Some MG996R servos only turn about 120°."]),
 ("5", "Move", ["Run:  serial_bridge.py PORT demo", "The six joints visit four points. The jaws do not move yet."]),
 ("6", "Train and run (later)", ["python rl/train.py --algo ppo --steps 3000000 --envs 8", "python rl/eval.py runs/NAME/policy.zip", "Real arm: add  --port PORT"])]
y = PH-122
for n, t, l in rows:
    c.setFillGray(0); c.circle(56, y-6, 13, fill=1); T(56, y-10.5, n, 13, True, "c", 1); T(80, y-2, t, 13, True); y = para(80, y-19, l, 9.6, 14.5)-20
box(40, 78, 532, 92, 10, 2.4); T(56, 146, "Stop and check if", 13, True)
para(56, 128, ["•  a servo buzzes at rest for more than a few seconds: re-centre its horn or widen the end stop", "•  a servo or LM2596 is too hot to touch: relax the arm and let it cool", "•  the ESP32 resets when the arm moves: check the shared GND and the capacitors"], 9.6, 16)
end()
c.save(); print("pages", page[0])
