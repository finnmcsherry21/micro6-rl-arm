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
            sc.add(f, None, off if isinstance(off, np.ndarray) else trans(off), shade=NEW if len(it) > 2 and it[2] else ((.86, .87, .89) if n in V and V[n]["kind"] in ("servo", "micro", "steel") else (1, 1, 1)))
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
T(40, 48, "Also: 5 A blade fuse + holder, 5× 1000 µF capacitor, tactile button, lever connectors, Dupont wires, breadboard, tape.", 8.6)
end()

# ----------------------------------------------------------------- 4 coupon
step(1, "Print the coupon first")
T(92, PH-88, "Open plate 2, keep the three coupon parts, delete the rest, print. About 1 hour.", 10.5)
Art([("coupon_bearing_ring", (0, 0, 0)), ("coupon_hub_plug", (17, 17, 0)), ("coupon_insert_and_servo", (92, 15, 0))], (40, 430, 532, 240), (92, 32, 0), (.25, -1, 1.25), 104)
box(40, 212, 256, 200); box(316, 212, 256, 200)
T(54, 388, "Bearing ring and plug", 13, True)
para(54, 366, ["Drop the 6007 bearing into the ring.", "It stops at the step that fits:", "62.3 (top) / 62.2 / 62.1 / 62.0 mm.", "", "Slide the plug into the bearing bore:", "34.7 (top) / 34.8 / 34.9 / 35.0 mm.", "", "*CAD uses 62.1 and 34.9."], 10, 17)
T(330, 388, "Insert and servo block", 13, True)
para(330, 366, ["M3 insert holes: 4.1 / 4.2 / 4.3 mm.", "M2 insert holes: 3.1 / 3.2 / 3.3 mm.", "Pick the one that goes in straight", "with no bulge. *".replace("*", ""), "", "Both servo bodies must pass their", "window without force.", "*CAD uses 4.2 and 3.2."], 10, 17)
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

# ---------------------------------------------------------- 13-15 wires
RED, BRN, ORG, BLK, GRY = (.86, .10, .10), (.47, .28, .13), (.97, .60, .03), (0, 0, 0), (.55, .57, .60)
def cw(pts, col, w=2.6, halo=True):
    """Coloured wire with a white edge, so crossings read as 'passes over'."""
    for g, ww in (((1, 1, 1), w+3.2), (col, w)) if halo else ((col, w),):
        c.setStrokeColorRGB(*g); c.setLineWidth(ww); c.setLineJoin(1); c.setLineCap(0 if g == (1, 1, 1) else 1); k = c.beginPath(); k.moveTo(*pts[0]); [k.lineTo(*p) for p in pts[1:]]; c.drawPath(k)
    c.setLineJoin(0); c.setLineCap(0); c.setStrokeGray(0)
def bez(a, b, dx1, dx2, n=40):
    a, b = np.array(a, float), np.array(b, float); p, q = a+[dx1, 0], b+[dx2, 0]; t = np.linspace(0, 1, n)[:, None]
    return (1-t)**3*a+3*t*(1-t)**2*p+3*t*t*(1-t)*q+t**3*b
def cdot(x, y, col): c.setFillColorRGB(*col); c.setStrokeGray(1); c.setLineWidth(.8); c.circle(x, y, 3.6, fill=1)
def num(x, y, n, r_=8): c.setFillGray(0); c.circle(x, y, r_, fill=1, stroke=0); T(x, y-r_*.42, str(n), r_*1.25, True, "c", 1)

# the harness on the arm: tie points (link, xyz in the zero pose), spare length and exit direction between them
TIE = [("link6", (-16, -27, 382)), ("link5", (-12, -26, 343)), ("link4", (-13, -21, 294)), ("link3", (-14, -27, 252)), ("link2", (-14, -22, 184)), ("link1", (-14, -21, 80)), ("base_link", (-68, 0, 9))]
SPARE = [40, 40, 40, 40, 40, 150]
LEADS = [("link6", (-13, -27, 386), 0), ("link5", (-6, -16, 338), 1), ("link4", (-11, -16, 303), 2), ("link3", (-6, -20, 250), 3), ("link2", (-11, -16, 196), 4), ("link1", (-11, -16, 86), 5)]
def tf(M, l, p): return (M[l]@np.array([*p, 1.]))[:3]
def span3(M, i, L=None):
    """3D curve between ties i and i+1 that leaves both links to the rear; bulge solved for length L."""
    a, b = tf(M, *TIE[i]), tf(M, *TIE[i+1]); ua = M[TIE[i][0]][:3, :3]@[-1, 0, -.25]; ub = M[TIE[i+1][0]][:3, :3]@([-1, 0, .25] if i < 5 else [-.55, 0, 1.])
    t = np.linspace(0, 1, 60)[:, None]; f = lambda g: (1-t)**3*a+3*t*(1-t)**2*(a+ua*g)+3*t*t*(1-t)*(b+ub*g)+t**3*b
    ln = lambda P_: np.linalg.norm(np.diff(P_, axis=0), axis=1).sum()
    L = L or np.linalg.norm(a-b)+SPARE[i]; lo, hi = 0, 260
    for _ in range(40): m = (lo+hi)/2; lo, hi = (m, hi) if ln(f(m)) < L else (lo, m)
    return f(lo), L
Z0 = fk([0]*6); LEN = [span3(Z0, i)[1] for i in range(6)]
def ribbon(P, w=1.7, gap=2.2):
    P = np.array(P); d = np.gradient(P, axis=0); d /= np.linalg.norm(d, axis=1)[:, None]+1e-9; n = np.c_[-d[:, 1], d[:, 0]]
    c.setLineCap(1); cw(P, (1, 1, 1), 3*gap+1.6, False)
    for k, col in ((-1, BRN), (0, RED), (1, ORG)): cw(P+n*gap*k, col, w, False)
def harness(A, M, w=1.7, gap=2.2, band=True):
    for i in range(6): ribbon([A(p) for p in span3(M, i, LEN[i])[0]], w, gap)
    for l, p, i in LEADS:
        a, b = np.array(A(tf(M, l, p))), np.array(A(tf(M, *TIE[i])))
        if np.linalg.norm(a-b) > 6: ribbon(np.linspace(a, b, 8), w*.8, gap*.8)
    if band:
        for l, p in TIE:
            x, y = A(tf(M, l, p)); c.setFillGray(0); c.setStrokeGray(1); c.setLineWidth(.8); c.roundRect(x-gap*2.4, y-gap*1.3, gap*4.8, gap*2.6, 1.5, fill=1)

step(9, "Route the wires down the arm")
T(92, PH-88, "Seen from behind. All leads run down the back of the arm, on the bush side.", 10.5)
A = Art([(n, O) for n in ALL], (40, 92, 350, 590), (-24, 0, 205), (-.62, -1, .16), 470); harness(A, Z0)
# J1 lead leaves through the rear slot and runs on to the desk with the rest
ribbon([A(p) for p in ((-47, 0, 9), (-56, 0, 9), (-68, 0, 9))], 1.5, 1.9); ribbon([A(p) for p in ((-68, 0, 9), (-84, 0, 4), (-104, 0, 1), (-124, 4, 1))])
x, y = A((-68, 0, 9)); c.setFillGray(0); c.setStrokeGray(1); c.roundRect(x-6, y-4, 12, 8, 1.5, fill=1)
for i in range(6):
    p = A(span3(Z0, i, LEN[i])[0][30 if i < 5 else 26]); tag(42, p[1]-3+(26 if i == 5 else 0), f"J{6-i} loop: {SPARE[i]} mm spare", 9, "l", p)
tag(190, 100, "J1 lead: out of the rear slot", 9, "l", A((-50, 0, 9))); tag(42, 100, "to the LM2596 boards", 9, "l", A((-116, 3, 1)))
tag(388, A((0, 0, 398))[1], "gripper lead", 9, "r", A((-13, -27, 388)))
box(402, 470, 170, 212, 9, 1); T(412, 664, "Bend test", 12, True)
M = fk([0, 45, 60, 0, 55, 0]); A2 = Art([(n, M[V[n]["link"]]) for n in ALL], (406, 500, 162, 158), (38, 0, 190), (-.30, -1, .16), 385); harness(A2, M, 1.0, 1.25)
T(412, 486, "Bend every joint by hand.", 8.8); T(412, 475, "No loop may pull tight.", 8.8, True)
box(402, 316, 170, 142, 9, 1); T(412, 440, "Tie points", 12, True)
c.setFillGray(0); c.roundRect(412, 417, 16, 8, 2, fill=1); T(434, 417, "Black band = tie here (7)", 8.8, True)
para(412, 400, ["Zip tie or electrical tape,", "around the wires and the part.", "Snug, not crushing.", "Never tie across a joint.", "Keep wires off gears and horns."], 8.8, 14.5)
box(402, 92, 170, 212, 9, 1); T(412, 286, "Make a lead longer", 12, True)
def plug(x, y, male=False):
    c.setLineWidth(1.3); c.setStrokeGray(0); c.setFillGray(.25 if not male else 1); c.rect(x, y-12, 20, 24, fill=1)
for k, col in ((1, ORG), (0, RED), (-1, BRN)):
    yy = 246+k*7; cw([(412, yy), (446, yy)], col, 2.4, False); cw([(500, yy), (562, yy)], col, 2.4, False); c.setLineWidth(1.6); c.setStrokeGray(.45); c.line(468, yy, 480, yy)
plug(446, 246); plug(480, 246, True)
T(412, 266, "servo", 8.6, True); T(562, 266, "Dupont wires", 8.6, True, "r")
para(412, 218, ["Orange = signal", "Red = +", "Brown = GND", "MS18: check the colours first.", "Same colour to same colour.", "Tape every joint.", "Fit them before you tie the wires."], 8.8, 14.5)
T(40, 70, "The arm wires cannot pass through the bearing. They hang outside in the big J1 loop,", 8.8, True)
T(40, 57, "so the base can turn 90° each way.", 8.8, True)
T(40, 43, "Label both ends of every lead (J1 to J6, G) before you route it.", 8.8)
end()

# ---------------------------------------------------------------- 14 power
def legend(y):
    x = 40
    for col, s_ in ((RED, "red = +"), (BLK, "black = GND"), (BRN, "brown = GND (servo)"), (ORG, "orange = signal")):
        cw([(x, y+3), (x+20, y+3)], col, 3.4, False); T(x+26, y, s_, 8.8, True); x += 42+pdfmetrics.stringWidth(s_, "B", 8.8)
def lever(xs, y, h=20, col=None):
    """Lever connector: one orange lever per wire."""
    x0, x1 = min(xs)-7, max(xs)+7; c.setLineWidth(1.3); c.setStrokeGray(0); c.setFillGray(.94); c.roundRect(x0, y, x1-x0, h, 3, fill=1)
    for x in xs: c.setFillColorRGB(1, .72, .35); c.rect(x-4, y+h*.28, 8, h*.44, fill=1)
step(10, "Power wires")
T(134, PH-88, "Battery unplugged. Set each board's voltage before you connect a servo.", 10.5)
box(40, 634, 96, 44, 5, 1.6, 1); c.setLineWidth(1); [c.line(40+k*32, 634, 40+k*32, 678) for k in (1, 2)]
T(88, 684, "Battery 9-12.6 V", 8.8, True, "c")
cw([(136, 666), (166, 666)], RED); cw([(136, 646), (166, 646)], BLK)
c.setFillGray(.25); c.setStrokeGray(0); c.roundRect(166, 640, 28, 32, 4, fill=1); c.setFillGray(.75); c.rect(194, 650, 12, 12, fill=1); c.setFillGray(1); c.roundRect(208, 640, 28, 32, 4, fill=1); T(201, 684, "DC5521 plug + jack", 8.8, True, "c")
RX = [62+i*107 for i in range(5)]; GX_ = [x+58 for x in RX]
cw([(236, 666), (296, 666)], RED); c.setFillGray(1); c.setStrokeGray(0); c.setLineWidth(1.4); c.roundRect(296, 655, 62, 22, 9, fill=1); c.setFillColorRGB(.86, .70, .48); c.rect(312, 658, 30, 16, fill=1); T(327, 663, "5 A", 9, True, "c"); T(327, 684, "inline fuse, on red", 8.8, True, "c")
cw([(236, 646), (598, 646), (598, 561), (GX_[4]+7, 561)], BLK)
cw([(358, 666), (584, 666), (584, 604), (RX[4]+7, 604)], RED)
lever(RX, 594); T(40, 621, "Two 1:5 lever connectors, drawn wide. Top = +, bottom = GND.", 8.4, True); T(RX[0]+53, 600, "+", 12, True, "c")
lever(GX_, 551); T(GX_[0]+24, 557.5, "GND", 8.4, True, "c")
VOLT = ["6.0 V", "6.0 V", "6.0 V", "5.2 V", "5.2 V"]; NAME = ["J1", "J2", "J3", "J4 J5", "J6 Gripper"]
for i in range(5):
    r_, g_ = RX[i], GX_[i]; m = (r_+g_)/2; x0 = r_-18
    cw([(r_, 594), (r_, 530)], RED); cw([(g_, 551), (g_, 530)], BLK)
    # board
    c.setLineWidth(1.5); c.setStrokeGray(0); c.setFillGray(1); c.roundRect(x0, 424, 94, 106, 4, fill=1)
    for x, y, s_ in ((r_, 522, "IN+"), (g_, 522, "IN−"), (r_, 432, "OUT+"), (g_, 432, "OUT−")):
        c.setFillGray(.8); c.circle(x, y, 4, fill=1); T(x, y-14 if y > 500 else y+8, s_, 7.4, True, "c")
    c.setFillGray(1); c.setStrokeGray(0); c.setLineWidth(1.2); c.roundRect(m-13, 456, 26, 26, 5, fill=1); c.circle(m, 469, 8); c.rect(m+18, 463, 22, 12, fill=1); c.circle(m+23, 469, 3.4); c.line(m+20.6, 469, m+25.4, 469)
    T(x0+5, 465, "LM", 7, True); T(x0+5, 457, "2596", 7, True)
    c.setFillGray(0); c.roundRect(m-24, 486, 48, 17, 4, fill=1); T(m, 490.5, VOLT[i], 11.5, True, "c", 1)
    # outputs
    yb = 316; ye = yb+(30 if i == 4 else 20); cw([(r_, 428), (r_, ye)], RED); cw([(g_, 428), (g_, ye)], BLK)
    # capacitor with stripe on the GND side
    c.setLineWidth(1.4); c.setStrokeGray(.35); c.line(m-6, 374, m-6, 364); c.line(m-6, 364, r_, 364); c.line(m+6, 374, m+6, 364); c.line(m+6, 364, g_, 364)
    c.setStrokeGray(0); c.setFillGray(1); c.roundRect(m-13, 374, 26, 36, 3, fill=1); c.setFillGray(.35); c.rect(m+3, 374, 7.5, 36, fill=1, stroke=0); T(m+6.8, 389, "−", 9, True, "c", 1); T(m-6, 388, "+", 10, True, "c"); T(m, 353, "1000 µF", 7.4, True, "c"); T(m, 302, "1:2" if i < 3 else "1:4" if i == 3 else "1:1", 7.6, True, "c")
    cdot(r_, 364, RED); cdot(g_, 364, BLK)
    # connectors and servos
    wr = i == 3
    if wr:
        rs_, gs_ = [r_-11, r_], [g_-11, g_]; lever(rs_+[r_+11, r_+22], yb); lever(gs_+[g_+11, g_+22], yb)
    elif i == 4:                                   # two wires leave each OUT pad, one 1:1 connector per wire
        rs_, gs_ = [r_-9, r_+9], [g_-9, g_+9]
        for x, col in ((rs_, RED), (gs_, BLK)): cw([(x[0], yb+20), (x[0], yb+30), (x[1], yb+30), (x[1], yb+20)], col)
        for x in rs_+gs_: lever([x], yb)
    else: rs_, gs_ = [r_], [g_]; lever(rs_, yb); lever(gs_, yb)
    for x in rs_: cw([(x, yb), (x, 268)], RED)
    for x in gs_: cw([(x, yb), (x, 268)], BRN)
    box(x0, 226, 94, 42, 5, 1.6, .93); T(m, 249, NAME[i], 12, True, "c"); T(m, 234, ("MG996R" if i < 3 else "2× MS18"), 9, a="c")
xg = GX_[3]+22; cw([(xg, 316), (xg, 206), (330, 206)], BLK); tag(330, 202, "to ESP32 GND (step 11)", 9, "r")
legend(182)
box(40, 46, 336, 124, 9, 1.8)
para(52, 154, ["*1. Set 6.0 V and 5.2 V with the multimeter, no servo connected.", "2. Capacitor: 1000 µF. Grey stripe to OUT−. Backwards, it can burst.", "    Fix its legs at the board's OUT pads or terminals.", "3. Check + and − at the jack with the multimeter.", "4. Lever connectors: 1:2 for J1 to J3, 1:4 for J4 and J5, 1:1 for J6 and gripper.",
  "5. Dupont wire is thin: double it for power, keep it under 15 cm.", "6. Boards with bare pads need solder. Never use the mains cord."], 7.9, 15)
box(388, 46, 184, 124, 9, 1); T(398, 153, "Only 4 boards?", 11, True)
para(398, 136, ["Leave the gripper off, or put all", "four MS18s on one 5.2 V board.", "If they jam together they pull 5.8 A,", "twice what the board can give, and", "the wrist can reset. Five boards is", "the safer setup."], 8.2, 14.5)
end()

# --------------------------------------------------------------- 15 signal
step(11, "Signal wires, E-stop and USB")
T(134, PH-88, "Find each pin by the name printed on the board. The order can differ.", 10.5)
PL = ["EN", "VP", "VN", "D34", "D35", "D32", "D33", "D25", "D26", "D27", "D14", "D12", "D13", "GND", "VIN"]; PR = ["D23", "D22", "TX0", "RX0", "D21", "D19", "D18", "D5", "TX2", "RX2", "D4", "D2", "D15", "GND", "3V3"]
ex0, ex1, ey1, pt = 262, 372, 640, 21.; py = lambda k: ey1-26-k*pt; bot = py(14)-22
c.setLineWidth(1.8); c.setStrokeGray(0); c.setFillGray(1); c.roundRect(ex0, bot, ex1-ex0, ey1-bot, 7, fill=1)
c.setFillGray(.88); c.rect(ex0+34, py(4)-4, 42, 84, fill=1); T(317, py(2)-4, "ESP32", 10, True, "c"); T(317, py(2)-17, "DevKit", 8, a="c")
c.setFillGray(.8); c.roundRect(302, bot-7, 30, 18, 4, fill=1); T(317, bot+17, "USB-C", 7.6, True, "c")
USE = {"D32", "D33", "D25", "D26", "D27", "D13", "D19", "D4"}
for k in range(15):
    for s_, x, a_ in ((PL[k], ex0+7, "l"), (PR[k], ex1-7, "r")):
        on = s_ in USE or (s_ == "GND"); xx = x+(9 if a_ == "l" else -9); c.setStrokeGray(0); c.setLineWidth(1); c.setFillGray(0 if on else .85); c.circle(x, py(k), 3.6 if on else 2.6, fill=1); T(xx, py(k)-3, s_, 8.4 if on else 6.6, on, a_, 0 if on else .5)
def servo(x, y, n, kind, side):
    box(x, y-15, 76, 30, 4, 1.4, .93); T(x+38, y+2, n, 11, True, "c"); T(x+38, y-10, kind, 7.6, a="c")
    p = x+76 if side == "l" else x; d = 1 if side == "l" else -1
    for k, col in ((-6, RED), (-12, BRN)): cw([(p, y+k+3), (p+16*d, y+k+3)], col, 2.2, False); c.setFillColorRGB(*col); c.circle(p+16*d, y+k+3, 2.4, fill=1, stroke=0)
    return p, y+7
SV = [("J5", "MS18", "D32"), ("J6", "MS18", "D33"), ("J2", "MG996R", "D25"), ("J3", "MG996R", "D26"), ("J4", "MS18", "D27"), ("J1", "MG996R", "D13")]
for i, (n, kd, pin) in enumerate(SV):
    y = 604-i*49; p = servo(40, y, n, kd, "l"); q = (ex0+3, py(PL.index(pin))); cw(bez(p, q, 118, -56), ORG, 2.8); tag(140, p[1]-2.7, "GPIO"+pin[1:], 7.6, "l")
yg = 304; lever([52, 64, 76, 88, 100], yg-12); T(40, yg+14, "GND of the J4-J5 board (1:4)", 8, True); cw(bez((107, yg-2), (ex0+3, py(13)), 80, -60), BLK, 2.8); tag(118, yg-30, "shared GND: required", 7.6, "l")
p = servo(496, 545, "Gripper", "MS18", "r"); cw(bez(p, (ex1-3, py(5)), -50, 45), ORG, 2.8); tag(476, 566, "GPIO19", 7.6, "r"); T(572, 515, "Reserved. The firmware does", 7.8, a="r"); T(572, 504, "not drive the gripper yet.", 7.8, a="r")
bx, by = 522, 372; c.setLineWidth(1.6); c.setStrokeGray(0); c.setFillGray(1); c.rect(bx-22, by-22, 44, 44, fill=1); c.setFillColorRGB(*RED); c.circle(bx, by, 13, fill=1)
c.setLineWidth(3); c.setStrokeGray(.45); [c.line(bx+sx*22, by+sy*13, bx+sx*31, by+sy*13) for sx in (-1, 1) for sy in (-1, 1)]; c.setStrokeGray(0)
T(bx, by+30, "E-stop button", 9.4, True, "c")
cw(bez((bx-31, by+13), (ex1-3, py(10)), -50, 45), ORG, 2.8); tag(462, by+31, "GPIO4", 7.6, "r")
cw([(bx+31, by-13), (bx+42, by-13), (bx+42, by-46), (430, by-46), (430, py(13)), (ex1-3, py(13))], BLK, 2.8); tag(520, by-49, "GND", 7.6, "c")
T(572, by-70, "Use two legs that are diagonal", 7.8, a="r"); T(572, by-81, "from each other.", 7.8, a="r")
# laptop
cw([(317, bot-7), (317, 236), (391, 236)], GRY, 4.2); c.setLineWidth(1.6); c.setStrokeGray(0); c.setFillGray(1); c.roundRect(392, 226, 82, 52, 4, fill=1); c.setFillGray(.9); c.rect(398, 232, 70, 40, fill=1); c.setFillGray(1); k = c.beginPath(); k.moveTo(392, 226); k.lineTo(474, 226); k.lineTo(488, 212); k.lineTo(378, 212); k.close(); c.drawPath(k, fill=1); T(433, 248, "laptop", 10, True, "c"); T(306, 232, "USB-A to USB-C", 8.4, True, "r")
legend(186)
box(40, 46, 532, 128, 9, 1.8)
para(54, 156, ["*1. Only orange wires and GND go to the ESP32. Never connect a red servo wire to it.", "2. The short red and brown ends here go to the LM2596 boards (step 10).", "3. Without the shared GND the servos twitch or do nothing. One black wire is enough: all boards share GND.",
  "4. The ESP32 gets its power from USB only. Leave VIN and 3V3 empty.", "5. The E-stop stops the servo pulses, not the power. Unplug the battery to cut power.", "*6. Before the battery goes in: check every board for a short between + and GND."], 8.7, 17)
end()

# ------------------------------------------------------------- 16 power-up
step(12, "First power-up")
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
