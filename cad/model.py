"""Micro6-RL parametric CAD (CadQuery). Units: mm. Zero pose = arm straight up.

Every solid is modelled in its ZERO-POSE WORLD position, so the assembly needs no mates.
World: Z up, X forward, Y = pitch axes. The J1/J4/J6 roll axes all lie on x = y = 0.
"""
import cadquery as cq
from math import cos, sin, radians, sqrt

# ---------------------------------------------------------------- kinematics
Z_J1 = 71.0                 # turntable top face (J1 frame origin)
Z_J2 = 115.0                # shoulder axis height
L_UPPER = 110.0             # J2 -> J3
L_FORE = 95.0               # J3 -> J5
D_J4 = 55.0                 # J3 -> J4 horn face (J4 frame origin)
D_J6 = 48.0                 # J5 -> J6 horn face (J6 frame origin)
T_FLANGE = 5.0              # J6 -> tool face
GRASP = 49.0                # tool face -> grip point (middle of the finger pads)
Z_J3 = Z_J2 + L_UPPER
Z_J4 = Z_J3 + D_J4
Z_J5 = Z_J3 + L_FORE
Z_J6 = Z_J5 + D_J6
Z_TOOL = Z_J6 + T_FLANGE
Z_TIP = Z_TOOL + GRASP

# ------------------------------------------------------- MG996R servo (nominal)
MG = dict(L=40.7, W=19.7, H=37.0, off=10.17, fl_L=54.0, fl_z=27.0, fl_t=2.5,
          hx=24.75, hy=5.0, horn=44.5)
# -------------------------------------------------- MS18 / SG90 servo (nominal)
MS = dict(L=22.5, W=11.8, H=22.7, off=5.35, fl_L=32.2, fl_z=15.9, fl_t=2.5,
          hx=13.75, horn=31.0)

# --------------------------------------------------------------------- fits
FIT = dict(
    brg_od=62.1, brg_id=34.9,     # 6007 seat bore / hub OD  -> verify on coupon
    m3_ins=4.2, m2_ins=3.2,       # heat-set holes at the insert OD; tune with XY compensation in the slicer
    pocket=0.25,                  # servo body clearance per end
    move=0.4,                     # axial gap between moving links
    pivot=0.4,                    # diametral running clearance on idler bushes
    m2=2.4, m3=3.4, m4=4.4)

HW = 12.0     # half width (X) of the MG996R links
HWM = 11.0    # half width of the wrist bracket
HWT = 10.0    # half width of the tool bracket
Y_MG = -19.6  # world y of the MG996R case bottom at J2/J3
Y_MS = -19.4  # world y of the MS18 case bottom at J5


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))


def cyl(r, z0, z1, x=0, y=0):
    return cq.Workplane("XY").circle(r).extrude(z1-z0).translate((x, y, z0))


def cyl_y(r, y0, y1, x=0, z=0):
    return cq.Workplane("XZ").circle(r).extrude(-(y1-y0)).translate((x, y0, z))


def tear_y(r, y0, y1, z):
    """Teardrop bore along Y, tip toward +X (print-up for the flat-printed links)."""
    c = cyl_y(r, y0, y1, 0, z)
    k = r / sqrt(2)
    flat = r * 1.12           # flat-top teardrop: short bridge, no weak point
    w = r*sqrt(2) - flat
    t = (cq.Workplane("XZ").polyline([(k, -k), (flat, -w), (flat, w), (k, k)]).close()
         .extrude(-(y1-y0)).translate((0, y0, z)))
    return c.union(t)


def tear_z(r, z0, z1, x=0, y=0):
    """Teardrop bore along Z, tip toward +X."""
    k = r / sqrt(2); flat = r*1.12; w = r*sqrt(2)-flat
    t = (cq.Workplane("XY").polyline([(k, -k), (flat, -w), (flat, w), (k, k)]).close()
         .extrude(z1-z0).translate((x, y, z0)))
    return cyl(r, z0, z1, x, y).union(t)


def slot_y(w, r0, r1, y0, y1, z, direction):
    """Slot through a Y-normal plate, running radially (dx,dz) from the joint axis."""
    dx, dz = direction
    s = cyl_y(w/2, y0, y1, dx*r0, z+dz*r0).union(cyl_y(w/2, y0, y1, dx*r1, z+dz*r1))
    if dx:
        b = box(min(dx*r0, dx*r1), max(dx*r0, dx*r1), y0, y1, z-w/2, z+w/2)
    else:
        b = box(-w/2, w/2, y0, y1, z+min(dz*r0, dz*r1), z+max(dz*r0, dz*r1))
    return s.union(b)


def slot_z(w, r0, r1, z0, z1, direction):
    dx, dy = direction
    s = cyl(w/2, z0, z1, dx*r0, dy*r0).union(cyl(w/2, z0, z1, dx*r1, dy*r1))
    if dx:
        b = box(min(dx*r0, dx*r1), max(dx*r0, dx*r1), -w/2, w/2, z0, z1)
    else:
        b = box(-w/2, w/2, min(dy*r0, dy*r1), max(dy*r0, dy*r1), z0, z1)
    return s.union(b)


def yz_prism(pts, hw):
    """Extrude a (y, z) polygon symmetrically in X."""
    return cq.Workplane("YZ").polyline(pts).close().extrude(2*hw).translate((-hw, 0, 0))


def bed_chamfer(wp, sel, d=0.5):
    """0.5 mm x 45 deg elephant-foot chamfer on the outer edge of the bed face."""
    solid = wp.val()
    edges = [e for f in wp.faces(sel).vals() for e in f.outerWire().Edges()]
    for dd, keep in ((d, 0), (d, 1.5), (0.8*d, 1.5), (0.6*d, 1.5)):
        try:
            out = solid.chamfer(dd, None, [e for e in edges if e.Length() > keep])
            if out.isValid() and len(out.Solids()) == 1 and out.Volume() > 0.97*solid.Volume():
                return cq.Workplane(obj=out.Solids()[0])
        except Exception:
            pass
    good = []                       # last resort: keep every edge the kernel accepts
    for e in edges:
        try:
            if solid.chamfer(d, None, good+[e]).isValid():
                good.append(e)
        except Exception:
            pass
    if good:
        print("   chamfer: %d of %d bed edges" % (len(good), len(edges)))
        return cq.Workplane(obj=solid.chamfer(d, None, good).Solids()[0])
    print("   chamfer skipped on", sel)
    return wp


# ===================================================================== servos
def mg996r():
    """Shaft +Z on the origin axis, case bottom z=0, body toward -X."""
    c = -MG["off"]
    body = (cq.Workplane("XY").box(MG["L"], MG["W"], MG["H"], centered=(True, True, False))
            .edges("|Z").fillet(1.0).translate((c, 0, 0)))
    fl = cq.Workplane("XY").box(MG["fl_L"], MG["W"], MG["fl_t"], centered=(True, True, False))
    fl = fl.faces(">Z").workplane().pushPoints(
        [(sx*MG["hx"], sy*MG["hy"]) for sx in (-1, 1) for sy in (-1, 1)]).hole(4.4)
    body = body.union(fl.translate((c, 0, MG["fl_z"])))
    body = body.union(cyl(6.5, MG["H"], 38.6))
    shaft = cyl(2.95, 38.6, 42.9)
    horn = cyl(10.0, 42.5, MG["horn"]).union(cyl(4.6, 39.2, 42.5))
    for a in range(4):
        horn = horn.cut(cyl(0.9, 42, 45, 7.5*cos(a*1.5708), 7.5*sin(a*1.5708)))
    horn = horn.cut(cyl(3.0, 39, 42.9)).cut(cyl(1.6, 39, 46))
    return body.union(shaft), horn


def ms18():
    c = -MS["off"]
    body = (cq.Workplane("XY").box(MS["L"], MS["W"], MS["H"], centered=(True, True, False))
            .edges("|Z").fillet(0.5).translate((c, 0, 0)))
    fl = cq.Workplane("XY").box(MS["fl_L"], MS["W"], MS["fl_t"], centered=(True, True, False))
    fl = fl.faces(">Z").workplane().pushPoints([(MS["hx"], 0), (-MS["hx"], 0)]).hole(2.3)
    body = body.union(fl.translate((c, 0, MS["fl_z"])))
    body = body.union(cyl(5.85, 22.7, 26.7)).union(cyl(2.7, 22.7, 26.7, -6.0, 0))
    shaft = cyl(2.3, 26.7, 29.3)
    horn = cyl(3.4, 27.0, MS["horn"])
    arm = (cq.Workplane("XY").slot2D(20.0, 4.6).extrude(1.6).translate((0, 0, MS["horn"]-1.6)))
    horn = horn.union(arm)
    for sx in (-6, 6):
        horn = horn.cut(cyl(0.8, 28, 32, sx, 0))
    horn = horn.cut(cyl(2.35, 26.9, 29.35)).cut(cyl(1.1, 27, 32))
    return body.union(shaft), horn


def to_pitch(wp, y, z):
    """Shaft +Z/body -X  ->  shaft +Y/body -Z, case bottom at world y, axis at height z."""
    return wp.rotate((0, 0, 0), (1, 1, 1), -120).translate((0, y, z))


def to_roll(wp, z):
    """Shaft stays +Z, body toward -Y."""
    return wp.rotate((0, 0, 0), (0, 0, 1), 90).translate((0, 0, z))


def bearing6007(z):
    ring = lambda ro, ri: cyl(ro, z, z+14).cut(cyl(ri, z-1, z+15))
    b = ring(31.0, 27.6).union(ring(21.2, 17.5)).union(
        cyl(27.6, z+1.2, z+12.8).cut(cyl(21.2, z, z+14)))
    return b


# ================================================================ printed parts
Z_PLATE = 6.0
Z_SERVO1 = 4.0
Z_HORN1 = Z_SERVO1 + MG["horn"]      # 48.5
Z_BRG = Z_HORN1                      # bearing bottom face
Z_SEAT_TOP = Z_BRG + 13.8            # seat is 0.2 shallower than the ring -> clamped


def base_plate():
    p = (cq.Workplane("XY").box(160, 108, Z_PLATE, centered=(True, True, False))
         .edges("|Z").fillet(12))
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = p.cut(cyl(2.25, -1, 8, sx*70, sy*44)).cut(cyl(4.2, 3.0, 8, sx*70, sy*44))
    c = -MG["off"]
    e = MG["L"]/2 + FIT["pocket"]
    for sgn in (-1, 1):
        a, b = sorted((c+sgn*e, c+sgn*28.6))
        p = p.union(box(a, b, -8.6, 8.6, Z_PLATE-1, Z_SERVO1+MG["fl_z"]))
        for y in (-MG["hy"], MG["hy"]):
            p = p.cut(cyl(FIT["m3_ins"]/2, Z_SERVO1+MG["fl_z"]-10.5, 40, c+sgn*MG["hx"], y))
        # lead tunnel at the bottom of each post (6 mm bridge)
        p = p.cut(box(a-1, b+1, -3, 3, Z_SERVO1+0.01, 14))
    p = p.cut(box(c-e, c+e, -MG["W"]/2-0.3, MG["W"]/2+0.3, Z_SERVO1, 12))
    p = p.cut(box(-80, c-e, -3, 3, Z_SERVO1, 14).intersect(box(-53, 0, -3, 3, 0, 20)))  # wire channel to the rear port
    for a in (45, 135, 225, 315):
        p = p.cut(cyl(FIT["m3_ins"]/2, 1.0, 8, 48*cos(radians(a)), 48*sin(radians(a))))
    return bed_chamfer(p, "<Z")


def base_housing():
    h = cyl(44, Z_PLATE, Z_SEAT_TOP).union(cyl(52, Z_PLATE, Z_PLATE+4))
    h = h.cut(cyl(42, 0, 33.5))
    cone = (cq.Workplane("XZ").polyline([(0, 33.5), (42, 33.5), (28, 47.5), (0, 47.5)]).close()
            .revolve(360, (0, 0, 0), (0, 1, 0)))
    h = h.cut(cone).cut(cyl(28, 44, 80)).cut(cyl(FIT["brg_od"]/2, Z_BRG, 80))
    # lead-in for the bearing
    lead = (cq.Workplane("XZ").polyline([(0, Z_SEAT_TOP-0.6), (FIT["brg_od"]/2, Z_SEAT_TOP-0.6),
            (FIT["brg_od"]/2+0.6, Z_SEAT_TOP), (0, Z_SEAT_TOP)]).close()
            .revolve(360, (0, 0, 0), (0, 1, 0)))
    h = h.cut(lead)
    for a in (45, 135, 225, 315):
        ca, sa = cos(radians(a)), sin(radians(a))
        h = h.cut(cyl(FIT["m3"]/2, 0, 20, 48*ca, 48*sa))
    for a in (0, 90, 180, 270):
        ca, sa = cos(radians(a)), sin(radians(a))
        h = h.cut(cyl(FIT["m3_ins"]/2, Z_SEAT_TOP-7, 80, 37.3*ca, 37.3*sa))
    for a in (30, 60, 90, 120, 150, 210, 240, 270, 300, 330):   # cooling slots
        h = h.cut(box(35, 60, -2.5, 2.5, 14, 29).rotate((0, 0, 0), (0, 0, 1), a))
    # rear cable port with a 45 deg roof
    port = cq.Workplane("YZ").polyline([(-7, 0), (7, 0), (7, 14), (0, 21), (-7, 14)]).close().extrude(-30).translate((-30, 0, 0))
    h = h.cut(port)
    return bed_chamfer(h, "<Z")


def bearing_retainer():
    r = cyl(44, Z_BRG+14, Z_BRG+17)      # sits on the outer ring, 0.2 mm proud of the housing
    r = r.cut(cyl(28, 0, 90))
    for a in (0, 90, 180, 270):
        r = r.cut(cyl(FIT["m3"]/2, 0, 90, 37.3*cos(radians(a)), 37.3*sin(radians(a))))
    return bed_chamfer(r, "<Z")


def hub_keeper():
    k = cyl(19.6, Z_HORN1-3, Z_HORN1).cut(cyl(11.4, 0, 90))
    for a in (45, 135, 225, 315):
        x, y = 14*cos(radians(a)), 14*sin(radians(a))
        k = k.cut(cyl(1.2, 0, 90, x, y)).cut(cyl(2.15, 0, Z_HORN1-1.4, x, y))
    return k


def turntable():
    t = (cyl(32.5, 66, Z_J1).union(cyl(20, Z_BRG+14, 66))
         .union(cyl(FIT["brg_id"]/2, Z_HORN1+0.1, Z_BRG+14)))
    t = t.faces("<Z").edges().chamfer(0.6)
    t = t.cut(cyl(4.5, 0, 90))
    for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        t = t.cut(slot_z(FIT["m2"], 5.5, 9.0, 0, 90, d))
        t = t.cut(slot_z(4.4, 5.5, 9.0, Z_HORN1+5, 90, d))
    for a in (45, 135, 225, 315):
        t = t.cut(cyl(FIT["m2_ins"]/2, 0, Z_HORN1+5.1, 14*cos(radians(a)), 14*sin(radians(a))))
    for x in (-6, 6):
        for y in (-28, 28):
            t = t.cut(cyl(FIT["m3_ins"]/2, 60, 90, x, y))
    # 0 deg witness notch on the +X rim
    t = t.cut(box(31, 34, -0.8, 0.8, 60, 90))
    return bed_chamfer(t, ">Z")


def mg_cframe(z, hw, z_bottom=None):
    """C-frame that holds an MG996R at axis height z (servo slides in from the side)."""
    yb = Y_MG
    back = yb - 5.8
    front = yb + MG["fl_z"]
    far = z - 39.2 if z_bottom is None else z_bottom
    e_far = z - (MG["L"]/2 + MG["off"]) - FIT["pocket"]
    e_near = z + (MG["L"]/2 - MG["off"]) + FIT["pocket"]
    top = z + 18.9
    f = box(-hw, hw, back, front, far, top).cut(box(-hw-1, hw+1, yb-0.3, front+1, e_far, e_near))
    # lead relief at the case bottom, both ends
    f = f.cut(box(-hw-1, hw+1, yb-0.3, yb+9, e_far-3.5, e_near+1.8))
    # knock the free corners off so the clevis clears them
    f = f.intersect(cq.Workplane("XZ").polyline(
        [(-hw, far-1), (hw, far-1), (hw, top-4), (hw-4, top), (-hw+4, top), (-hw, top-4)]).close()
        .extrude(100, both=True))
    for sgn in (-1, 1):
        zc = z - MG["off"] + sgn*MG["hx"]
        for x in (-MG["hy"], MG["hy"]):
            f = f.cut(cyl_y(FIT["m3_ins"]/2, front-10.0, front+1, x, zc))
    # idler: M4 clearance + captive nut
    f = f.cut(cyl_y(FIT["m4"]/2, back-1, yb, 0, z))
    hexn = cq.Workplane("XZ").polygon(6, 7.3/cos(radians(30))).extrude(-3.5).translate((0, yb-0.3-3.4, z))
    f = f.cut(hexn)
    return f


def shoulder_bracket():
    f = mg_cframe(Z_J2, HW, z_bottom=Z_J1)
    f = f.union(box(-HW, HW, -31.8, 31.8, Z_J1, Z_J1+4))
    # gusset between base and the front of the lower block
    for x in (-6, 6):
        for y in (-28, 28):
            f = f.cut(cyl(FIT["m3"]/2, 0, Z_J1+20, x, y))
            f = f.cut(cyl(3.1, Z_J1+4, Z_J1+20, x, y))
    # lightening / vent window through the lower block
    f = f.cut(box(-HW-1, HW+1, Y_MG+1.5, Y_MG+14, Z_J1+3.5, Z_J2-38))
    return bed_chamfer(f, "<X")


Y_EI0, Y_EI1 = Y_MG-5.8-FIT["move"]-5.0, Y_MG-5.8-FIT["move"]    # MG idler ear
Y_EH0, Y_EH1 = Y_MG+MG["horn"], Y_MG+MG["horn"]+5.0              # MG horn ear


def ear_end(r, y0, y1, z):
    """Rounded ear end whose lower corners are 45 deg flats, so it prints on its side unsupported."""
    k = r/sqrt(2); c = r*(sqrt(2)-1)
    p = (cq.Workplane("XZ").polyline([(-r, 0.01), (-r, -c), (-k, -k), (k, -k), (r, -c), (r, 0.01)]).close()
         .extrude(-(y1-y0)).translate((0, y0, z)))
    return p.union(cyl_y(r, y0, y1, 0, z))


def mg_ears(z, z_top, hw):
    """Two clevis ears from the joint axis up to z_top."""
    e = None
    for (a, b) in ((Y_EI0, Y_EI1), (Y_EH0, Y_EH1)):
        q = box(-hw, hw, a, b, z, z_top).union(ear_end(hw, a, b, z))
        e = q if e is None else e.union(q)
    return e


def mg_ear_holes(p, z):
    p = p.cut(tear_y((10+FIT["pivot"])/2, Y_EI0-1, Y_EI1+0.2, z))
    p = p.cut(cyl_y(4.5, Y_EH0-1, Y_EH1+1, 0, z))
    for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        p = p.cut(slot_y(FIT["m2"], 5.8, 8.8, Y_EH0-1, Y_EH1+1, z, d))
    return p


def upper_arm():
    z = Z_J2
    p = mg_ears(z, z+30, HW)
    p = p.union(yz_prism([(Y_EI0, z+24), (Y_EH1, z+24), (Y_EH1, z+31), (7.4, z+31+15),
                          (7.4, Z_J3-39.0), (Y_MG-5.8, Z_J3-39.0), (Y_MG-5.8, z+37), (Y_EI0, z+31)], HW))
    p = p.union(mg_cframe(Z_J3, HW))
    # truss windows (through X, triangles so nothing bridges badly)
    y0, y1 = Y_MG-5.8+5, 7.4-5
    za, zb = z+30, Z_J3-31.1-9
    p = p.cut(yz_prism([(y0, za+2), (y1-2, za+0), (y0, zb-6)], HW+1))
    p = p.cut(yz_prism([(y1, za+5), (y1, zb), (y0+3.5, zb)], HW+1))
    p = p.cut(yz_prism([(9.5, z+30), (Y_EH1-7, z+30), (9.5, z+30+11.5)], HW+1))
    p = mg_ear_holes(p, z)
    return bed_chamfer(p, "<X")


def ms_deck_pocket(p, zdeck0, zdeck1, hw):
    """Pocket + screw holes for an MS18 hanging through a deck (shaft +Z, body -Y)."""
    c = -MS["off"]
    e = MS["L"]/2 + FIT["pocket"]
    p = p.cut(box(-MS["W"]/2-0.25, MS["W"]/2+0.25, c-e, c+e, zdeck0-1, zdeck1+1))
    p = p.cut(box(2.3, MS["W"]/2+0.25, c-e-1.8, c+e+1.8, zdeck0-1, zdeck1+1))   # lead notches
    for sgn in (-1, 1):
        p = p.cut(cyl(FIT["m2"]/2, zdeck0-1, zdeck1+1, 0, c+sgn*MS["hx"]))
    return p


ZB4 = Z_J4 - MS["horn"]        # J4 servo case bottom
ZB6 = Z_J6 - MS["horn"]        # J6 servo case bottom


def forearm():
    z = Z_J3
    d1 = ZB4 + MS["fl_z"]; d0 = d1 - 5.5
    p = mg_ears(z, d1, HW)
    p = p.union(yz_prism([(Y_EI0, d1), (Y_EI0, d0-4), (Y_EI1, d0-4), (Y_EI1+4, d0),
                          (Y_EH0-9, d0), (Y_EH0, d0-9), (Y_EH1, d0-9), (Y_EH1, d1)], HW))
    p = ms_deck_pocket(p, d0, d1, HW)
    p = mg_ear_holes(p, z)
    return bed_chamfer(p, "<X")


def ms_cframe(z, hw, z_bottom):
    yb = Y_MS
    back = yb - 4.5
    front = yb + MS["fl_z"]
    e_far = z - (MS["L"]/2 + MS["off"]) - FIT["pocket"]
    e_near = z + (MS["L"]/2 - MS["off"]) + FIT["pocket"]
    top = z + 12.7
    f = box(-hw, hw, back, front, z_bottom, top).cut(box(-hw-1, hw+1, yb-0.3, front+1, e_far, e_near))
    f = f.cut(box(-hw-1, hw+1, yb-0.3, yb+6, e_far-1.8, e_near+1.2))
    f = f.intersect(cq.Workplane("XZ").polyline(
        [(-hw, z_bottom-1), (hw, z_bottom-1), (hw, top-5), (hw-5, top), (-hw+5, top), (-hw, top-5)]).close()
        .extrude(100, both=True))
    for sgn in (-1, 1):
        zc = z - MS["off"] + sgn*MS["hx"]
        f = f.cut(cyl_y(FIT["m2"]/2, front-10.5, front+1, 0, zc))
        # M2 nut slot, loaded from the +X side
        f = f.cut(box(-2.15, hw+1, front-8.2, front-6.2, zc-2.15, zc+2.15))
    f = f.cut(cyl_y(FIT["m3"]/2, back-1, yb, 0, z))
    f = f.cut(cq.Workplane("XZ").polygon(6, 5.75/cos(radians(30))).extrude(-2.6).translate((0, yb-0.3-2.5, z)))
    return f


def wrist_bracket():
    f = ms_cframe(Z_J5, HWM, Z_J5-24.0)
    f = f.union(box(-HWM, HWM, Y_MS-4.5, 8, Z_J4, Z_J4+4))
    f = f.union(box(-HWM, HWM, Y_MS-4.5, Y_MS+6.5, Z_J4, Z_J5-23.9))
    f = f.cut(box(-HWM-1, HWM+1, Y_MS+0.0, Y_MS+2.5, Z_J4+5, Z_J5-26))
    f = f.cut(tear_z(3.0, Z_J4-1, Z_J4+5))
    for d in ((1, 0), (-1, 0)):
        f = f.cut(slot_z(FIT["m2"], 4.8, 7.6, Z_J4-1, Z_J4+5, d))
    return bed_chamfer(f, "<X")


Y_WI0, Y_WI1 = Y_MS-4.5-FIT["move"]-4.0, Y_MS-4.5-FIT["move"]
Y_WH0, Y_WH1 = Y_MS+MS["horn"], Y_MS+MS["horn"]+4.0


def tool_bracket():
    z = Z_J5
    d1 = ZB6 + MS["fl_z"]; d0 = d1 - 5.5
    p = None
    for (a, b) in ((Y_WI0, Y_WI1), (Y_WH0, Y_WH1)):
        q = box(-HWT, HWT, a, b, z, d1).union(ear_end(HWT, a, b, z))
        p = q if p is None else p.union(q)
    p = p.union(box(-HWT, HWT, Y_WI0, Y_WH1, d0, d1))
    p = ms_deck_pocket(p, d0, d1, HWT)
    p = p.cut(tear_y((7+FIT["pivot"])/2, Y_WI0-1, Y_WI1+0.2, z))
    p = p.cut(cyl_y(3.0, Y_WH0-1, Y_WH1+1, 0, z))
    for d in ((0, 1), (0, -1)):
        p = p.cut(slot_y(FIT["m2"], 4.8, 7.6, Y_WH0-1, Y_WH1+1, z, d))
    return bed_chamfer(p, "<X")


def tool_flange():
    f = cyl(12, Z_J6, Z_TOOL)
    f = f.cut(cyl(3.0, 0, 999))
    for d in ((0, 1), (0, -1)):
        f = f.cut(slot_z(FIT["m2"], 4.8, 7.6, Z_J6-1, Z_TOOL+1, d))
        f = f.cut(slot_z(4.3, 4.8, 7.6, Z_J6+2.8, Z_TOOL+1, d))
    for a in (45, 135, 225, 315):
        f = f.cut(cyl(FIT["m2_ins"]/2, 0, 999, 8.5*cos(radians(a)), 8.5*sin(radians(a))))
    return bed_chamfer(f, "<Z")


# ---------------------------------------------------------------- gripper
# Two geared fingers in the X-Z plane, one MS18. Modelled with the pads parallel, 12 mm apart.
G_M, G_Z = 1.2, 22                  # gear module, teeth on a full circle
G_X = G_M*G_Z/2 + 0.1               # pivots at x = -G_X (servo) and +G_X (idler)
G_ZC = Z_TOOL + 15.2                # pivot height
G_YB = -29.6                        # gripper servo case bottom
G_Y0, G_Y1 = -0.4, 3.6              # finger plate
G_PLATE = (G_YB+MS["fl_z"]+MS["fl_t"], G_YB+MS["fl_z"]+MS["fl_t"]+3.0)
G_CLOSED, G_OPEN = -8.2, 28.0       # finger angle from the modelled pose, deg


def gear_sector(phase, lo, hi):
    """Involute teeth (20 deg) with centres between lo and hi deg, on a root disc. 2D in x-z about 0,0."""
    from math import acos, atan2, tan, pi, degrees
    r = G_M*G_Z/2; rb = r*cos(radians(20)); ro = r+G_M; rr = r-1.25*G_M
    inv = lambda R: 0.0 if R <= rb else tan(acos(rb/R))-acos(rb/R)
    half = (pi*G_M/2-0.15)/(2*r)    # 0.15 mm thinned for backlash
    out = cyl_y(rr, G_Y0, G_Y1)
    radii = [rr-0.6, rb]+[rb+(ro-rb)*k/7 for k in range(1, 8)]
    for k in range(-G_Z//2, G_Z//2+1):
        a = 360.0/G_Z*(k+phase)
        if not lo <= a <= hi:
            continue
        side = [(R, half+inv(r)-inv(R)) for R in radii]
        pts = [(R*cos(radians(a)+t), R*sin(radians(a)+t)) for R, t in side]
        pts += [(R*cos(radians(a)-t), R*sin(radians(a)-t)) for R, t in reversed(side)]
        out = out.union(cq.Workplane("XZ").polyline(pts).close().extrude(-(G_Y1-G_Y0)).translate((0, G_Y0, 0)))
    return out


def _finger(phase):
    """Left finger about its own pivot at the origin."""
    f = gear_sector(phase, -42, 34)
    g = G_X
    blade = [(-10.5, 3), (-9.5, 14), (-3.5, 25), (-1.5, 42.0), (g-7.5, 42.0), (g-6, 40.5), (g-6, 24), (g-10, 18), (4, 9)]
    f = f.union(cq.Workplane("XZ").polyline(blade).close().extrude(-(G_Y1-G_Y0)).translate((0, G_Y0, 0)))
    pad = [(g-9.4, 42.0), (g-7.5, 42.0), (g-6, 40.5), (g-6, 24), (g-9.4, 20)]
    f = f.union(cq.Workplane("XZ").polyline(pad).close().extrude(-7.2).translate((0, -3.6, 0)))
    for z in (28, 32, 36):          # grip grooves
        f = f.cut(cq.Workplane("XZ").polyline([(g-5.9, z-.7), (g-5.9, z+.7), (g-6.6, z)]).close().extrude(-20).translate((0, -10, 0)))
    f = f.cut(cq.Workplane("XZ").polyline([(-6.6, 15.5), (-1.2, 25), (0.8, 25), (-0.4, 15.5)]).close().extrude(-20).translate((0, -10, 0)))
    return f


def gripper_finger_drive():
    f = _finger(0.0)
    y = G_YB+MS["horn"]
    rec = cq.Workplane("XZ").slot2D(20.5, 5.0, 90).extrude(-(y+0.05-G_Y0+1)).translate((0, G_Y0-1, 0))
    f = f.cut(rec).cut(cyl_y(3.7, G_Y0-1, y+0.05)).cut(cyl_y(3.0, -9, 9))
    for z in (-6, 6):
        f = f.cut(cyl_y(FIT["m2"]/2, -9, 9, 0, z))
    return bed_chamfer(f.translate((-G_X, 0, G_ZC)), ">Y", 0.4)


def gripper_finger_idler():
    f = _finger(0.5).cut(cyl_y((7+FIT["pivot"])/2, -9, 9))
    f = f.mirror("YZ").translate((G_X, 0, G_ZC))
    return bed_chamfer(f, ">Y", 0.4)


def gripper_palm():
    b, f = G_PLATE; z0 = Z_TOOL
    p = box(-G_X-11.2, G_X+4.6, b, f, z0+7, G_ZC+8.4).union(box(-11.5, 11.5, b, f, z0, G_ZC))
    p = p.union(box(-11.5, 11.5, b, 8.6, z0, z0+3))
    for x in (-10.5, 10.5):         # gussets
        p = p.union(cq.Workplane("YZ").polyline([(f-1, z0+2), (f-1, z0+8.6), (f, z0+8.6), (-2.5, z0+3), (-2.5, z0+2)])
                    .close().extrude(2).translate((x-1, 0, 0)))
    p = p.union(cyl_y(4.0, b, -0.7, G_X, G_ZC))
    cx = -G_X+MS["off"]; e = MS["L"]/2+FIT["pocket"]
    p = p.cut(box(cx-e, cx+e, b-1, f+1, G_ZC-6.15, G_ZC+6.15))
    for sg in (-1, 1):
        p = p.cut(cyl_y(FIT["m2"]/2, b-1, f+1, cx+sg*MS["hx"], G_ZC))
    p = p.cut(cyl_y(FIT["m3_ins"]/2, -7.7, 0, G_X, G_ZC))
    for x in (-6.01, 6.01):
        for y in (-6.01, 6.01):
            p = p.cut(cyl(FIT["m2"]/2, z0-1, z0+4, x, y))
    return bed_chamfer(p, "<Y", 0.4)


def gripper_bush():
    """Same bush as J5, flange outward."""
    b = cyl_y(3.5, -0.7, 3.9).union(cyl_y(5.5, 3.9, 7.1)).cut(cyl_y(FIT["m3"]/2, -9, 9))
    return b.translate((G_X, 0, G_ZC))


def to_grip(wp):
    """Shaft +Z/body -X -> shaft +Y/body +X at the driven finger pivot."""
    return wp.rotate((0, 0, 0), (0, 1, 1), 180).translate((-G_X, G_YB, G_ZC))


def idler_bush(kind, z):
    """Shoulder bush: clamped to the frame by the pivot screw; the ear turns on it."""
    if kind == "m4":
        od, idd, fl, ft, L, y1 = 10.0, FIT["m4"], 15.0, 3.0, 5.6, Y_MG-5.8
    else:
        od, idd, fl, ft, L, y1 = 7.0, FIT["m3"], 11.0, 3.2, 4.6, Y_MS-4.5
    b = cyl_y(od/2, y1-L, y1, 0, z).union(cyl_y(fl/2, y1-L-ft, y1-L, 0, z)).cut(cyl_y(idd/2, -99, 0, 0, z))
    return b


# ---------------------------------------------------------------- fit coupon
def coupon_ring():
    """Stepped go-gauge: drop the real 6007 in from the top; it stops where the fit is tight."""
    r = cyl(34.5, 0, 13)
    for i, d in enumerate((62.0, 62.1, 62.2, 62.3)):
        r = r.cut(cyl(d/2, i*3.25 - (1 if i == 0 else 0), 14))
    for i in range(4):                       # 1..4 rim notches = step count key
        r = r.cut(box(33.3, 36, -0.6, 0.6, i*3.25+0.8, i*3.25+2.2).rotate((0, 0, 0), (0, 0, 1), 10*i))
    return bed_chamfer(r, "<Z")


def coupon_plug():
    p = None
    for i, d in enumerate((35.0, 34.9, 34.8, 34.7)):
        q = cyl(d/2, i*3.25, (i+1)*3.25)
        p = q if p is None else p.union(q)
    return bed_chamfer(p.cut(cyl(14.5, -1, 20)), "<Z")


def coupon_block():
    b = box(0, 96, 0, 40, 0, 3).union(box(0, 96, 24, 40, 0, 8))
    # inserts: M3 at 4.1/4.2/4.3, M2 at 3.1/3.2/3.3 (smallest first)
    for i, d in enumerate((4.1, 4.2, 4.3)):
        b = b.cut(cyl(d/2, 1.0, 9, 8+i*12, 32))
    for i, d in enumerate((3.1, 3.2, 3.3)):
        b = b.cut(cyl(d/2, 2.0, 9, 46+i*11, 32))
    b = b.cut(cyl(5.2, -1, 9, 84.5, 32))                       # idler bush test bore
    b = b.cut(box(4, 4+41.2, 2.2, 2.2+20.2, -1, 5))            # MG996R case window
    b = b.cut(box(52, 52+23.0, 2.6, 2.6+12.3, -1, 5))          # MS18 case window
    b = b.cut(cyl(1.2, -1, 9, 81, 6)).cut(cyl(1.7, -1, 9, 88, 6)).cut(cyl(2.2, -1, 9, 81, 15))
    return bed_chamfer(b, "<Z")


# ================================================================== fasteners
SH = {2: (3.8, 2.0), 3: (5.5, 3.0), 4: (7.0, 4.0)}


def shcs(d, L, p, axis):
    """Socket-head screw. p = underside of head; axis = direction the tip points."""
    hd, hh = SH[d]
    s = cyl(d/2-0.02, 0, L).union(cyl(hd/2, -hh, 0))
    s = s.cut(cq.Workplane("XY").polygon(6, d*0.9).extrude(hh*0.6).translate((0, 0, -hh)))
    r = {"+z": None, "-z": ((1, 0, 0), 180), "+y": ((1, 0, 0), -90), "-y": ((1, 0, 0), 90)}[axis]
    if r:
        s = s.rotate((0, 0, 0), r[0], r[1])
    return s.translate(p)


def fasteners():
    """[(link, 'M3x8', solid)] - this list IS the screw BOM."""
    out = []
    add = lambda link, d, L, p, ax: out.append((link, f"M{d}x{L}", shcs(d, L, p, ax)))
    c = -MG["off"]
    for sx in (-1, 1):
        for y in (-5, 5):
            add("base_link", 3, 12, (c+sx*MG["hx"], y, Z_SERVO1+29.5), "-z")
    for a in (45, 135, 225, 315):
        ca, sa = cos(radians(a)), sin(radians(a))
        add("base_link", 3, 8, (48*ca, 48*sa, Z_PLATE+4), "-z")
        add("link1", 2, 6, (14*ca, 14*sa, Z_HORN1-1.4), "+z")
    for a in (0, 90, 180, 270):
        add("base_link", 3, 8, (37.3*cos(radians(a)), 37.3*sin(radians(a)), Z_BRG+17), "-z")
        add("link1", 2, 8, (7.5*cos(radians(a)), 7.5*sin(radians(a)), Z_HORN1+5), "-z")
    for x in (-6, 6):
        for y in (-28, 28):
            add("link1", 3, 8, (x, y, Z_J1+4), "-z")
    for (own, nxt, z) in (("link1", "link2", Z_J2), ("link2", "link3", Z_J3)):
        for sg in (-1, 1):
            for x in (-5, 5):
                add(own, 3, 12, (x, Y_MG+29.5, z-MG["off"]+sg*MG["hx"]), "-y")
        for (dx, dz) in ((7.5, 0), (-7.5, 0), (0, 7.5), (0, -7.5)):
            add(nxt, 2, 8, (dx, Y_EH1, z+dz), "-y")
        add(own, 4, 14, (0, Y_MG-5.8-5.6-3.0, z), "+y")
    for sg in (-1, 1):
        add("link3", 2, 12, (0, -MS["off"]+sg*MS["hx"], ZB4+18.4), "-z")
        add("link4", 2, 6, (sg*6, 0, Z_J4+4), "-z")
        add("link4", 2, 12, (0, Y_MS+18.4, Z_J5-MS["off"]+sg*MS["hx"]), "-y")
        add("link5", 2, 6, (0, Y_WH1, Z_J5+sg*6), "-y")
        add("link5", 2, 12, (0, -MS["off"]+sg*MS["hx"], ZB6+18.4), "-z")
        add("link6", 2, 6, (0, sg*6, Z_J6+2.8), "-z")
    add("link4", 3, 12, (0, Y_MS-4.5-4.6-3.2, Z_J5), "+y")
    for a in (45, 135, 225, 315):
        add("link6", 2, 6, (8.5*cos(radians(a)), 8.5*sin(radians(a)), Z_TOOL+3), "-z")
    for sg in (-1, 1):
        add("link6", 2, 8, (-G_X+MS["off"]+sg*MS["hx"], G_PLATE[1], G_ZC), "-y")
        add("link6", 2, 4, (-G_X, G_Y1, G_ZC+sg*6), "-y")
    add("link6", 3, 12, (G_X, 7.1, G_ZC), "-y")
    return out


# =================================================================== registry
# name: (builder, link, print rotation [(axis, deg)...], accent?)
FLAT = [((0, 1, 0), -90)]        # +X -> up (print-up), -X face on the bed
PRINTED = {
    "base_plate":       (base_plate, "base_link", [], False),
    "base_housing":     (base_housing, "base_link", [], False),
    "bearing_retainer": (bearing_retainer, "base_link", [], True),
    "hub_keeper":       (hub_keeper, "link1", [((1, 0, 0), 180)], False),
    "turntable":        (turntable, "link1", [((1, 0, 0), 180)], False),
    "shoulder_bracket": (shoulder_bracket, "link1", FLAT, False),
    "upper_arm":        (upper_arm, "link2", FLAT, False),
    "forearm":          (forearm, "link3", FLAT, False),
    "wrist_bracket":    (wrist_bracket, "link4", FLAT, False),
    "tool_bracket":     (tool_bracket, "link5", FLAT, False),
    "tool_flange":      (tool_flange, "link6", [], False),
    "gripper_palm":     (gripper_palm, "link6", [((1, 0, 0), 90)], False),
    "gripper_finger_drive": (gripper_finger_drive, "link6", [((1, 0, 0), -90)], True),
    "gripper_finger_idler": (gripper_finger_idler, "link6", [((1, 0, 0), -90)], True),
    "gripper_bush":     (gripper_bush, "link6", [((1, 0, 0), -90)], False),
    "idler_bush_m4_J2": (lambda: idler_bush("m4", Z_J2), "link1", [((1, 0, 0), 90)], True),
    "idler_bush_m4_J3": (lambda: idler_bush("m4", Z_J3), "link2", [((1, 0, 0), 90)], True),
    "idler_bush_m3_J5": (lambda: idler_bush("m3", Z_J5), "link4", [((1, 0, 0), 90)], True),
}
COUPONS = {"coupon_bearing_ring": coupon_ring, "coupon_hub_plug": coupon_plug,
           "coupon_insert_and_servo": coupon_block}


def servos():
    """[(name, fixed link, body, moving link, horn)]"""
    b, h = mg996r()
    m, g = ms18()
    gx = g.rotate((0, 0, 0), (0, 0, 1), 0)
    out = [("J1_MG996R", "base_link", b.translate((0, 0, Z_SERVO1)), "link1", h.translate((0, 0, Z_SERVO1))),
           ("J2_MG996R", "link1", to_pitch(b, Y_MG, Z_J2), "link2", to_pitch(h, Y_MG, Z_J2)),
           ("J3_MG996R", "link2", to_pitch(b, Y_MG, Z_J3), "link3", to_pitch(h, Y_MG, Z_J3)),
           ("J4_MS18", "link3", to_roll(m, ZB4), "link4", gx.translate((0, 0, ZB4))),
           ("J5_MS18", "link4", to_pitch(m, Y_MS, Z_J5), "link5", to_pitch(g, Y_MS, Z_J5)),
           ("J6_MS18", "link5", to_roll(m, ZB6), "link6", to_roll(g, ZB6)),
           ("GRIP_MS18", "link6", to_grip(m), "link6", to_grip(g.rotate((0, 0, 0), (0, 0, 1), 90)))]
    return out


JOINTS = [  # name, parent, child, axis, world z at zero pose, lower deg, upper deg
    ("J1", "base_link", "link1", (0, 0, 1), Z_J1, -90, 90),
    ("J2", "link1", "link2", (0, 1, 0), Z_J2, -75, 75),
    ("J3", "link2", "link3", (0, 1, 0), Z_J3, -90, 90),
    ("J4", "link3", "link4", (0, 0, 1), Z_J4, -90, 90),
    ("J5", "link4", "link5", (0, 1, 0), Z_J5, -85, 85),
    ("J6", "link5", "link6", (0, 0, 1), Z_J6, -90, 90)]
