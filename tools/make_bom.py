"""Write BOM.csv and BOM.md, checking every bought item against an inventory export.

    python tools/make_bom.py path/to/inventory.json
"""
import csv, json, os, sys
ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
inv = json.load(open(sys.argv[1])); inv = inv if isinstance(inv, list) else [x for v in inv.values() if isinstance(v, list) for x in v]
man = json.load(open(ROOT+"/build_cache/manifest.json")); S = man["screws"]
def have(name):
    m = [x for x in inv if x["name"].lower() == name.lower()]
    assert m, f"not in inventory: {name}"
    return int(m[0]["quantity"])
R = [  # group, label, inventory name, need, use
 ("Servos and bearing", "MG996R servo (with 25T horn and centre screw)", "MG996R servo", 3, "J1, J2, J3"),
 ("Servos and bearing", "MS18 micro servo (with horn and centre screw)", "MS18 micro servo", 4, "J4, J5, J6, gripper"),
 ("Servos and bearing", "6007 ball bearing 35x62x14 mm", "Deep groove ball bearing 6007 (35x62x14 mm)", 1, "J1 turntable"),
 ("Electronics", "ESP32 DevKit V1 Type-C", "ESP32 DEVKIT V1 TYPE-C", 1, "Controller (Mega 2560 firmware also included)"),
 ("Electronics", "LM2596 buck converter", "LM2596 buck converter", 5, "One per MG996R at 6.0 V, one for J4 and J5 at 5.2 V, one for J6 and the gripper at 5.2 V"),
 ("Electronics", "1000 uF 25 V capacitor", "1000 uF Capacitor", 5, "One on each LM2596 output"),
 ("Electronics", "Battery, 9-12.6 V, 5 A", "5A, 9-12.6V Battery", 1, "Servo power"),
 ("Electronics", "DC barrel jack to wires", "DC Barrel Jack to wires", 1, "Battery lead"),
 ("Electronics", "Inline blade fuse holder", "12AWG inline blade fuse holder", 1, "At battery +"),
 ("Electronics", "5 A blade fuse", "5A blade fuse", 1, "At battery +"),
 ("Electronics", "Tactile push button", "Tactile push button", 1, "E-stop (stops pulses)"),
 ("Electronics", "830-point breadboard", "830 tie-point breadboard", 1, "ESP32 and signal wiring"),
 ("Electronics", "1:5 lever connector", "1:5 Lever Wire Connector", 2, "12 V + and GND split to five converters"),
 ("Electronics", "1:4 lever connector", "1:4 Lever Wire Connector", 2, "5.2 V rail and GND to J4, J5 and the ESP32 GND"),
 ("Electronics", "1:2 lever connector", "1:2 Lever Wire Connector", 6, "Converter to MG996R power joints"),
 ("Electronics", "1:1 lever connector", "1:1 Lever Wire Connector", 4, "Converter to J6 and gripper servo power joints"),
 ("Electronics", "Dupont wire", "Dupont Wires", 60, "Signal, lead extensions, doubled short power runs"),
 ("Electronics", "USB-A to USB-C cable", "USB-A to USB-C Wire", 1, "Laptop to ESP32"),
 ("Fasteners", "M2x4 SHCS", "M2x4 socket head screw", S["M2x4"], "Drive finger to its horn"),
 ("Fasteners", "M2x6 SHCS", "M2x6 socket head screw", S["M2x6"], "Hub keeper, MS18 horns, gripper palm"),
 ("Fasteners", "M2x8 SHCS", "M2x8 socket head screw", S["M2x8"], "MG996R horns (12), gripper servo (2)"),
 ("Fasteners", "M2x12 SHCS", "M2x12 socket head screw", S["M2x12"], "MS18 flanges"),
 ("Fasteners", "M3x8 SHCS", "M3x8 socket head screw", S["M3x8"], "Housing, retainer, shoulder bracket"),
 ("Fasteners", "M3x12 SHCS", "M3x12 socket head screw", S["M3x12"], "MG996R flanges (12), J5 pivot (1), gripper pivot (1)"),
 ("Fasteners", "M4x14 SHCS", "M4x14 socket head screw", S["M4x14"], "J2 and J3 pivots"),
 ("Fasteners", "M2 nut", "M2 hex nut", 8, "MS18 flanges, gripper servo"), ("Fasteners", "M3 nut", "M3 hex nut", 1, "J5 pivot"), ("Fasteners", "M4 nut", "M4 hex nut", 2, "J2 and J3 pivots"),
 ("Fasteners", "M3 washer", "M3 flat washer", 12, "Under MG996R flange screws"),
 ("Fasteners", "M2x4 insert (3.2 mm OD)", "M2x4x3.2 heat-set insert", 8, "Turntable, tool flange"),
 ("Fasteners", "M3x4 insert (4.2 mm OD)", "M3x4x4.2 heat-set insert", 8, "Base plate rim, turntable"),
 ("Fasteners", "M3x6 insert (4.2 mm OD)", "M3x6x4.2 heat-set insert", 17, "Servo mounts, housing, gripper palm")]
rows = []
for n, p in man["parts"].items():
    rows.append(dict(group="Printed parts", item=n, need=1, owned="print", to_buy=0, cost_usd="0.00", grams=p["grams"], use=(p["link"] or "fit check")+", PLA, "+"x".join(f"{b:.0f}" for b in p["bbox"])+" mm"))
for g, l, iname, n, u in R:
    h = have(iname); rows.append(dict(group=g, item=l, need=n, owned=h, to_buy=max(0, n-h), cost_usd="0.00" if h >= n else "?", grams="", use=u))
assert all(r["to_buy"] == 0 for r in rows), [r for r in rows if r["to_buy"]]
with open(ROOT+"/BOM.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=["group", "item", "need", "owned", "to_buy", "cost_usd", "grams", "use"], lineterminator="\n"); w.writeheader(); w.writerows(rows)
o = ["# Bill of materials", "", "**Parts to buy: $0.00.** Every item below was checked against the parts inventory on December 27, 2026.", "",
     "Two shop supplies were not found in the inventory. You may need them:", "",
     "- **Solder**, if your LM2596 boards have bare pads instead of screw terminals.",
     "- **Thicker hookup wire (18-22 AWG)** for servo power. Short, doubled Dupont wires are the no-cost option.", ""]
for g in ("Printed parts", "Servos and bearing", "Electronics", "Fasteners"):
    o += [f"## {g}", ""]
    if g == "Printed parts":
        o += ["| Part | Qty | PLA (g) | Notes |", "|---|---|---|---|"]+[f"| {r['item']} | 1 | {r['grams']} | {r['use']} |" for r in rows if r["group"] == g]
        o += ["", "Weights are estimates for 4 walls and 25 % gyroid. A PrusaSlicer check gave 197 g for plate 1 and 142 g for plate 2, 339 g in total.", ""]
    else:
        o += ["| Item | Need | Owned | To buy | Use |", "|---|---|---|---|---|"]+[f"| {r['item']} | {r['need']} | {r['owned']} | {r['to_buy']} | {r['use']} |" for r in rows if r["group"] == g]+[""]
o += ["**Power note:** the four MS18s are split two and two. Three on one LM2596 could pull 4.35 A if they jam, and the board gives 3 A at most. J6 shares with the gripper because it carries almost no load. This uses all 5 boards, so there is no spare.", ""]
o += ["## Optional upgrades (not needed)", "", "- 5 equal 10 kΩ resistors, for the low-battery check in the firmware (off by default).", "- 6 V, 5 A or larger regulated supply, to replace the battery and the three 6.0 V converters.", "- PCA9685 servo driver, if you later need the ESP32 pins for other things.",
      "- Latching power switch rated 10 A, for an E-stop that really cuts servo power.", "- AS5600 encoders (4 are in the inventory) for true joint feedback. They need diametric magnets and new brackets.", ""]
open(ROOT+"/BOM.md", "w").write("\n".join(o)); print(len(rows), "rows, nothing to buy")
