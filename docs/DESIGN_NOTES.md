# Design notes

## Layout
- At zero, the arm stands straight up. All six servos are then at 90°, so centering is simple.
- **J1:** the turntable runs in the 6007 bearing. The servo only supplies torque; the bearing takes the tipping load.
- **J2, J3, J5:** each joint is held on both sides, by the servo horn on one and a printed bush on the other. The pivot screw clamps the bush to the frame and the link turns on the bush.
- **J4, J6:** the servo's own shaft carries the wrist. The load is small, but these are the first places to look for play.
- Zero pose is a wrist singularity (J4 and J6 line up). Bend J5 before asking for a precise tool orientation.

| Frame | Offset from the previous one (mm) | Axis | Limits |
|---|---|---|---|
| J1 | 71 above the table | Z | ±90° |
| J2 | 44 | Y | ±75° |
| J3 | 110 | Y | ±90° |
| J4 | 55 | Z | ±90° |
| J5 | 40 | Y | ±85° |
| J6 | 48 | Z | ±90° |
| Tool face, grip point | 5, then 49 | | |

## Two choices worth knowing
- **J3 is limited to ±90°, not ±110°.** The printed parts clear ±110°, but an MG996R is a 180° servo at best, and some sellers' data gives about 120°. Calibrate each one and set its real end stops.
- **Five LM2596 converters.** An MG996R can pull up to about 2.5 A when stalled and an LM2596 board gives about 2 A continuous. Three MG996Rs on one board could brown out during random exploration. The four MS18s are split J4+J5 and J6+gripper, so a jam pulls at most 2.9 A from one board instead of 4.35 A. J6 carries almost no load, so it is the right one to share with a squeezing gripper. All five boards on hand are used.

## Gripper
- One MS18 turns the drive finger. Gear teeth (module 1.2, 22 per full turn) turn the idler finger the opposite way.
- The jaws swing, so the pads are parallel only at about 12 mm. They tilt inward on small objects and outward on large ones. Above about 25 mm, expect objects to slip more easily.
- The grip is about 1.4 N per finger at the assumed 0.10 N·m, before friction in the gears.
- The jaws need about 36° of servo travel.
- The palm bolts to the 4-hole tool flange, so other tools still fit.
- The code's table guard treats the gripper as a small ball at the grip point. It does not cover jaws that are open wide and sideways close to the table.

## Mass

| Link | Mass (g) | What is in it |
|---|---|---|
| base_link | 393 | plate, housing, bearing, J1 servo |
| link1 | 117 | turntable, shoulder bracket, J2 servo |
| link2 | 109 | upper arm, J3 servo |
| link3 | 28 | forearm, J4 servo |
| link4 | 24 | wrist bracket, J5 servo |
| link5 | 19 | tool bracket, J6 servo |
| link6 | 27 | tool flange, gripper and its MS18 |

Printed mass assumes solid 1.7 mm walls and a 25 % core at 1.24 g/cm³. Servos are 55 g and 9 g.

## Torque
The table is in the [README](../README.md#torque-check). `control/torque_report.py` prints it.
- J2 is taken with the arm fully horizontal, slightly past its 75° limit.
- MuJoCo gives the same gravity torques from the URDF.
- With every joint moving fast at once (2 to 3.5 rad/s and 10 rad/s²), the J2 margin falls to about 1.7×, and J4 and J5 to about 2.4×. The rate limits in `serial_bridge.py` keep the speeds in that range.
- The gripper brought J2 down from 2.9× to 2.3×, below the original 2.5× target. The simplest way to get it back is an upper arm about 25 mm shorter.
- A payload of 15 g at the grip point leaves J2 at 2.0×.
- The bridge limits speed, not holding time. Holding the arm stretched out for minutes will heat J2.

## Strength and tipping
- Links print on their side, so bending runs along the layers. Bending stress in the shoulder ears is 0.29 MPa at worst and about 1 MPa if the servo stalls. PLA is about 35 MPa along the layers. Stiffness and horn play matter more than strength.
- Held still, the base resists tipping with 0.27 N·m against 0.17 N·m. Fast motion can still move it, so clamp it.

## Printing
- No part needs supports. The longest bridge is about 23 mm, over the MS18 pocket in the forearm and tool bracket. PrusaSlicer flags it; PLA is rated for about 30 mm.
- Bed edges have a 0.5 mm chamfer, except two short edges on the wrist bracket.
- MG996R frames are open on both sides for cooling, and the housing has ten slots.

| Fit | CAD size | On the coupon |
|---|---|---|
| 6007 seat in the housing | 62.1 mm | 62.0 to 62.3 |
| Turntable hub in the bearing | 34.9 mm | 34.7 to 35.0 |
| M3 insert hole (4.2 mm OD insert) | 4.2 mm | 4.1 to 4.3 |
| M2 insert hole (3.2 mm OD insert) | 3.2 mm | 3.1 to 3.3 |
| Servo pocket gap | 0.25 mm per end | windows for both servos |
| Bush running clearance | 0.4 mm on diameter | 10.4 mm bore |

## What was checked
| Check | Result |
|---|---|
| Part overlap at zero pose | none above 0.05 mm³ |
| Each joint swept through its range (J3 to ±110°) | no contact |
| Gripper fingers swept from closed to open | no contact with each other or the wrist |
| 400 random poses inside the limits, jaws open | no self-collision. Table contact is handled by a separate guard in the code |
| 3MF files | valid, watertight, 5.8 mm or more between parts, 5 mm or more to the edge |
| Slicing in PrusaSlicer with a P2S-like profile | 7 h 0 min and 197 g; 5 h 15 min and 142 g |
| STEP file read back | 97 valid solids, 160 × 108 × 430 mm |
| Automated tests | 23 of 23 pass |
| Firmware compile | ESP32 (core 4.0.0) and Mega 2560 both build |

## Not checked
- Nothing has been printed, wired or moved. Bambu Studio has not opened the plates.
- Servo and horn sizes are typical published values. MS18 sizes come from the SG90 pattern. Horns vary most: the ears have slots, but measure yours. The MG996R holes should sit 5.8 to 8.8 mm from the centre, the MS18 holes 4.8 to 7.6 mm.
- If a horn face sits higher or lower than drawn (44.5 mm above the MG996R case bottom, 31 mm for the MS18), change `horn` in `cad/model.py` or shim it.
- How well a trained policy transfers to the real arm is unknown until it is tried. The [engineering analysis](ENGINEERING_ANALYSIS.md) estimates a 9 mm median tip error, or 3.5 mm with careful calibration and sag compensation.
