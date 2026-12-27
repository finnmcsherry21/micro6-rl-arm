# Engineering analysis

Calculated on December 27, 2026 from the CAD, URDF and firmware in this repo. **Nothing here has been measured on a real arm.** Values marked *assumed* are guesses to replace with measurements.

## Results

| Question | Answer | Margin |
|---|---|---|
| Will J2 lift the arm? | 0.281 N·m needed straight out, 1.08 N·m at stall | 3.8× to stall, 1.5× for holding minutes (*assumed* 40 % of stall) |
| Payload, arm straight out | 15 g with 2× margin on short moves, 40 g at the holding limit | see section 1 |
| Will a printed link break? | 2.7 MPa with a servo stalled, 8.6 MPa if the servo screws are loose. PLA takes about 35 MPa | 13×, or 4.1× |
| How far do the printed links bend? | 0.4 mm at the grip point | not the problem |
| How far does the whole arm sag? | 5 to 20 mm straight out, nearly all in the servos (*assumed* stiffness) | larger than the 15 mm training target at the soft end |
| Slowest wobble | 5 to 11 Hz (*assumed* stiffness) | below the 20 Hz policy rate |
| Largest load on one converter | 2.9 A with both servos stalled, was 4.35 A | under the 3 A peak limit, over the 2 A continuous one |
| How long can an MG996R stay stalled? | about 2 min 20 s to motor damage, 2 min 50 s until the case softens PLA (*assumed* heat values) | relax it within seconds |
| Tip error with perfect commands | 8.8 mm median, 82 % within 15 mm | 3.5 mm and 100 % after calibration and sag compensation |

**The plastic is strong enough. The servos, their calibration and the power wiring limit this arm.**

## What was changed

| Problem found | Change | Effect |
|---|---|---|
| Firmware went to full speed within one 20 ms pulse | Speed ramp in both sketches: 30 rad/s² for J1 to J3, 60 rad/s² for J4 to J6 | J2 peak when it starts at full stretch: 0.81 to 0.44 N·m |
| J4, J5 and J6 shared one converter | J4+J5 on one, J6+gripper on the other | worst case 4.35 A to 2.9 A |
| The laptop code would drive into poses the servos cannot hold | Torque guard in `serial_bridge.py`, with a `payload` setting | stops at 40 % of stall and only allows moves that unload the joint |
| The training model had no sag, dead band or firmware ramp, and gear play had no preferred side | All four added to `rl/env.py` and randomised | trains on errors closer to the real ones |
| Sag was not corrected | Optional sag compensation in the bridge, `rl/env.py` and `rl/eval.py` | off until the stiffness is measured |
| Nothing noticed an empty battery | Optional 9.3 V check in both sketches (five equal resistors) | the arm stops where it is. Off by default |
| Insert holes were 0.1 mm under the insert diameter | 4.2 mm for M3 and 3.2 mm for M2. Coupon steps moved to match | fit is tuned with XY compensation in the slicer |

STEP files, STLs, both print plates, URDF, BOM and the assembly guide are updated to match.

## 1. Torque and payload

![Torque and sag](analysis/torque_and_sag.png)

Loads: gravity on every link, servo and the gripper, plus inertia from the firmware ramp. Method: 200,000 random poses for gravity and 40,000 moving ones with MuJoCo inverse dynamics. J2 is taken fully horizontal, slightly past its 75° limit.

| Joint | Stall (N·m) | Holding, worst (N·m) | Stall margin | All joints ramping (N·m) | Stall margin |
|---|---|---|---|---|---|
| J1 | 1.08 | 0 | no gravity load | 0.202 | 5.3× |
| J2 | 1.08 | 0.281 | 3.8× | 0.550 | 2.0× |
| J3 | 1.08 | 0.091 | 11.9× | 0.219 | 4.9× |
| J4 | 0.154 | 0.023 | 6.9× | 0.055 | 2.8× |
| J5 | 0.154 | 0.022 | 7.0× | 0.063 | 2.4× |
| J6 | 0.154 | 0.002 | 94× | 0.006 | 27× |

Stall values are sellers' figures: MG996R 11 kgf·cm at 6.0 V, and MS18 about 1.57 kgf·cm at 5.2 V.

Payload at full stretch depends on which limit you use:

| Limit | Payload |
|---|---|
| 2× margin on 0.65 N·m, short moves | 15 g |
| Holding for minutes, 40 % of stall | 40 g |
| Holding for minutes, if 30 % turns out to be the real limit | 14 g |

Set `payload` in kg on `Micro6Bridge` so that the guard counts it. **Clamp the base:** tipping moment is 0.17 N·m against 0.27 N·m holding it down, before any fast move or payload.

An upper arm 25 mm shorter would cut J2 to 0.244 N·m (13 % less). It was not done, because it costs 25 mm of reach.

## 2. Strength and bending

![Stress in the links](analysis/fea_links.png)

Linear static finite elements on the real CAD, with second-order tetrahedra. Linear is fine here because strains stay under 0.5 %. The part is clamped where it bolts on and loaded at the next joint, with its own weight included.

| Part | Case | Stress in the walls, 99.5 % of the volume below (MPa) | Peak (MPa) | Movement at the far joint (mm) | Safety factor |
|---|---|---|---|---|---|
| Shoulder bracket | holding | 0.63 | 0.93 | 0.005 | 55× |
| | J2 stalled | 2.67 | 3.92 | 0.023 | 13× |
| | J2 stalled, servo screws loose | 8.55 | 11.1 | 1.02 | 4.1× |
| Upper arm | holding | 0.54 | 1.56 | 0.082 | 65× |
| | J2 stalled | 2.66 | 7.67 | 0.44 | 13× |
| | J2 stalled, servo screws loose | 5.03 | 7.50 | 1.06 | 7.0× |
| Forearm | holding | 0.20 | 0.43 | 0.005 | 176× |
| | J3 stalled | 2.67 | 5.45 | 0.064 | 13× |
| | J3 stalled, servo screws loose | 3.87 | 5.64 | 0.070 | 9.1× |

- Safety factors use the 99.5 % value and 35 MPa. Against the single highest point, the lowest factor is 3.1×.
- **Keep the servo flange screws tight.** The servo body ties the two sides of each bracket together. Loose screws raise tip sag from the links from 0.4 to 3.4 mm.
- **Material:** Bambu PLA Basic along the layers, E = 2580 MPa. 4 walls and 25 % infill are modelled as a solid scaled by printed mass (66 to 70 %). That is an approximation.
- **Mesh:** two sizes per part, 3.5 and 2.2 mm (up to 73,447 nodes). Movement changes by 1.3 % or less, stress by 7 % or less. Reaction forces match the loads. Mean element quality is 0.74 to 0.77, but the upper arm and forearm contain a few poor elements (0.01). Peaks at sharp corners are therefore not reliable.
- **Horns:** at full stall each M2 horn screw carries 37 N sideways and presses on the PLA with 3.7 MPa. The bracket screws pull their inserts with 41 N. Both are low. The horn's own plastic and spline were not analysed.

## 3. Sag and gear play

With the arm straight out, at the grip point:

| Source | Error |
|---|---|
| Printed links | 0.4 mm |
| Servo giving way, stiff / middle / soft (*assumed* 25 / 12 / 6 N·m/rad for the MG996R) | 4.7 / 9.9 / 19.6 mm |
| Gear play, low / high (*assumed* 0.25° / 1° MG996R, 0.5° / 2° MS18) | 3.1 / 12.4 mm |

J2 causes about three quarters of the sag. To get the real stiffness, hang a known weight at the grip point, measure the drop and put the result in `STIFFNESS` in `control/kinematics.py`.

## 4. Vibration, power and heat

![Vibration, power and heat](analysis/vibration_power_heat.png)

**Vibration**

- The slowest wobble is 4.8 Hz with soft servos and 11.2 Hz with stiff ones. Extra motor inertia lowers the middle case from 6.7 to 5.1 Hz (*assumed*).
- A 6.7 Hz wobble takes 150 ms per swing, so three policy steps pass before one swing ends. The training model is kinematic and does not include this wobble.
- For a move to full J2 speed, the ramp takes 67 ms and leaves about 30 % less wobble than the old single-pulse start.
- The 50 Hz servo pulses are far above the slowest wobble. A wrist mode lands near 49 Hz with middle stiffness, so buzzing at the wrist is possible. Damping is unknown, so its size is not predicted.

**Power**

| Case | Battery current at 10.8 V |
|---|---|
| All six joints moving | 2.9 A |
| J1 and J2 stalled, the rest moving | 5.0 A |
| All seven servos stalled | 8.2 A, above the 5 A fuse and battery rating |

- An MG996R stall takes 2.5 A. Each has its own converter, good for about 2 A continuously and 3 A briefly.
- Stalling J4 and J5 together still takes 2.9 A. That converter can overheat if it lasts.
- One thin Dupont pair plus servo lead and contacts is about 0.33 Ω. It loses 0.8 V at stall, so the servo sees 5.2 V instead of 6.0 V. Doubling the Dupont wires cuts the loss to 0.5 V.
- The ESP32 runs from USB, so a servo supply dip does not reset it directly. The shared GND can still shift by about 0.4 V at stall.
- The 1000 µF capacitor covers only about 100 µs of a stall (0.25 V dip). It smooths spikes and cannot carry a stall.

**Heat**, in a 25 °C room with a simple two-part model (*assumed* values)

- Holding straight out for an hour: motor 48 °C, case 40 °C. PLA is safe.
- Stalled at 15 W: motor passes 130 °C after 139 s, case passes 55 °C after 167 s. The servos have no current sensing, so **the firmware cannot detect a stall**.

## 5. What this means for training

![Tip error](analysis/rl_transfer.png)

There are no joint encoders, so a policy never sees these errors. The test gives the servo model exactly the right angles for 400 random targets and measures what is left. Ranges are the ones randomised in `rl/env.py`.

| Case | Median (mm) | 90 % of targets below (mm) | Within 15 mm |
|---|---|---|---|
| Only sag | 3.1 | 7.3 | 100 % |
| Only gear play | 3.1 | 5.1 | 100 % |
| Only dead band | 1.7 | 3.2 | 100 % |
| Only calibration error, ±2° | 7.4 | 14.4 | 92 % |
| Everything | 8.8 | 18.1 | 82 % |
| Everything, sag compensation | 8.0 | 15.4 | 89 % |
| Everything, calibrated to ±0.5° | 5.9 | 11.0 | 97 % |
| Calibrated and sag compensation | 3.5 | 6.6 | 100 % |

- **Calibrate first.** It is the largest error and costs nothing.
- A policy scoring about 80 % in the randomised simulator may already be at the limit of the hardware, not of the training.
- Policies trained before this change should be retrained, because the servo model is different.
- To go much below 3.5 mm the arm needs feedback, such as a camera or joint encoders.

## Checks

| Check | Result |
|---|---|
| Automated tests | 23 of 23 pass, including the real ramp code from both sketches run on a PC |
| Firmware | ESP32 and Mega 2560 both compile |
| Meshes | 21 STLs, the URDF link meshes and both 3MF plates are watertight. Plate volume matches the STLs |
| Collisions | none in the joint sweeps, gripper sweep or 400 random poses |

## Measure these first

1. Servo stiffness and gear play, by hanging a weight and rocking each joint.
2. Current of one MG996R while it holds the arm straight out. The estimate is 0.65 A.
3. Case temperature after 10 minutes of holding. Stop if it nears 50 °C.
4. Voltage at the J2 servo while it starts a move.

Rebuild the numbers with `analysis/fea_links.py`, `analysis/arm_analysis.py` and `analysis/rl_transfer.py`, in that order. Raw results are the JSON files in [analysis](analysis).
