# Micro6-RL

A small 6-axis servo arm with a two-finger gripper, for trying out reinforcement learning. It is 3D printed in PLA on two plates and uses only parts already on hand: **$0.00 of parts to buy**.

![Micro6-RL](renders/assembly_iso.png)

| | |
|---|---|
| Joints | 6: base yaw, shoulder, elbow, wrist roll, wrist pitch, tool roll |
| Servos | 3× MG996R (J1 to J3), 4× MS18 (J4 to J6 and the gripper) |
| Gripper | two geared fingers on one servo, jaws open 0 to about 50 mm, about 24 g |
| Reach | 307 mm from the shoulder to the grip point |
| Mass | about 0.72 kg in total, 0.32 kg moving |
| Payload | about 15 g at full stretch (2.0× margin at the shoulder) |
| Print | 2 plates, 339 g of PLA, about 12 h 15 min (estimate), no supports |
| Controller | ESP32 DevKit V1, or an Arduino Mega 2560 |

**Status:** designed and checked in software. It has not been printed or run yet. Print the fit coupon first. The firmware drives the six arm joints only; **the gripper is not driven yet**.

## Files

| What | Where |
|---|---|
| Assembly guide (16 pages, illustrated) | [docs/ASSEMBLY_GUIDE.pdf](docs/ASSEMBLY_GUIDE.pdf), [text version](docs/ASSEMBLY_GUIDE.md) |
| Print plates (3MF) | [plate 1](print/plate1_base_and_upper_arm.3mf), [plate 2](print/plate2_coupon_turret_and_wrist.3mf), [single STLs](print/stl) |
| STEP assembly and parts | [cad/micro6_arm_assembly.step](cad/micro6_arm_assembly.step), [cad/parts](cad/parts) |
| Bill of materials | [BOM.md](BOM.md), [BOM.csv](BOM.csv) |
| Robot model | [urdf/micro6_arm.urdf](urdf/micro6_arm.urdf) |
| RL environment, training, evaluation | [rl](rl) |
| Kinematics and serial control | [control](control) |
| Firmware | [ESP32](firmware/esp32_micro6/esp32_micro6.ino), [Mega 2560](firmware/mega2560_micro6/mega2560_micro6.ino) |
| Design notes and check results | [docs/DESIGN_NOTES.md](docs/DESIGN_NOTES.md) |
| Engineering analysis | [docs/ENGINEERING_ANALYSIS.md](docs/ENGINEERING_ANALYSIS.md), scripts in [analysis](analysis) |
| Renders | [three views](renders/assembly_ortho.png), [exploded](renders/assembly_exploded.png), [plates](renders/plate_layout.png) |

## Print

1. Open plate 2 in Bambu Studio, keep the three coupon parts and print only those.
2. Check the bearing, insert and servo fits (guide, step 1).
3. Print both plates: PLA Basic, 0.4 mm nozzle, 0.20 mm layers, 4 walls, 25 % gyroid, no supports, fan off for the first 3 layers. The 3MF files hold the parts and their positions, not these settings.

![Plates](renders/plate_layout.png)

## Wire and run

| Signal | J1 | J2 | J3 | J4 | J5 | J6 | E-stop to GND |
|---|---|---|---|---|---|---|---|
| ESP32 GPIO | 13 | 25 | 26 | 27 | 32 | 33 | 4 |
| Mega 2560 pin | 2 | 3 | 5 | 6 | 7 | 8 | 22 |

Battery, 5 A fuse, then five LM2596 converters: one each for J1, J2 and J3 at 6.0 V, one for J4 and J5 at 5.2 V, and one for J6 and the gripper at 5.2 V. GPIO19 on the ESP32 is reserved for the gripper signal. Each output gets a 1000 µF capacitor. Join all grounds.

```bash
python control/serial_bridge.py COM5 center      # before fitting any horn
python control/serial_bridge.py COM5 calibrate   # after assembly
python control/serial_bridge.py COM5 demo
```

**Safety**
- Clamp the base to the desk.
- Hold the arm upright before `home`. Servos jump to position on the first pulse.
- The E-stop button stops the servo pulses. It does not cut power: unplug the battery for that.
- The arm drops when the servos relax. The firmware holds after 0.5 s without a message from the laptop and relaxes after 5 s.

## Torque check

Worst case against gravity, gripper fitted, nothing in the jaws:

| Joint | Servo | Gravity torque (N·m) | Usable (N·m) | Safety factor |
|---|---|---|---|---|
| J1 | MG996R | 0 | 0.65 | vertical axis, no gravity load |
| J2 | MG996R | 0.281 | 0.65 | 2.3× |
| J3 | MG996R | 0.091 | 0.65 | 7.1× |
| J4 | MS18 | 0.023 | 0.10 | 4.4× |
| J5 | MS18 | 0.022 | 0.10 | 4.5× |
| J6 | MS18 | 0.002 | 0.10 | 61× |

"Usable" is a cautious figure for short moves, about 60 % of the sellers' stall torque. For holding still for minutes, use 0.43 N·m (40 %, an assumption): J2 then has a 1.5× margin with empty jaws, and about 40 g is the limit at full stretch. None of this is measured.

**[Engineering analysis](docs/ENGINEERING_ANALYSIS.md):** strength, sag, vibration, power, heat and what they mean for training.

## Software, for later

You can print and build the arm without any of this. A first version is in the repo for when you want it:

- `urdf/micro6_arm.urdf`: robot model for MuJoCo, PyBullet or Isaac.
- `rl/`: a Gymnasium reaching environment with training and evaluation scripts. No trained policy is included.
- `control/`: kinematics and the USB serial link to the arm.

```bash
pip install -r requirements.txt
python rl/train.py --algo ppo --steps 3000000 --envs 8
python rl/eval.py runs/NAME/policy.zip                       # add --sag-compensation once K.STIFFNESS is measured
```

## Rebuild and test

```bash
pip install -r requirements-dev.txt
python cad/generate_cad.py && python cad/make_plates.py && python urdf/generate_urdf.py
python cad/check_interference.py && python cad/render_all.py && python docs/build_guide.py
python -m pytest -q
python analysis/fea_links.py && python analysis/arm_analysis.py && python analysis/rl_transfer.py   # slow, about 10 min or more
```

All sizes live in `cad/model.py`. The CAD script writes `config/robot.json`, which the URDF, kinematics and RL environment all read.
