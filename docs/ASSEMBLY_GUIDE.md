# Assembly guide

The illustrated version is [ASSEMBLY_GUIDE.pdf](ASSEMBLY_GUIDE.pdf). This page has the same steps in text.

**Center all seven servos to 90° before you screw any horn on.** Power one servo at a time and run `python control/serial_bridge.py PORT center`.

"Front" is the side with the small notch in the turntable rim, opposite the housing's lead slot.

## 1. Print the coupon first
Open plate 2, keep the three coupon parts and print only those.
- Drop the 6007 bearing into the ring. It stops at the step that fits: 62.3 at the top, then 62.2, 62.1 and 62.0 mm. The CAD uses 62.1.
- Slide the plug into the bearing bore: 34.7, 34.8, 34.9, 35.0 mm. The CAD uses 34.9.
- Test M3 inserts in the 4.1, 4.2 and 4.3 mm holes, and M2 inserts in the 3.1, 3.2 and 3.3 mm holes. The CAD uses the insert diameter, 4.2 and 3.2. If they sit loose or bulge, tune XY hole compensation in Bambu Studio.
- Pass an MG996R and an MS18 body through their windows.

If a fit is off, change `FIT` in `cad/model.py` and rerun `cad/generate_cad.py` and `cad/make_plates.py`.

## 2. Inserts and nuts
| Part | Fit |
|---|---|
| Base plate | 4× M3×6 in the posts, 4× M3×4 around them |
| Base housing | 4× M3×6 in the top rim |
| Turntable | 4× M2×4 in the hub end, 4× M3×4 in the top face |
| Shoulder bracket, upper arm | 4× M3×6 and one M4 nut each |
| Wrist bracket | 2× M2 nut from the side, one M3 nut |
| Tool flange | 4× M2×4 |
| Gripper palm | 1× M3×6 in the round post |

## 3. Base, 6007 bearing and J1 servo
1. Put the J1 servo between the posts, lead through the tunnel. Fit 4× M3×12 with washers, then the horn.
2. Slide the retainer over the turntable hub. Press the bearing on, pushing on the inner ring. Lock it with the hub keeper and 4× M2×6.
3. Press the bearing into the housing, pushing on the outer ring. Fit the retainer with 4× M3×8.
4. Lower the housing onto the plate with its slot over the lead. Fit 4× M3×8.
5. Check that the turntable spins freely. Line its slots up with the horn holes and fit 4× M2×8 through the turntable into the horn.

## 4. Shoulder bracket and J2 servo
Bolt the bracket to the turntable with 4× M3×8. Seen from the front, its closed wall is on the left. Slide the servo in sideways with the shaft at the top. Fit 4× M3×12 with washers, then the horn.

## 5. Upper arm and J3 servo
Slide the arm down over the J2 servo. Push an M4 bush through the plain ear and tighten an M4×14 fully: the arm turns on the bush. Fit 4× M2×8 into the horn. Mount the J3 servo the same way as J2.

## 6. Forearm and J4 servo
Join the forearm to J3 exactly as in step 5. Thread the J4 lead through the deck, drop the servo in and fit 2× M2×12 with nuts below. Fit the horn.

## 7. Wrist, J5 and J6
1. Screw the wrist bracket to the J4 horn with 2× M2×6 and the horn's centre screw.
2. Slide the J5 servo in. Fit 2× M2×12, then the horn.
3. Slide the tool bracket over J5. Fit the M3 bush, the M3×12 pivot and 2× M2×6 into the horn.
4. Drop J6 in from above with 2× M2×12 and nuts. Fit the horn and the tool flange (2× M2×6).
5. Leave a loose loop of lead at every joint and turn each joint by hand through its range.

## 8. Gripper
1. Screw the palm to the tool flange with 4× M2×6.
2. Push the MS18 in from behind, shaft opposite the insert. Fit 2× M2×8 with nuts on the back.
3. Center the servo: plug it into the J6 pin and run `center`. Fit the double-arm horn upright, in line with the finger, with its centre screw.
4. Hold both fingers with the tips together and the teeth meshed. Push them on as a pair; the horn drops into the slot in the drive finger.
5. Fit 2× M2×4 into the horn. Fit the bush and M3×12 on the idler finger. It must still swing freely.
6. Move the jaws by hand. The tips touch when closed and are about 50 mm apart when open.

## 9. Route the wires down the arm
All leads run down the back of the arm, on the bush side.
- Extend each servo lead with Dupont wires first, same colour to same colour, and tape every joint. Label both ends.
- Tie the bundle at seven points: gripper palm, tool bracket, wrist bracket, forearm, upper arm, shoulder bracket and the base plate behind the rear slot. Use zip ties or electrical tape, and never tie across a joint.
- Leave 40 mm of spare wire at each of J2 to J6, and about 150 mm at J1.
- The arm wires cannot pass through the bearing. They hang outside in the J1 loop. Only the J1 servo lead uses the rear slot.
- Bend every joint by hand. No loop may pull tight.

## 10 and 11. Power and signal wires
Red is +, black or brown is GND, orange is signal. Check the MS18 colours first.

| Signal | J1 | J2 | J3 | J4 | J5 | J6 | E-stop to GND |
|---|---|---|---|---|---|---|---|
| ESP32 GPIO | 13 | 25 | 26 | 27 | 32 | 33 | 4 |
| Mega 2560 pin | 2 | 3 | 5 | 6 | 7 | 8 | 22 |

- Battery + goes through the 5 A fuse, then splits to five LM2596 boards. Battery − splits the same way.
- J1, J2 and J3 each get their own LM2596 at 6.0 V. J4 and J5 share one at 5.2 V. J6 and the gripper share the last one at 5.2 V, with two wires on each OUT pad and one 1:1 lever connector per wire.
- The gripper signal goes to ESP32 GPIO19. The current firmware drives J1 to J6 only, so the jaws do not move yet.
- Set every output with the multimeter before connecting a servo.
- Put a 1000 µF capacitor on each board's OUT pads, stripe to OUT−.
- With only four boards, leave the gripper off, or put all four MS18s on one 5.2 V board. If they jam together they pull about 5.8 A, twice what the board can give, and the wrist can reset.
- Wire the E-stop button from GPIO4 to GND, using two diagonal legs.
- Join converter GND to ESP32 GND. Power the ESP32 from the laptop's USB only.
- Double the power wires: + and GND for each MG996R. One thin Dupont pair loses about 0.8 V when a servo stalls.
- Optional battery check: five equal 10 kΩ resistors in series from battery + to GND, with the top of the last one (next to GND) to GPIO34 (A0 on the Mega). Set BATTERY_PIN in the firmware. The arm then stops moving below 9.3 V.
- Do not use the bare-lead mains cord.

## 12. First power-up
1. Flash `firmware/esp32_micro6` (board: DOIT ESP32 DEVKIT V1).
2. Clamp the base and hold the arm straight up. The first pulse makes the servos jump to centre.
3. Run `python control/serial_bridge.py PORT home` and press the button. The arm must go limp.
4. Run `python control/serial_bridge.py PORT calibrate` and set 0°, scale and end stops for each joint. Aim for 0.5° or better: calibration is the largest single source of tip error.
5. Run `python control/serial_bridge.py PORT demo`.

## Pages
![Page 1](pages/page-01.png)
![Page 2](pages/page-02.png)
![Page 3](pages/page-03.png)
![Page 4](pages/page-04.png)
![Page 5](pages/page-05.png)
![Page 6](pages/page-06.png)
![Page 7](pages/page-07.png)
![Page 8](pages/page-08.png)
![Page 9](pages/page-09.png)
![Page 10](pages/page-10.png)
![Page 11](pages/page-11.png)
![Page 12](pages/page-12.png)
![Page 13](pages/page-13.png)
![Page 14](pages/page-14.png)
![Page 15](pages/page-15.png)
![Page 16](pages/page-16.png)
