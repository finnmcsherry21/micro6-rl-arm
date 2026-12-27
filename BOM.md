# Bill of materials

**Parts to buy: $0.00.** Every item below was checked against the parts inventory on December 27, 2026.

Two shop supplies were not found in the inventory. You may need them:

- **Solder**, if your LM2596 boards have bare pads instead of screw terminals.
- **Thicker hookup wire (18-22 AWG)** for servo power. Short, doubled Dupont wires are the no-cost option.

## Printed parts

| Part | Qty | PLA (g) | Notes |
|---|---|---|---|
| base_plate | 1 | 83.3 | base_link, PLA, 160x108x31 mm |
| base_housing | 1 | 74.4 | base_link, PLA, 104x104x56 mm |
| bearing_retainer | 1 | 12.1 | base_link, PLA, 88x88x3 mm |
| hub_keeper | 1 | 2.7 | link1, PLA, 39x39x3 mm |
| turntable | 1 | 22.9 | link1, PLA, 65x65x22 mm |
| shoulder_bracket | 1 | 19.2 | link1, PLA, 63x64x24 mm |
| upper_arm | 1 | 42.3 | link2, PLA, 141x61x24 mm |
| forearm | 1 | 14.7 | link3, PLA, 52x61x24 mm |
| wrist_bracket | 1 | 11.0 | link4, PLA, 53x32x22 mm |
| tool_bracket | 1 | 8.4 | link5, PLA, 43x44x20 mm |
| tool_flange | 1 | 1.9 | link6, PLA, 24x24x5 mm |
| gripper_palm | 1 | 3.7 | link6, PLA, 42x24x20 mm |
| gripper_finger_drive | 1 | 3.1 | link6, PLA, 26x54x7 mm |
| gripper_finger_idler | 1 | 3.2 | link6, PLA, 26x54x7 mm |
| gripper_bush | 1 | 0.5 | link6, PLA, 11x11x8 mm |
| idler_bush_m4_J2 | 1 | 1.0 | link1, PLA, 15x15x9 mm |
| idler_bush_m4_J3 | 1 | 1.0 | link2, PLA, 15x15x9 mm |
| idler_bush_m3_J5 | 1 | 0.5 | link4, PLA, 11x11x8 mm |
| coupon_bearing_ring | 1 | 9.8 | fit check, PLA, 69x69x13 mm |
| coupon_hub_plug | 1 | 4.4 | fit check, PLA, 35x35x13 mm |
| coupon_insert_and_servo | 1 | 13.5 | fit check, PLA, 96x40x8 mm |

Weights are estimates for 4 walls and 25 % gyroid. A PrusaSlicer check gave 197 g for plate 1 and 142 g for plate 2, 339 g in total.

## Servos and bearing

| Item | Need | Owned | To buy | Use |
|---|---|---|---|---|
| MG996R servo (with 25T horn and centre screw) | 3 | 8 | 0 | J1, J2, J3 |
| MS18 micro servo (with horn and centre screw) | 4 | 10 | 0 | J4, J5, J6, gripper |
| 6007 ball bearing 35x62x14 mm | 1 | 1 | 0 | J1 turntable |

## Electronics

| Item | Need | Owned | To buy | Use |
|---|---|---|---|---|
| ESP32 DevKit V1 Type-C | 1 | 1 | 0 | Controller (Mega 2560 firmware also included) |
| LM2596 buck converter | 5 | 5 | 0 | One per MG996R at 6.0 V, one for J4 and J5 at 5.2 V, one for J6 and the gripper at 5.2 V |
| 1000 uF 25 V capacitor | 5 | 10 | 0 | One on each LM2596 output |
| Battery, 9-12.6 V, 5 A | 1 | 1 | 0 | Servo power |
| DC barrel jack to wires | 1 | 1 | 0 | Battery lead |
| Inline blade fuse holder | 1 | 4 | 0 | At battery + |
| 5 A blade fuse | 1 | 5 | 0 | At battery + |
| Tactile push button | 1 | 5 | 0 | E-stop (stops pulses) |
| 830-point breadboard | 1 | 1 | 0 | ESP32 and signal wiring |
| 1:5 lever connector | 2 | 2 | 0 | 12 V + and GND split to five converters |
| 1:4 lever connector | 2 | 2 | 0 | 5.2 V rail and GND to J4, J5 and the ESP32 GND |
| 1:2 lever connector | 6 | 6 | 0 | Converter to MG996R power joints |
| 1:1 lever connector | 4 | 17 | 0 | Converter to J6 and gripper servo power joints |
| Dupont wire | 60 | 1000 | 0 | Signal, lead extensions, doubled short power runs |
| USB-A to USB-C cable | 1 | 1 | 0 | Laptop to ESP32 |

## Fasteners

| Item | Need | Owned | To buy | Use |
|---|---|---|---|---|
| M2x4 SHCS | 2 | 20 | 0 | Drive finger to its horn |
| M2x6 SHCS | 14 | 20 | 0 | Hub keeper, MS18 horns, gripper palm |
| M2x8 SHCS | 14 | 20 | 0 | MG996R horns (12), gripper servo (2) |
| M2x12 SHCS | 6 | 20 | 0 | MS18 flanges |
| M3x8 SHCS | 12 | 20 | 0 | Housing, retainer, shoulder bracket |
| M3x12 SHCS | 14 | 20 | 0 | MG996R flanges (12), J5 pivot (1), gripper pivot (1) |
| M4x14 SHCS | 2 | 20 | 0 | J2 and J3 pivots |
| M2 nut | 8 | 140 | 0 | MS18 flanges, gripper servo |
| M3 nut | 1 | 140 | 0 | J5 pivot |
| M4 nut | 2 | 220 | 0 | J2 and J3 pivots |
| M3 washer | 12 | 140 | 0 | Under MG996R flange screws |
| M2x4 insert (3.2 mm OD) | 8 | 30 | 0 | Turntable, tool flange |
| M3x4 insert (4.2 mm OD) | 8 | 30 | 0 | Base plate rim, turntable |
| M3x6 insert (4.2 mm OD) | 17 | 30 | 0 | Servo mounts, housing, gripper palm |

**Power note:** the four MS18s are split two and two. Three on one LM2596 could pull 4.35 A if they jam, and the board gives 3 A at most. J6 shares with the gripper because it carries almost no load. This uses all 5 boards, so there is no spare.

## Optional upgrades (not needed)

- 5 equal 10 kΩ resistors, for the low-battery check in the firmware (off by default).
- 6 V, 5 A or larger regulated supply, to replace the battery and the three 6.0 V converters.
- PCA9685 servo driver, if you later need the ESP32 pins for other things.
- Latching power switch rated 10 A, for an E-stop that really cuts servo power.
- AS5600 encoders (4 are in the inventory) for true joint feedback. They need diametric magnets and new brackets.
