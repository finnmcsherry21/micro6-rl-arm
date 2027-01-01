# Micro6-RL Arm V3 — Bring-Up & First-Power-On Checklist

Follow in order. **Never plug a servo into an unverified LM2596 buck converter.**

## 1. Bench Power Pre-Check (Servos & ESP32 Disconnected)
- [ ] Verify 5 A blade fuse is installed in the inline holder on battery `+`.
- [ ] Verify 1000 µF 25 V capacitors are wired with correct polarity (stripe = GND) on all 5 LM2596 outputs.
- [ ] Verify J1–J3 6.0 V servo power runs use **doubled 26 AWG Dupont wires** (or 22 AWG) to keep stall voltage drop ≤ 0.42 V.
- [ ] Connect 12 V battery (KBT12-52A-01). Measure with multimeter:
  - [ ] **TP1 (VBAT):** 9.5–12.6 V
  - [ ] **LM2596 #1, #2, #3 (J1, J2, J3):** trim potentiometers to **6.00 V ± 0.05 V**
  - [ ] **LM2596 #4 (J4+J5) & #5 (J6+Gripper):** trim potentiometers to **5.20 V ± 0.05 V**
- [ ] Disconnect battery.

## 2. Firmware Flash & Logic Verification (USB Only, Battery Off)
- [ ] Flash `firmware/esp32_micro6/esp32_micro6.ino` via Arduino IDE or `arduino-cli upload --fqbn esp32:esp32:esp32 -p <PORT> firmware/esp32_micro6`.
- [ ] Open serial at 115200 baud, send `?` → confirm `OK MICRO6 RELAXED 0 0 0 0 0 0 0`.
- [ ] Press hardware E-stop button (GPIO 4) → send `?` → confirm `OK MICRO6 ESTOP ...`. Release button, send `C` → confirm `OK`.
- [ ] Verify common GND continuity between ESP32 GND and LM2596 GND bus.

## 3. Servo Centering (Horns OFF)
- [ ] Connect all 7 servo power & signal leads per `docs/wiring_to_mcu_V3.png` (Gripper = **GPIO 19**).
- [ ] Connect battery. Confirm all 7 servos remain quiet/limp at boot (PWM OFF).
- [ ] Run `python control/serial_bridge.py <PORT> center` → verify servos enable one by one (150 ms stagger, ~1.05 s total) without tripping the 5 A fuse.
- [ ] Press Enter to relax, disconnect battery, and install horns near neutral.

## 4. Base Clamping & V3 Jig Calibration
- [ ] Clamp `base_plate` firmly to the desk using the 2 owned trigger clamps (or bolt via the 4 corner holes).
- [ ] Clip `P_cal_zero_jig_V3` onto the Ø104 mm `base_housing` top rim.
- [ ] Run `python control/serial_bridge.py <PORT> calibrate`:
  - [ ] Jog J1–J3 with fine `z/x` (±1 µs) until the shoulder bracket & upper arm sit flush in the 24.6 mm zero-jig slot → press `0`.
  - [ ] Use `P_cal_angle_gauge_V3` (45° & 60° edges) to record `+` (+45°) and `-` (-45°) for J1–J6 → automatic 2-point fit for `center_us`, `us_per_rad`, and `sign`.
  - [ ] Set gripper `o` (open) and `c` (closed, stop just before jaw stall!) → press `n` to save `config/calibration.json` and flash NVS (`CAL,SAVE`).

## 5. First Motion, Gripper & Thermal Check
- [ ] Run `python control/serial_bridge.py <PORT> grip_open` and `grip_close` → verify smooth jaw travel with no buzzing.
- [ ] Run `python control/serial_bridge.py <PORT> demo` (arm sweeps workspace, closes/opens gripper, returns home).
- [ ] **Thermal bench test:** Hold arm extended for 10 min; measure J2 MG996R case temperature with IR thermometer or finger check — abort if > 50 °C.
- [ ] **Stiffness test:** Hang a 20 g weight at the jaws, measure vertical drop in mm, and update `STIFFNESS` in `control/kinematics.py` to enable sag compensation (target < 3.5 mm median tip error).
