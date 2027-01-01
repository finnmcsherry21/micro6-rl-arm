# Micro6-RL V3 Firmware

Both sketches drive **all 7 servos** (J1–J6 + Gripper) directly at 50 Hz with no PCA9685.

## Pinout
| Channel | Joint | ESP32 DevKit V1 | Arduino Mega 2560 |
|---|---|---|---|
| 0 | J1 (MG996R, 6.0 V) | GPIO 13 | D2 |
| 1 | J2 (MG996R, 6.0 V) | GPIO 25 | D3 |
| 2 | J3 (MG996R, 6.0 V) | GPIO 26 | D5 |
| 3 | J4 (MS18, 5.2 V) | GPIO 27 | D6 |
| 4 | J5 (MS18, 5.2 V) | GPIO 32 | D7 |
| 5 | J6 (MS18, 5.2 V) | GPIO 33 | D8 |
| 6 | Gripper (MS18, 5.2 V) | GPIO 19 | D9 |
| E-stop | Momentary button to GND | GPIO 4 | D22 |
| VBAT (opt) | 5x10 kΩ divider | GPIO 34 | A0 |

## V3 Features
- **All 7 actuators**: 6-channel `P,u1..u6*XX` (backward compatible) and 7-channel `P,u1..u6,u7*XX`, plus `G,<us|OPEN|CLOSE>` and `J,<idx>,<us>`.
- **On-board NVS / EEPROM calibration & soft limits**: `CAL,GET`, `CAL,SET,<idx>,<ctr>,<min>,<max>`, `CAL,SAVE`, `CAL,RESET`. Clamping is enforced inside firmware on every command.
- **Safe power-up**: boots with all PWM outputs OFF; staggered soft enable (150 ms per joint, 1.05 s total) prevents inrush tripping the 5 A battery fuse.
- **Fault protection**: 5 ms debounced latched E-stop, 0.5 s HOLD / 5.0 s RELAX comms watchdog, optional 9.3 V low-battery latch, and 120 s continuous-hold thermal warning (`WARN_HOLD` in `?` status).

## Compile locally
```bash
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/esp32_micro6
arduino-cli compile --fqbn arduino:avr:mega firmware/mega2560_micro6
```
