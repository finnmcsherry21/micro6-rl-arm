# Micro6-RL Arm — V3 (Confidence-Pass Release)

Current passing version: **V3** (V1 and V2 files preserved intact).

![Assembly V2](CAD/Assembly_V2.png)
![V3 Calibration Jig](CAD/CalJig_V3.png)

## What Changed in V3
1. **Complete 7-Channel Firmware (ESP32 + Mega 2560):** Drives all 6 arm joints **plus the Gripper** (ESP32 GPIO 19, Mega D9), adds on-board NVS/EEPROM per-joint calibration & soft limits (`CAL,SET/GET/SAVE/RESET`), single-joint jog (`J`), gripper commands (`G,OPEN/CLOSE/<us>`), 150 ms staggered power-up across all 7 channels, 120 s hold thermal warning, and compiles cleanly with `arduino-cli` + passes C99 host unit tests.
2. **3D-Printable Calibration Jig (Plate 03):** `P_cal_zero_jig_V3` (base-registered upright slot, ≤ ±0.23° RSS) and `P_cal_angle_gauge_V3` (exact 0°/45°/60°/90° edges) + interactive 2-point calibration in `control/serial_bridge.py`. Cuts median 3D tip error from **7.95 mm (88% < 15 mm)** down to **2.79 mm (100% < 15 mm)**.
3. **Full 13-Domain Engineering Review (`docs/ANALYSIS_v3.md`):** 21/21 checks pass, including 40,000-pose payload torque sweep, two-mesh independent Q4 FEM on the gripper drive finger (Δdisp 1.07%, SF 18.8× vs PLA Z), MG996R 25T horn/spline & M2 bearing check, S-N fatigue, PLA creep, 6007 L10 bearing life, Euler buckling, worst-case/RSS tolerance stack-ups, cable bend radius/slack, FMEA, and 7-servo simultaneous-stall electrical/fuse coordination.
4. **Inventory-Verified BOM (`CAD/BOM_V3.csv`):** **$0.00 Buy** (every electronic component, servo, bearing, fastener, split lock washer, and clamp is already owned in Finn's hardware tracker; PLA printed on Bambu P2S).

## Key Files
| Deliverable | Path |
|---|---|
| Assembly STEP & Renders | `CAD/Micro6_Arm_Assembly_V2.step`, `CAD/Assembly_V2.png`, `CAD/Assembly_Exploded_V2.png` |
| V3 Calibration Jig CAD & Render | `CAD/Parts/P_cal_zero_jig_V3.step`, `CAD/Parts/P_cal_angle_gauge_V3.step`, `CAD/CalJig_V3.png` |
| Bambu P2S Print Plates (3MF) | `CAD/Micro6_Arm_Plate01_P2S_PLA_0.4_V2.3mf`, `Plate02...V2.3mf`, `CAD/Micro6_Arm_Plate03_CalJig_P2S_PLA_0.4_V3.3mf` |
| BOM (Inventory-Checked) | `CAD/BOM_V3.csv`, `CAD/BOM_unified.csv` |
| Wiring Diagram (Photo-Based V3) | `docs/wiring_to_mcu_V3.png`, `docs/wiring_to_mcu_V3.pdf` |
| V3 Engineering Analysis | `docs/ANALYSIS_v3.md`, `docs/ANALYSIS_v3.json`, `docs/analysis_v3_summary.png` |
| Firmware (7-Ch ESP32 & Mega) | `firmware/esp32_micro6/esp32_micro6.ino`, `firmware/mega2560_micro6/mega2560_micro6.ino` |
| Host Bridge & Calibration | `control/serial_bridge.py`, `config/calibration.json` |
| Guides & Checklists | `docs/assembly_guide.pdf`, `docs/PRINT_GUIDE_V3.md`, `docs/BRINGUP_CHECKLIST.md` |
