# Micro6-RL Arm V3 — Print Guide (Bambu P2S, PLA, 0.4 mm Nozzle)

## Printer & Material Settings
- **Printer:** Bambu Lab P2S (256 × 256 × 256 mm bed), 0.4 mm nozzle
- **Material:** Bambu PLA Basic (dried at 50 °C if humid; service limit 50 °C)
- **Layer height:** 0.20 mm (0.16 mm optional for gripper fingers)
- **Walls / Perimeters:** **4–5 walls** (1.8–2.25 mm) on all structural links & base; **3–4 walls** on calibration jigs
- **Infill:** **25% Gyroid** (never > 50% to avoid warping)
- **Top / Bottom layers:** 5 top, 5 bottom
- **Supports:** Minimal / None (all links have flat-top teardrops and 45° bed chamfers; Plate 03 requires **zero supports**)
- **Brim:** Painted mouse ears on sharp corners of `base_plate` and `P_cal_zero_jig_V3` if room < 20 °C
- **Seam:** Aligned on non-functional outer face (keep seams off bearing seats, bushings, and gripper gear teeth)

## Print Plates (3 Total)
1. **`CAD/Micro6_Arm_Plate01_P2S_PLA_0.4_V2.3mf`** — Base plate, base housing, bearing retainer, upper arm, shoulder bracket, forearm (~220 g PLA)
2. **`CAD/Micro6_Arm_Plate02_P2S_PLA_0.4_V2.3mf`** — Turntable, hub keeper, wrist/tool brackets, gripper palm & fingers, idler bushings, **3 fit coupons** (~115 g PLA)
3. **`CAD/Micro6_Arm_Plate03_CalJig_P2S_PLA_0.4_V3.3mf`** — `P_cal_zero_jig_V3` (44.4 g) + `P_cal_angle_gauge_V3` (15.9 g), 233 × 177 × 12 mm, **zero supports** (~60 g PLA, ~45 min)

## Print Order (Coupon First!)
1. Print the 3 calibration coupons from Plate 02 first (`P_coupon_bearing_ring_V2`, `P_coupon_hub_plug_V2`, `P_coupon_insert_and_servo_V2`).
2. Test-fit the 6007 bearing (62 mm OD / 35 mm ID), M3 (4.20 mm) & M2 (3.20 mm) heat-set inserts, and MG996R servo pocket. Dial **XY Hole Compensation** in Bambu Studio (typically +0.05 to +0.15 mm) — all CAD holes are at exact nominal size.
3. Print Plates 01, 02, and 03 with that calibrated filament profile.
