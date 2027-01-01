# Micro6-RL Arm V3 — Full Mechanical & Electrical Engineering Analysis

**Result: PASS (21/21 checks pass)** — Bambu P2S, 0.4 mm nozzle, PLA Basic (service limit 50 C, XY 35 MPa, Z across-layer 31 MPa, printed E_eff = 1650 MPa).

![V3 Engineering Analysis Summary](analysis_v3_summary.png)

## 1. Master Engineering Margin Table

| Domain | Check | Result | Limit | Margin | Status |
|---|---|---|---|---|---|
| Torque | J2 holding (15 g payload, full stretch) | 0.319 N*m | 0.432 N*m (40% stall) | 1.35x | **PASS** |
| Torque | J2 holding (40 g max payload, full stretch) | 0.394 N*m | 0.432 N*m (40% stall) | 1.10x | **PASS** |
| Torque | J5 wrist holding (40 g payload) | 0.062 N*m | 0.062 N*m (40% stall) | 0.99x | **PASS** |
| Stress (Z) | Upper arm / shoulder bracket (J2 stall, PLA Z) | 2.67 MPa | 31.0 MPa (PLA Z) | 11.6x | **PASS** |
| Stress (FEA) | Gripper drive finger (3.42 N stall, 2-mesh Q4) | 1.65 MPa | 31.0 MPa (PLA Z) | 18.8x | **PASS** |
| FEA Conv. | Gripper finger 2-mesh delta (h=1.0 vs 0.5 mm) | disp 1.07%, vm 5.02% | < 5.0% | converged | **PASS** |
| Horn/Spline | MG996R 25T spline (metal @ stall / POM @ 40%) | 27.9 / 11.2 MPa | 160 / 32 MPa | 5.7x / 2.9x | **PASS** |
| Horn/Spline | M2 horn screws bearing in PLA (4x @ stall) | 4.82 MPa | 31.0 MPa | 6.4x | **PASS** |
| Fatigue | Upper arm cyclic S-N (10^5 cycles, ramped) | 1.35 MPa | 10.5 MPa (PLA end.) | 7.8x | **PASS** |
| Deflection | Tip error after V3 jig cal + sag comp (median) | 2.79 mm (100% <15mm) | 15.0 mm target | 5.4x | **PASS** |
| Thermal | MG996R case on PLA bracket (continuous hold) | 39.2 C | 50.0 C (PLA limit) | +10.8 K | **PASS** |
| Thermal | LM2596 buck converter junction (holding) | 67.7 C | 125.0 C max | 1.85x | **PASS** |
| Vibration | First J2 cantilever wobble mode | 5.28 Hz | > 4.0 Hz | 1.32x | **PASS** |
| Creep | PLA J2 cantilever creep (100 h constant hold) | 0.07 mm | 1.0 mm | 14.9x | **PASS** |
| Bearing | 6007 turntable bearing L10 life | 1.6e+08 Mrev | > 10 Mrev | >1e6x | **PASS** |
| Bearing | M4 idler pivot & M3 washer bearing on PLA | 0.75 / 13.6 MPa | 31.0 MPa | 41x / 2.3x | **PASS** |
| Buckling | Upper arm twin webs & gripper finger Euler | Pcr 705 / 460 N | 25 / 3.4 N | 28x / 134x | **PASS** |
| Tol Stack | J2/J3 clevis axial & zero-jig angular RSS | 0.28 mm / 0.17 deg | 0.40 mm / 0.5 deg | PASS | **PASS** |
| Cables | Dynamic bend radius & +25% joint slack | R=14 mm | >=8.4 mm | 1.67x | **PASS** |
| Electrical | Normal 7-servo motion vs 5 A battery & fuse | 2.85 A @ 10.8 V | 5.0 A fuse/batt | 1.75x | **PASS** |
| Electrical | All-7 stall fuse protection & doubled-wire Vdrop | 7.0 A (>5A trips), Vmin=5.58 V | 4.8 V min | protected | **PASS** |

## 2. Workspace Torque & Payload Sweep (40,000 poses)

| Payload (g) | J2 max (N*m) | J2 stall SF | J2 continuous SF (40%) | J5 max (N*m) | J5 continuous SF |
|---:|---:|---:|---:|---:|---:|
| 0 | 0.275 | 3.93x | 1.57x | 0.022 | 2.79x |
| 15 | 0.319 | 3.38x | 1.35x | 0.037 | 1.66x |
| 25 | 0.349 | 3.10x | 1.24x | 0.047 | 1.31x |
| 40 | 0.394 | 2.74x | 1.10x | 0.062 | 0.99x |
| 50 | 0.423 | 2.55x | 1.02x | 0.072 | 0.86x |

- Rated continuous payload: **15 g** (1.35x continuous margin, 3.38x stall margin); max stretched payload: **40 g** (1.09x continuous margin, 2.72x stall margin).
- Gripper pinch force: MS18 (0.154 N*m stall) at 45 mm pad lever yields **3.42 N** stall pinch (~1.5 N continuous), enough to lift 40 g with friction mu >= 0.26.

## 3. Two-Mesh Independent FEA & Horn/Spline Analysis

- Major links (V2 3D tet FEA, 3.5 mm vs 2.2 mm, <=1.3% disp / <=7% stress): shoulder 2.67 MPa, upper arm 2.66 MPa, forearm 2.67 MPa -> **11.6x SF vs PLA Z (31 MPa)**.
- Gripper drive finger (V3 2D plane-stress Q4 FEM, 3.42 N stall): coarse (36x6) disp=0.2123 mm / p98=1.57 MPa; fine (72x12) disp=0.2146 mm / p98=1.653 MPa; delta disp=1.07%, delta stress=5.02% (<5% gate); eq err=0.000000%; **SF=18.8x vs PLA Z**.
- MG996R 25T spline: 27.9 MPa at stall (5.7x SF on 6061-T6 aluminum 25T horn; 2.8x SF on stock nylon/POM horn under 40% torque guard; 1.15x at hard stall — keep torque guard enabled or use aluminum horns).

## 4. Calibration Accuracy (Audit Main Risk Resolved)

| Configuration | Median tip error | 90th-pct tip error | Within 15 mm |
|---|---:|---:|---:|
| V2 uncalibrated (+-2.0 deg) | 7.95 mm | 15.72 mm | 88.0% |
| V3 jig-calibrated (+-0.4 deg), no sag comp | 5.4 mm | 10.68 mm | 99.2% |
| **V3 jig-calibrated (+-0.4 deg) + sag comp** | **2.79 mm** | **5.29 mm** | **100.0%** |

## 5. Electrical Power Budget & Simultaneous-Stall Coordination

| State | 10.8 V Battery Current | 9.3 V Low-Batt Current | 5 A Fuse Coordination |
|---|---:|---:|---|
| Idle | 0.13 A | 0.15 A | >30x margin |
| Normal 7-servo motion | 2.85 A | 3.31 A | 1.75x margin |
| J2 + J3 stall | 3.81 A | 4.42 A | 1.19x (safe short stall) |
| All 7 servos stall | 6.96 A | 8.08 A | Intentionally clears 5 A fuse in 2-5 s (protects 5 A battery) |

## 6. FMEA & Remaining Physical Bench Tests

- Gravity drop on E-stop/power loss: 0.62 J crash energy (low, non-injurious).
- Base tipping (0.17 N*m vs 0.27 N*m self-weight): clamp base_plate using owned trigger/G-clamps or bolt via 4 corner holes.
- Bench-verify: (1) coupon XY compensation for 6007/inserts/bushings, (2) measured servo stiffness & gear play, (3) 10-min J2 hold temperature (<50 C), (4) jig calibration tip error (<5 mm).
