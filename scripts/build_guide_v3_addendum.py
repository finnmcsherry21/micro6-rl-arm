"""Generate IKEA-style V3 Addendum Page (Page 17) for Micro6-RL Assembly Guide and merge into assembly_guide_V3.pdf."""
import os, subprocess, textwrap
from reportlab.lib.pagesizes import letter
from reportlab.lib import colors
from reportlab.pdfgen import canvas

ROOT = "/workspace/micro6-rl-arm"
p17_pdf = os.path.join(ROOT, "docs", "assembly_guide_p17_V3.pdf")
c = canvas.Canvas(p17_pdf, pagesize=letter)
W, H = letter

c.setFillColor(colors.HexColor("#1b3a4b"))
c.rect(0, H - 64, W, 64, fill=1, stroke=0)
c.setFillColor(colors.white)
c.setFont("Helvetica-Bold", 17)
c.drawString(36, H - 34, "STEP 17 — V3 CALIBRATION JIG & 7-SERVO GRIPPER BRING-UP")
c.setFont("Helvetica", 9.5)
c.drawString(36, H - 52, "Micro6-RL Arm V3  |  Bambu P2S Plate 03 (PLA, 0 supports)  |  ESP32 GPIO 19 Gripper  |  Target Tip Error < 3.5 mm")

c.drawImage(os.path.join(ROOT, "CAD", "CalJig_V3.png"), 30, H - 290, width=270, height=195, preserveAspectRatio=True)
c.drawImage(os.path.join(ROOT, "docs", "analysis_v3_summary.png"), 312, H - 290, width=270, height=195, preserveAspectRatio=True)

y = H - 315
c.setFillColor(colors.HexColor("#111111"))
c.setFont("Helvetica-Bold", 11.5)
c.drawString(36, y, "V3 Calibration & First-Power-On Sequence (cuts tip error from 7.95 mm -> 2.79 mm)")
y -= 18
steps = [
    ("1.", "Print Plate 03 (Micro6_Arm_Plate03_CalJig_P2S_PLA_0.4_V3.3mf): Zero-Pose Frame + 0/45/60 deg Angle Gauge (~60 g PLA, zero supports)."),
    ("2.", "Power Pre-Check (servos unplugged): Verify 5 A fuse installed, LM2596 #1-#3 = 6.00 V, LM2596 #4-#5 = 5.20 V, doubled 26 AWG on J1-J3."),
    ("3.", "Flash V3 Firmware (firmware/esp32_micro6/esp32_micro6.ino): Drives all 7 servos (J1-J6 + Gripper on GPIO 19) with NVS soft limits."),
    ("4.", "Center Servos (horns OFF): Run  python control/serial_bridge.py COMx center  -> confirm 150 ms staggered enable; fit horns near neutral."),
    ("5.", "Clamp Base: Secure base_plate to desk using your 2 owned trigger clamps (prevents tipping: 0.17 N*m vs 0.27 N*m self-weight)."),
    ("6.", "Zero & 2-Point Calibrate: Clip P_cal_zero_jig_V3 on base_housing, run  python control/serial_bridge.py COMx calibrate  with z/x (+-1 us), then record + / - at +-45 deg using P_cal_angle_gauge_V3. Set gripper open (o) and close (c) stops; script flashes CAL,SAVE to ESP32 NVS."),
    ("7.", "Verify Gripper & Thermal: Run grip_open / grip_close / demo. Hold arm extended 10 min and verify J2 case < 50 C (PLA service limit)."),
]
for num, txt in steps:
    wrapped = textwrap.wrap(txt, width=95)
    for idx, line in enumerate(wrapped):
        if idx == 0:
            c.setFillColor(colors.HexColor("#1b3a4b"))
            c.setFont("Helvetica-Bold", 9.2)
            c.drawString(36, y, num)
        c.setFillColor(colors.HexColor("#222222"))
        c.setFont("Helvetica", 9.2)
        c.drawString(54, y, line)
        y -= 14
    y -= 4

y -= 8
c.setFillColor(colors.HexColor("#fff3cd"))
c.setStrokeColor(colors.HexColor("#e09f3e"))
c.roundRect(36, y - 62, W - 72, 68, 6, fill=1, stroke=1)
c.setFillColor(colors.HexColor("#7f4f24"))
c.setFont("Helvetica-Bold", 9.5)
c.drawString(48, y - 12, "SAFETY & HARDWARE NOTES (V3):")
c.setFont("Helvetica", 8.8)
notes = [
    "- Hardware E-stop button (GPIO 4) stops PWM pulses only; unplug battery to cut power. All-7 stall trips the 5 A fuse.",
    "- Use M3 flat + owned split lock washers on MG996R flanges. Keep torque guard ON for nylon horns (or use aluminum 25T).",
    "- All BOM parts are owned in tracker ($0.00 Buy). Print coupons first to tune Bambu P2S XY hole compensation.",
]
ny = y - 26
for n in notes:
    c.drawString(48, ny, n)
    ny -= 13

c.setFillColor(colors.HexColor("#666666"))
c.setFont("Helvetica", 8.5)
c.drawRightString(W - 36, 24, "Micro6-RL Arm V3  |  Page 17")
c.showPage()
c.save()

v2_arch = os.path.join(ROOT, "docs", "assembly_guide_v2_archive.pdf")
orig = os.path.join(ROOT, "docs", "assembly_guide.pdf")
v3_pdf = os.path.join(ROOT, "docs", "assembly_guide_V3.pdf")
subprocess.run(["pdfunite", v2_arch, p17_pdf, v3_pdf], check=True)
subprocess.run(["cp", v3_pdf, orig], check=True)
subprocess.run(["pdftoppm", "-png", "-r", "150", "-singlefile", p17_pdf, os.path.join(ROOT, "docs", "assembly_guide_p17")], check=True)
print("MERGED_OK:", v3_pdf)
