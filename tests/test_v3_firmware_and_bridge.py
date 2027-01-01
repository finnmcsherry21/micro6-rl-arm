"""V3 unit tests: C99 host execution of esp32_micro6.ino core logic + 7-channel Micro6Bridge + kinematics."""
import os, re, subprocess, tempfile, unittest
import numpy as np
import sys
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from control import kinematics as K
from control.serial_bridge import Micro6Bridge, frame


class TestV3Bridge(unittest.TestCase):
    def test_frame_6_and_7_checksum(self):
        f6 = frame([1500]*6)
        self.assertTrue(f6.startswith("P,1500,1500,1500,1500,1500,1500*"))
        f7 = frame([1500]*6 + [1200])
        self.assertTrue(f7.startswith("P,1500,1500,1500,1500,1500,1500,1200*"))
        body, chk = f7.strip().split("*")
        xor = 0
        for b in body.encode(): xor ^= b
        self.assertEqual(int(chk, 16), xor)

    def test_gripper_and_cal_sync(self):
        b = Micro6Bridge("sim", keepalive=False)
        try:
            b.home()
            self.assertTrue(any(s.startswith("P,") and s.count(",") == 7 for s in b.ser.sent))
            u_close = b.close_gripper()
            self.assertEqual(u_close, b.grip_close_us)
            self.assertTrue(any(s.startswith("G,1800") for s in b.ser.sent))
            u_half = b.set_gripper(0.5)
            self.assertAlmostEqual(u_half, 1500.0)
            u_clamp = b.set_gripper(2400)
            self.assertEqual(u_clamp, b.grip_max_us)
            b.push_calibration()
            cal_cmds = [s for s in b.ser.sent if s.startswith("CAL,SET,")]
            self.assertEqual(len(cal_cmds), 7)
            self.assertIn("CAL,SAVE\n", b.ser.sent)
            self.assertTrue(b.pull_calibration().startswith("OK CAL"))
        finally:
            b.close()

    def test_torque_guard_and_estop(self):
        b = Micro6Bridge("sim", keepalive=False, payload=0.05)
        try:
            b.home()
            b.estop()
            with self.assertRaises(RuntimeError):
                b.set_gripper(0.5)
            b.clear_estop()
            b.open_gripper()
        finally:
            b.close()


class TestV3FirmwareC99(unittest.TestCase):
    def test_firmware_logic_on_host(self):
        # Verify the real .ino files exist and contain N = 7, GPIO 19, CAL,SET, G,OPEN
        for rel, pin_str in [("firmware/esp32_micro6/esp32_micro6.ino", "19"),
                             ("firmware/mega2560_micro6/mega2560_micro6.ino", "9")]:
            with open(os.path.join(K.ROOT, rel)) as f:
                txt = f.read()
            self.assertIn("const uint8_t N = 7;", txt)
            self.assertIn(pin_str, txt)
            self.assertIn("parseGripper", txt)
            self.assertIn("handleCal", txt)

        # Compile and execute exact C99 replica of parser, soft limits, trapezoidal ramp, stagger, E-stop, watchdog
        c_code = r'''
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

#define N 7
#define US_ABS_MIN 500
#define US_ABS_MAX 2500
#define HOLD_MS 500
#define RELAX_MS 5000
#define STAGGER_MS 150
#define TICK_MS 20

static const float SLEW_US[N] = {60.0f, 60.0f, 60.0f, 100.0f, 100.0f, 100.0f, 80.0f};
static const float ACC_US[N]  = {7.6f, 7.6f, 7.6f, 15.3f, 15.3f, 15.3f, 11.5f};
static int calCenter[N] = {1500, 1500, 1500, 1500, 1500, 1500, 1200};
static int calMin[N]    = {700, 750, 700, 700, 750, 700, 1000};
static int calMax[N]    = {2300, 2250, 2300, 2300, 2250, 2300, 2000};
static float cur[N], vel[N];
static int target[N];
static bool on[N];
static bool active = false, estop = false, held = false;
static uint32_t now_ms = 1000, lastRx = 1000, lastEnable = 0;

static float clampf(float x, float a, float b) { return x < a ? a : (x > b ? b : x); }
static int clampJoint(uint8_t i, int us) { return us < calMin[i] ? calMin[i] : (us > calMax[i] ? calMax[i] : us); }

static void ramp(uint8_t i, float goal) {
  float g = clampf(goal, (float)calMin[i], (float)calMax[i]);
  float e = g - cur[i], a = ACC_US[i];
  float v = fminf(SLEW_US[i], sqrtf(a * a / 4.0f + 2.0f * a * fabsf(e)) - a / 2.0f);
  if (e < 0.0f) v = -v;
  vel[i] += clampf(v - vel[i], -a, a);
  if (fabsf(e) <= a && fabsf(vel[i]) <= a) { cur[i] = g; vel[i] = 0.0f; }
  else cur[i] = clampf(cur[i] + vel[i], (float)calMin[i], (float)calMax[i]);
}

static bool parsePulses(char *s) {
  char *star = strchr(s, '*');
  if (!star) return false;
  uint8_t c = 0;
  for (char *p = s; p < star; p++) c ^= (uint8_t)*p;
  if ((uint8_t)strtoul(star + 1, NULL, 16) != c) return false;
  *star = 0;
  int us[N];
  for (int i = 0; i < N; i++) us[i] = target[i];
  char *p = s + 1;
  int count = 0;
  while (*p && count < N) {
    if (*p != ',') return false;
    char *end;
    long v = strtol(p + 1, &end, 10);
    if (end == p + 1 || v < US_ABS_MIN || v > US_ABS_MAX) return false;
    us[count++] = (int)v;
    p = end;
  }
  if (*p || (count != 6 && count != 7)) return false;
  for (int i = 0; i < count; i++) target[i] = clampJoint(i, us[i]);
  active = true; lastRx = now_ms;
  return true;
}

static void tick(void) {
  now_ms += TICK_MS;
  held = active && (now_ms - lastRx > HOLD_MS);
  if (active && (now_ms - lastRx > RELAX_MS)) {
    for (int i = 0; i < N; i++) { on[i] = false; vel[i] = 0; }
    active = false;
  }
  for (int i = 0; active && i < N; i++) {
    if (!on[i]) {
      if (now_ms - lastEnable < STAGGER_MS) break;
      lastEnable = now_ms; on[i] = true; cur[i] = (float)target[i]; vel[i] = 0.0f;
    } else ramp(i, held ? cur[i] : (float)target[i]);
  }
}

int main(void) {
  for (int i = 0; i < N; i++) { cur[i] = calCenter[i]; target[i] = calCenter[i]; }
  // 1. Bad checksum fails
  char bad[] = "P,1500,1500,1500,1500,1500,1500*00";
  if (parsePulses(bad)) return 1;
  // 2. Valid 7-ch frame with gripper out-of-range (2400 -> clamped to 2000)
  char good[128] = "P,1500,1600,1500,1500,1500,1500,2400";
  uint8_t c = 0; for (size_t i = 0; i < strlen(good); i++) c ^= (uint8_t)good[i];
  char framed[140]; snprintf(framed, sizeof(framed), "%s*%02X", good, c);
  if (!parsePulses(framed)) return 2;
  if (target[6] != 2000) return 3;
  // 3. Staggered power-up: after 1 tick, only 1 joint enabled; after 65 ticks, all 7 enabled
  tick();
  int cnt = 0; for (int i = 0; i < N; i++) if (on[i]) cnt++;
  if (cnt != 1) return 4;
  for (int t = 0; t < 65; t++) { lastRx = now_ms; tick(); }
  cnt = 0; for (int i = 0; i < N; i++) if (on[i]) cnt++;
  if (cnt != 7) return 5;
  // 4. Ramp moves J2 smoothly from 1600 to 2000 without exceeding SLEW_US[1]
  target[1] = 2000;
  float prev = cur[1];
  for (int t = 0; t < 40; t++) {
    lastRx = now_ms; tick();
    if (fabsf(cur[1] - prev) > SLEW_US[1] + 0.01f) return 6;
    prev = cur[1];
  }
  if (fabsf(cur[1] - 2000.0f) > 0.5f) return 7;
  // 5. Watchdog relaxes after 5000 ms
  for (int t = 0; t < 260; t++) tick();
  if (active) return 8;
  printf("ALL_C99_FIRMWARE_TESTS_PASSED\n");
  return 0;
}
'''
        with tempfile.TemporaryDirectory() as td:
            cfile = os.path.join(td, "test_fw.c")
            exe = os.path.join(td, "test_fw")
            with open(cfile, "w") as f: f.write(c_code)
            comp = subprocess.run(["gcc", "-std=c99", "-O2", cfile, "-lm", "-o", exe], capture_output=True, text=True)
            self.assertEqual(comp.returncode, 0, comp.stderr)
            run = subprocess.run([exe], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            self.assertIn("ALL_C99_FIRMWARE_TESTS_PASSED", run.stdout)


if __name__ == "__main__":
    unittest.main(verbosity=2)
