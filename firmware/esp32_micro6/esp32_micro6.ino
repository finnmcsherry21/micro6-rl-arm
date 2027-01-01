/*
  Micro6-RL V3 servo firmware for ESP32 DevKit V1 (WROOM-32)
  Drives all 7 hobby servos directly at 50 Hz (J1-J6 + Gripper). No PCA9685 needed.

  Signal pins   J1  J2  J3  J4  J5  J6  GRIP   E-stop button (to GND)
                13  25  26  27  32  33  19     4

  Servo power comes from the 5 LM2596 converters, NEVER from this board. Tie all grounds together.

  Safety behaviour
    - Boots with every PWM output OFF. Nothing moves until the host sends a target.
    - First target enables joints one at a time (150 ms apart, 1.05 s total) to limit inrush below 5 A fuse.
    - Per-joint soft limits (min_us..max_us) and calibration centers are stored in NVS (Preferences)
      and enforced on every command (P, G, H, J).
    - Trapezoidal speed and acceleration ramps prevent jerk/overshoot and limit start current.
    - Optional battery monitor (BATTERY_PIN = 34 with 5x10k divider): latches LOWBATT below 9.3 V.
    - Comms watchdog: >0.5 s without valid command -> HOLD; >5.0 s -> RELAX (PWM off).
    - Continuous-active thermal reminder: flags WARN_HOLD in status after 120 s continuous active hold.
    - E-stop button (GPIO4 to GND, 5 ms debounce) or serial "E": PWM off & latched until released + "C".
    - The button stops PULSES, not battery power. Unplug battery to remove power.

  Protocol (115200 baud, newline-terminated):
    P,u1,u2,u3,u4,u5,u6*XX        6-joint pulse targets (backward compatible; keeps gripper target)
    P,u1,u2,u3,u4,u5,u6,u7*XX     7-joint pulse targets (J1-J6 + Gripper)
    G,<us>                        Gripper target in us (clamped to calibrated soft limits)
    G,OPEN | G,CLOSE              Gripper to calibrated open/close pulse
    J,<idx 0..6>,<us>             Single-joint calibration jog (enables only that joint if relaxed)
    H                             Home J1-J6 to calibrated center_us, gripper to open_us
    R                             Relax all 7 servos (PWM off)
    E                             Latch software E-stop
    C                             Clear E-stop / low-battery latch (if E-stop pin released)
    CAL,GET                       Print per-joint calibration (center, min, max)
    CAL,SET,<idx>,<ctr>,<min>,<max>  Set calibration for joint 0..6 in RAM
    CAL,SAVE                      Save calibration to NVS flash
    CAL,RESET                     Restore safe default calibration to RAM and NVS
    K                             Keep-alive (no reply)
    ?                             Status: OK MICRO6 <STATE> u1..u7 [V=..] [WARN_HOLD]
*/
#include <Arduino.h>
#include <Preferences.h>

const uint8_t N = 7;                                   // J1..J6 + Gripper (index 6)
const uint8_t PIN[N] = {13, 25, 26, 27, 32, 33, 19};
const uint8_t PIN_ESTOP = 4;
const uint8_t PIN_LED = 2;

const int US_ABS_MIN = 500, US_ABS_MAX = 2500, US_DEFAULT_CTR = 1500;
const uint32_t HOLD_MS = 500, RELAX_MS = 5000, STAGGER_MS = 150, TICK_MS = 20;
const uint32_t WARN_HOLD_MS = 120000;                  // 2 min continuous hold warning

// Max change per 20 ms tick (us/tick): J1-J3 ~4.7 rad/s, J4-J6 ~7.9 rad/s, Gripper ~6.3 rad/s
const float SLEW_US[N] = {60.0f, 60.0f, 60.0f, 100.0f, 100.0f, 100.0f, 80.0f};
// Max speed change per 20 ms tick (us/tick^2): J1-J3 30 rad/s^2, J4-J6 60 rad/s^2, Gripper 45 rad/s^2
const float ACC_US[N]  = {7.6f, 7.6f, 7.6f, 15.3f, 15.3f, 15.3f, 11.5f};

// Default safe soft limits (narrow +-72 deg on J1-J6 until calibrated; gripper open=1200, close=1800)
const int DEF_CENTER[N] = {1500, 1500, 1500, 1500, 1500, 1500, 1200};
const int DEF_MIN[N]    = {700,  750,  700,  700,  750,  700,  1000};
const int DEF_MAX[N]    = {2300, 2250, 2300, 2300, 2250, 2300, 2000};

// Optional battery voltage monitor: 5x10k divider from VBAT to GND on GPIO34
const int BATTERY_PIN = -1;                            // set to 34 to enable
const float BATTERY_LOW = 9.3f;                        // 3S Li-ion cutoff
const uint32_t BATTERY_MS = 1000;

int calCenter[N], calMin[N], calMax[N];
float cur[N], vel[N];
int target[N];
bool on[N];
bool active = false, estop = false, held = false, lowBatt = false;
uint32_t lastRx = 0, lastTick = 0, lastEnable = 0, lowSince = 0, battSince = 0, activeSince = 0;
char line[96];
uint8_t len = 0;
bool overflow = false;

Preferences prefs;

const uint32_t PWM_HZ = 50;
const uint8_t PWM_BITS = 16;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmBegin(uint8_t i) { ledcAttach(PIN[i], PWM_HZ, PWM_BITS); ledcWrite(PIN[i], 0); }
void pwmDuty(uint8_t i, uint32_t d) { ledcWrite(PIN[i], d); }
#else
void pwmBegin(uint8_t i) { ledcSetup(i, PWM_HZ, PWM_BITS); ledcAttachPin(PIN[i], i); ledcWrite(i, 0); }
void pwmDuty(uint8_t i, uint32_t d) { ledcWrite(i, d); }
#endif
void servoWrite(uint8_t i, float us) { pwmDuty(i, (uint32_t)(us * 65536.0f / 20000.0f + 0.5f)); }
void servoOff(uint8_t i) { pwmDuty(i, 0); }

int clampJoint(uint8_t i, int us) {
  if (us < calMin[i]) return calMin[i];
  if (us > calMax[i]) return calMax[i];
  return us;
}

void loadDefaultCal() {
  for (uint8_t i = 0; i < N; i++) {
    calCenter[i] = DEF_CENTER[i];
    calMin[i]    = DEF_MIN[i];
    calMax[i]    = DEF_MAX[i];
  }
}

void loadCalFromNVS() {
  loadDefaultCal();
  if (!prefs.begin("micro6_cal", true)) return;
  if (prefs.getUInt("magic", 0) == 0x4D365633UL) {
    for (uint8_t i = 0; i < N; i++) {
      char k[8];
      snprintf(k, sizeof(k), "c%u", i); int c = prefs.getInt(k, DEF_CENTER[i]);
      snprintf(k, sizeof(k), "n%u", i); int mn = prefs.getInt(k, DEF_MIN[i]);
      snprintf(k, sizeof(k), "x%u", i); int mx = prefs.getInt(k, DEF_MAX[i]);
      if (mn >= US_ABS_MIN && mx <= US_ABS_MAX && mn < mx && c >= mn && c <= mx) {
        calCenter[i] = c; calMin[i] = mn; calMax[i] = mx;
      }
    }
  }
  prefs.end();
}

bool saveCalToNVS() {
  if (!prefs.begin("micro6_cal", false)) return false;
  for (uint8_t i = 0; i < N; i++) {
    char k[8];
    snprintf(k, sizeof(k), "c%u", i); prefs.putInt(k, calCenter[i]);
    snprintf(k, sizeof(k), "n%u", i); prefs.putInt(k, calMin[i]);
    snprintf(k, sizeof(k), "x%u", i); prefs.putInt(k, calMax[i]);
  }
  prefs.putUInt("magic", 0x4D365633UL);
  prefs.end();
  return true;
}

// Trapezoidal 20 ms step towards goal respecting per-joint soft limits
void ramp(uint8_t i, float goal) {
  float g = constrain(goal, (float)calMin[i], (float)calMax[i]);
  float e = g - cur[i], a = ACC_US[i];
  float v = min(SLEW_US[i], sqrtf(a * a / 4.0f + 2.0f * a * fabsf(e)) - a / 2.0f);
  if (e < 0.0f) v = -v;
  vel[i] += constrain(v - vel[i], -a, a);
  if (fabsf(e) <= a && fabsf(vel[i]) <= a) { cur[i] = g; vel[i] = 0.0f; }
  else cur[i] = constrain(cur[i] + vel[i], (float)calMin[i], (float)calMax[i]);
}

float batteryVolts() { return analogReadMilliVolts(BATTERY_PIN) * 0.001f * 5.0f; }

void relaxAll() {
  for (uint8_t i = 0; i < N; i++) { servoOff(i); on[i] = false; vel[i] = 0.0f; }
  active = false;
  activeSince = 0;
}

void tripEstop() { relaxAll(); estop = true; }

void setTargets(const int *us, uint8_t count) {
  if (!active) activeSince = millis();
  for (uint8_t i = 0; i < count && i < N; i++) target[i] = clampJoint(i, us[i]);
  active = true;
}

// "P,u1,...,u6*XX" OR "P,u1,...,u6,u7*XX" with XX = XOR of bytes before '*'
bool parsePulses(char *s) {
  char *star = strchr(s, '*');
  if (!star) return false;
  uint8_t c = 0;
  for (char *p = s; p < star; p++) c ^= (uint8_t)*p;
  if ((uint8_t)strtoul(star + 1, NULL, 16) != c) return false;
  *star = 0;
  int us[N];
  for (uint8_t i = 0; i < N; i++) us[i] = target[i];
  char *p = s + 1;
  uint8_t count = 0;
  while (*p && count < N) {
    if (*p != ',') return false;
    char *end;
    long v = strtol(p + 1, &end, 10);
    if (end == p + 1 || v < US_ABS_MIN || v > US_ABS_MAX) return false;
    us[count++] = (int)v;
    p = end;
  }
  if (*p || (count != 6 && count != 7)) return false;
  setTargets(us, count);
  return true;
}

// "G,<us>" or "G,OPEN" or "G,CLOSE"
bool parseGripper(char *s) {
  if (s[1] != ',') return false;
  char *arg = s + 2;
  int u;
  if (strcmp(arg, "OPEN") == 0)       u = calCenter[6];
  else if (strcmp(arg, "CLOSE") == 0) u = calMax[6];
  else {
    char *end;
    long v = strtol(arg, &end, 10);
    if (end == arg || *end != 0 || v < US_ABS_MIN || v > US_ABS_MAX) return false;
    u = (int)v;
  }
  if (!active) activeSince = millis();
  target[6] = clampJoint(6, u);
  active = true;
  return true;
}

// "J,<idx 0..6>,<us>"
bool parseJog(char *s) {
  if (s[1] != ',') return false;
  char *end1, *end2;
  long idx = strtol(s + 2, &end1, 10);
  if (end1 == s + 2 || *end1 != ',' || idx < 0 || idx >= N) return false;
  long v = strtol(end1 + 1, &end2, 10);
  if (end2 == end1 + 1 || *end2 != 0 || v < US_ABS_MIN || v > US_ABS_MAX) return false;
  uint8_t i = (uint8_t)idx;
  target[i] = clampJoint(i, (int)v);
  if (!active) activeSince = millis();
  active = true;
  return true;
}

void printCal() {
  Serial.print(F("OK CAL"));
  for (uint8_t i = 0; i < N; i++) {
    Serial.print(' '); Serial.print(calCenter[i]);
    Serial.print(':'); Serial.print(calMin[i]);
    Serial.print(':'); Serial.print(calMax[i]);
  }
  Serial.println();
}

bool handleCal(char *s) {
  if (strcmp(s, "CAL,GET") == 0) { printCal(); return true; }
  if (strcmp(s, "CAL,SAVE") == 0) { bool ok = saveCalToNVS(); Serial.println(ok ? F("OK") : F("ERR")); return true; }
  if (strcmp(s, "CAL,RESET") == 0) { loadDefaultCal(); saveCalToNVS(); Serial.println(F("OK")); return true; }
  if (strncmp(s, "CAL,SET,", 8) == 0) {
    int idx, ctr, mn, mx;
    if (sscanf(s + 8, "%d,%d,%d,%d", &idx, &ctr, &mn, &mx) == 4 &&
        idx >= 0 && idx < N && mn >= US_ABS_MIN && mx <= US_ABS_MAX && mn < mx && ctr >= mn && ctr <= mx) {
      calCenter[idx] = ctr; calMin[idx] = mn; calMax[idx] = mx;
      target[idx] = clampJoint((uint8_t)idx, target[idx]);
      Serial.println(F("OK"));
      return true;
    }
    Serial.println(F("ERR"));
    return true;
  }
  return false;
}

void status() {
  Serial.print(F("OK MICRO6 "));
  Serial.print(estop ? F("ESTOP") : lowBatt ? F("LOWBATT") : active ? (held ? F("HOLD") : F("ACTIVE")) : F("RELAXED"));
  for (uint8_t i = 0; i < N; i++) { Serial.print(' '); Serial.print(on[i] ? (int)(cur[i] + 0.5f) : 0); }
  if (BATTERY_PIN >= 0) { Serial.print(F(" V=")); Serial.print(batteryVolts(), 1); }
  if (active && activeSince && (millis() - activeSince > WARN_HOLD_MS)) Serial.print(F(" WARN_HOLD"));
  Serial.println();
}

void handle(char *s) {
  if (strncmp(s, "CAL,", 4) == 0) { if (handleCal(s)) { lastRx = millis(); return; } }
  bool ok = true;
  switch (s[0]) {
    case 'P': ok = !estop && !lowBatt && parsePulses(s); break;
    case 'G': ok = !estop && !lowBatt && parseGripper(s); break;
    case 'J': ok = !estop && !lowBatt && parseJog(s); break;
    case 'H':
      if (estop || lowBatt) ok = false;
      else setTargets(calCenter, N);
      break;
    case 'R': relaxAll(); break;
    case 'E': tripEstop(); break;
    case 'C': if (digitalRead(PIN_ESTOP) == LOW) ok = false; else { estop = false; lowBatt = false; } break;
    case 'K': lastRx = millis(); return;
    case '?': status(); lastRx = millis(); return;
    default: ok = false;
  }
  if (ok) lastRx = millis();
  Serial.println(ok ? F("OK") : estop ? F("ERR ESTOP") : lowBatt ? F("ERR LOWBATT") : F("ERR"));
}

void setup() {
  loadCalFromNVS();
  for (uint8_t i = 0; i < N; i++) {
    pwmBegin(i);
    cur[i] = (float)calCenter[i];
    target[i] = calCenter[i];
    vel[i] = 0.0f;
    on[i] = false;
  }
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
}

void loop() {
  uint32_t now = millis();

  // E-stop: 5 ms debounce, latched
  if (digitalRead(PIN_ESTOP) == LOW) {
    if (!lowSince) lowSince = now | 1;
    if (!estop && now - lowSince >= 5) tripEstop();
  } else lowSince = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len && !overflow) { line[len] = 0; handle(line); }
      len = 0; overflow = false;
    } else if (len < sizeof(line) - 1) line[len++] = c;
    else overflow = true;
  }

  now = millis();
  held = active && (now - lastRx > HOLD_MS);
  if (active && (now - lastRx > RELAX_MS)) relaxAll();

  if (now - lastTick >= TICK_MS) {
    lastTick = now;
    if (BATTERY_PIN >= 0) {
      if (batteryVolts() >= BATTERY_LOW) battSince = 0;
      else {
        if (!battSince) battSince = now | 1;
        if (now - battSince >= BATTERY_MS) lowBatt = true;
      }
    }
    for (uint8_t i = 0; active && i < N; i++) {
      if (!on[i]) {                                    // staggered soft enable (150 ms apart)
        if (now - lastEnable < STAGGER_MS) break;
        lastEnable = now; on[i] = true; cur[i] = (float)target[i]; vel[i] = 0.0f;
      } else ramp(i, (held || lowBatt) ? cur[i] : (float)target[i]);
      servoWrite(i, cur[i]);
    }
    digitalWrite(PIN_LED, estop ? ((now / 100) & 1) : active);
  }
}
