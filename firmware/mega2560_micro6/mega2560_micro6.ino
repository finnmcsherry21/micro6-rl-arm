/*
  Micro6-RL V3 servo firmware for Arduino Mega 2560
  Drives all 7 hobby servos directly at 50 Hz (J1-J6 + Gripper). No PCA9685 needed.

  Signal pins   J1  J2  J3  J4  J5  J6  GRIP   E-stop button (to GND)
                2   3   5   6   7   8   9      22

  Protocol matches ESP32 V3 firmware (115200 baud).
*/
#include <Arduino.h>
#include <Servo.h>
#include <EEPROM.h>

const uint8_t N = 7;
const uint8_t PIN[N] = {2, 3, 5, 6, 7, 8, 9};
const uint8_t PIN_ESTOP = 22;
const uint8_t PIN_LED = LED_BUILTIN;

const int US_ABS_MIN = 500, US_ABS_MAX = 2500;
const uint32_t HOLD_MS = 500, RELAX_MS = 5000, STAGGER_MS = 150, TICK_MS = 20;
const uint32_t WARN_HOLD_MS = 120000;
const float SLEW_US[N] = {60.0f, 60.0f, 60.0f, 100.0f, 100.0f, 100.0f, 80.0f};
const float ACC_US[N]  = {7.6f, 7.6f, 7.6f, 15.3f, 15.3f, 15.3f, 11.5f};

const int DEF_CENTER[N] = {1500, 1500, 1500, 1500, 1500, 1500, 1200};
const int DEF_MIN[N]    = {700,  750,  700,  700,  750,  700,  1000};
const int DEF_MAX[N]    = {2300, 2250, 2300, 2300, 2250, 2300, 2000};

const int BATTERY_PIN = -1;                            // A0 to enable
const float BATTERY_LOW = 9.3f;
const uint32_t BATTERY_MS = 1000;

struct CalStore { uint32_t magic; int center[N]; int mn[N]; int mx[N]; };

Servo sv[N];
int calCenter[N], calMin[N], calMax[N];
float cur[N], vel[N];
int target[N];
bool on[N];
bool active = false, estop = false, held = false, lowBatt = false;
uint32_t lastRx = 0, lastTick = 0, lastEnable = 0, lowSince = 0, battSince = 0, activeSince = 0;
char line[96];
uint8_t len = 0;
bool overflow = false;

int clampJoint(uint8_t i, int us) {
  if (us < calMin[i]) return calMin[i];
  if (us > calMax[i]) return calMax[i];
  return us;
}

void loadDefaultCal() {
  for (uint8_t i = 0; i < N; i++) {
    calCenter[i] = DEF_CENTER[i]; calMin[i] = DEF_MIN[i]; calMax[i] = DEF_MAX[i];
  }
}

void loadCalFromEEPROM() {
  loadDefaultCal();
  CalStore cs;
  EEPROM.get(0, cs);
  if (cs.magic == 0x4D365633UL) {
    for (uint8_t i = 0; i < N; i++) {
      if (cs.mn[i] >= US_ABS_MIN && cs.mx[i] <= US_ABS_MAX && cs.mn[i] < cs.mx[i] &&
          cs.center[i] >= cs.mn[i] && cs.center[i] <= cs.mx[i]) {
        calCenter[i] = cs.center[i]; calMin[i] = cs.mn[i]; calMax[i] = cs.mx[i];
      }
    }
  }
}

void saveCalToEEPROM() {
  CalStore cs;
  cs.magic = 0x4D365633UL;
  for (uint8_t i = 0; i < N; i++) { cs.center[i] = calCenter[i]; cs.mn[i] = calMin[i]; cs.mx[i] = calMax[i]; }
  EEPROM.put(0, cs);
}

void ramp(uint8_t i, float goal) {
  float g = constrain(goal, (float)calMin[i], (float)calMax[i]);
  float e = g - cur[i], a = ACC_US[i];
  float v = min(SLEW_US[i], sqrtf(a * a / 4.0f + 2.0f * a * fabsf(e)) - a / 2.0f);
  if (e < 0.0f) v = -v;
  vel[i] += constrain(v - vel[i], -a, a);
  if (fabsf(e) <= a && fabsf(vel[i]) <= a) { cur[i] = g; vel[i] = 0.0f; }
  else cur[i] = constrain(cur[i] + vel[i], (float)calMin[i], (float)calMax[i]);
}

float batteryVolts() { return analogRead(BATTERY_PIN) * (5.0f / 1023.0f) * 5.0f; }

void relaxAll() {
  for (uint8_t i = 0; i < N; i++) { if (sv[i].attached()) sv[i].detach(); on[i] = false; vel[i] = 0.0f; }
  active = false; activeSince = 0;
}

void tripEstop() { relaxAll(); estop = true; }

void setTargets(const int *us, uint8_t count) {
  if (!active) activeSince = millis();
  for (uint8_t i = 0; i < count && i < N; i++) target[i] = clampJoint(i, us[i]);
  active = true;
}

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

bool parseJog(char *s) {
  if (s[1] != ',') return false;
  char *end1, *end2;
  long idx = strtol(s + 2, &end1, 10);
  if (end1 == s + 2 || *end1 != ',' || idx < 0 || idx >= N) return false;
  long v = strtol(end1 + 1, &end2, 10);
  if (end2 == end1 + 1 || *end2 != 0 || v < US_ABS_MIN || v > US_ABS_MAX) return false;
  target[(uint8_t)idx] = clampJoint((uint8_t)idx, (int)v);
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
  if (strcmp(s, "CAL,SAVE") == 0) { saveCalToEEPROM(); Serial.println(F("OK")); return true; }
  if (strcmp(s, "CAL,RESET") == 0) { loadDefaultCal(); saveCalToEEPROM(); Serial.println(F("OK")); return true; }
  if (strncmp(s, "CAL,SET,", 8) == 0) {
    int idx, ctr, mn, mx;
    if (sscanf(s + 8, "%d,%d,%d,%d", &idx, &ctr, &mn, &mx) == 4 &&
        idx >= 0 && idx < N && mn >= US_ABS_MIN && mx <= US_ABS_MAX && mn < mx && ctr >= mn && ctr <= mx) {
      calCenter[idx] = ctr; calMin[idx] = mn; calMax[idx] = mx;
      target[idx] = clampJoint((uint8_t)idx, target[idx]);
      Serial.println(F("OK")); return true;
    }
    Serial.println(F("ERR")); return true;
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
    case 'H': if (estop || lowBatt) ok = false; else setTargets(calCenter, N); break;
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
  loadCalFromEEPROM();
  for (uint8_t i = 0; i < N; i++) { cur[i] = (float)calCenter[i]; target[i] = calCenter[i]; vel[i] = 0.0f; on[i] = false; }
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
}

void loop() {
  uint32_t now = millis();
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
      else { if (!battSince) battSince = now | 1; if (now - battSince >= BATTERY_MS) lowBatt = true; }
    }
    for (uint8_t i = 0; active && i < N; i++) {
      if (!on[i]) {
        if (now - lastEnable < STAGGER_MS) break;
        lastEnable = now; on[i] = true; cur[i] = (float)target[i]; vel[i] = 0.0f;
        sv[i].writeMicroseconds((int)cur[i]);
        sv[i].attach(PIN[i], US_ABS_MIN, US_ABS_MAX);
      } else {
        ramp(i, (held || lowBatt) ? cur[i] : (float)target[i]);
        sv[i].writeMicroseconds((int)(cur[i] + 0.5f));
      }
    }
    digitalWrite(PIN_LED, estop ? ((now / 100) & 1) : active);
  }
}
