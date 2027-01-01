/*
  Micro6-RL servo firmware for ESP32 DevKit V1 (WROOM-32)
  Drives six hobby servos directly at 50 Hz. No PCA9685 needed.

  Signal pins   J1  J2  J3  J4  J5  J6   E-stop button (to GND)
                13  25  26  27  32  33   4

  Servo power comes from the LM2596 converters, NEVER from this board. Tie all grounds together.

  Safety behaviour
    - Boots with every PWM output OFF. Nothing moves until the host sends a target.
    - The first target switches joints on one at a time (150 ms apart) to limit inrush.
    - Speed and acceleration are both limited, so a bad packet cannot snap the arm and starts draw less current.
    - Optional battery check (see BATTERY_PIN): on a low battery the arm stops where it is and ignores new targets.
    - No valid line for 0.5 s: hold position. For 5 s: relax (PWM off).
    - E-stop button or "E": PWM off and latched until the button is released and "C" is sent.
    - The button stops the PULSES, not the power. Unplug the battery to remove power.

  Protocol, 115200 baud: see control/serial_bridge.py
*/
#include <Arduino.h>

const uint8_t N = 6;
const uint8_t PIN[N] = {13, 25, 26, 27, 32, 33};
const uint8_t PIN_ESTOP = 4;
const uint8_t PIN_LED = 2;
const int US_MIN = 500, US_MAX = 2500, US_CENTER = 1500;
const uint32_t HOLD_MS = 500, RELAX_MS = 5000, STAGGER_MS = 150, TICK_MS = 20;
const float SLEW_US[N] = {60, 60, 60, 100, 100, 100};   // max change per 20 ms tick (about 4.7 / 7.9 rad/s)

const float ACC_US[N] = {7.6, 7.6, 7.6, 15.3, 15.3, 15.3};   // max speed change per tick (30 / 60 rad/s^2)

// Battery check, off by default. Five equal resistors (10 k each) in series from battery + to GND;
// the pin goes to the top of the resistor next to GND, so it sees one fifth of the battery voltage.
const int BATTERY_PIN = -1;                // 34 (GPIO34) to switch it on
const float BATTERY_LOW = 9.3;             // volts, for a 3-cell pack
const uint32_t BATTERY_MS = 1000;

float cur[N], vel[N];
int target[N];
bool on[N];
bool active = false, estop = false, held = false, lowBatt = false;
uint32_t lastRx = 0, lastTick = 0, lastEnable = 0, lowSince = 0, battSince = 0;
char line[72];
uint8_t len = 0;
bool overflow = false;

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

// One 20 ms step towards goal: speeds up, cruises and slows down in time to stop on it.
void ramp(uint8_t i, float goal) {
  float e = goal - cur[i], a = ACC_US[i];
  float v = min(SLEW_US[i], sqrtf(a * a / 4 + 2 * a * fabsf(e)) - a / 2);
  if (e < 0) v = -v;
  vel[i] += constrain(v - vel[i], -a, a);
  if (fabsf(e) <= a && fabsf(vel[i]) <= a) { cur[i] = goal; vel[i] = 0; }
  else cur[i] = constrain(cur[i] + vel[i], (float)US_MIN, (float)US_MAX);
}

float batteryVolts() { return analogReadMilliVolts(BATTERY_PIN) * 0.001f * 5.0f; }

void relaxAll() {
  for (uint8_t i = 0; i < N; i++) { servoOff(i); on[i] = false; vel[i] = 0; }
  active = false;
}

void tripEstop() { relaxAll(); estop = true; }

void setTargets(const int *us) {
  for (uint8_t i = 0; i < N; i++) target[i] = constrain(us[i], US_MIN, US_MAX);
  active = true;
}

// "P,us1,...,us6*XX" with XX = XOR of every byte before '*'
bool parsePulses(char *s) {
  char *star = strchr(s, '*');
  if (!star) return false;
  uint8_t c = 0;
  for (char *p = s; p < star; p++) c ^= (uint8_t)*p;
  if ((uint8_t)strtoul(star + 1, NULL, 16) != c) return false;
  *star = 0;
  int us[N];
  char *p = s + 1;
  for (uint8_t i = 0; i < N; i++) {
    if (*p != ',') return false;
    char *end;
    long v = strtol(p + 1, &end, 10);
    if (end == p + 1 || v < US_MIN || v > US_MAX) return false;
    us[i] = (int)v;
    p = end;
  }
  if (*p) return false;
  setTargets(us);
  return true;
}

void status() {
  Serial.print(F("OK MICRO6 "));
  Serial.print(estop ? F("ESTOP") : lowBatt ? F("LOWBATT") : active ? (held ? F("HOLD") : F("ACTIVE")) : F("RELAXED"));
  for (uint8_t i = 0; i < N; i++) { Serial.print(' '); Serial.print(on[i] ? (int)cur[i] : 0); }
  if (BATTERY_PIN >= 0) { Serial.print(F(" V=")); Serial.print(batteryVolts(), 1); }
  Serial.println();
}

void handle(char *s) {
  bool ok = true;
  switch (s[0]) {
    case 'P': ok = !estop && !lowBatt && parsePulses(s); break;
    case 'H': if (estop || lowBatt) ok = false; else { int u[N]; for (uint8_t i = 0; i < N; i++) u[i] = US_CENTER; setTargets(u); } break;
    case 'R': relaxAll(); break;
    case 'E': tripEstop(); break;
    case 'C': if (digitalRead(PIN_ESTOP) == LOW) ok = false; else estop = lowBatt = false; break;
    case 'K': lastRx = millis(); return;          // keep-alive has no reply
    case '?': status(); lastRx = millis(); return;
    default: ok = false;
  }
  if (ok) lastRx = millis();
  Serial.println(ok ? F("OK") : estop ? F("ERR ESTOP") : lowBatt ? F("ERR LOWBATT") : F("ERR"));
}

void setup() {
  for (uint8_t i = 0; i < N; i++) { pwmBegin(i); cur[i] = US_CENTER; target[i] = US_CENTER; on[i] = false; }
  pinMode(PIN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  Serial.begin(115200);
}

void loop() {
  uint32_t now = millis();

  // E-stop: 5 ms debounce, latched
  if (digitalRead(PIN_ESTOP) == LOW) { if (!lowSince) lowSince = now | 1; if (!estop && now - lowSince >= 5) tripEstop(); }
  else lowSince = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len && !overflow) { line[len] = 0; handle(line); }
      len = 0; overflow = false;
    } else if (len < sizeof(line) - 1) line[len++] = c;
    else overflow = true;
  }

  now = millis();
  held = active && now - lastRx > HOLD_MS;
  if (active && now - lastRx > RELAX_MS) relaxAll();

  if (now - lastTick >= TICK_MS) {
    lastTick = now;
    if (BATTERY_PIN >= 0) {
      if (batteryVolts() >= BATTERY_LOW) battSince = 0;
      else { if (!battSince) battSince = now | 1; if (now - battSince >= BATTERY_MS) lowBatt = true; }
    }
    for (uint8_t i = 0; active && i < N; i++) {
      if (!on[i]) {                                  // staggered soft enable
        if (now - lastEnable < STAGGER_MS) break;
        lastEnable = now; on[i] = true; cur[i] = target[i]; vel[i] = 0;
      } else ramp(i, held || lowBatt ? cur[i] : (float)target[i]);
      servoWrite(i, cur[i]);
    }
    digitalWrite(PIN_LED, estop ? (now / 100) & 1 : active);
  }
}
