// Cart drive firmware for the Arduino Uno.
#define FW_VERSION "cart_drive 0.4.0 (2026-12-06)"
#include "assist.h"
//
// Wiring (found 2026-12-05 by pin_probe and by tracing the wires):
//   Left driver  (yellow wires): blue -> D5, red   -> D6
//   Right driver (orange/green): green -> D10, green -> D11
//   Each driver has two inputs (A, B), one per direction, PWM on each; A- and B- go to GND.
//   Left encoder:  D2 (interrupt) and D4.   Right encoder: D3 (interrupt) and D7.
//   E-stop: normally-closed contact between D8 and GND (internal pull-up).
//     closed (LOW) = OK; open (HIGH) = PRESSED. A broken wire also reads as pressed.
//   Buttons: D12 and D13 to GND (internal pull-up); pressed = LOW. Only reported for now.
//     (The bootloader blinks D13 after a reset: do not hold button 2 during a reset.)
//   Never wire anything to D0/D1: they are the USB serial lines.
//   Directions and encoder signs were set by a wheels-up test on 2026-12-05:
//   the left motor is mirrored (D6 = forward, D5 = reverse, encoder sign -1).
//
// Safety (keep all of these):
//   * The motor pins are driven LOW before anything else runs.
//   * Motors stay off until the Jetson sends "E" (enable).
//   * If no drive command arrives for the watchdog time, both motors stop and it disables.
//   * "X" is an emergency stop that latches until "E".
//   * E-stop pressed: brake both wheels to zero (drive against the motion, never past zero,
//     at most BRAKE_MAX_MS), then motors off and latched. E is refused while it is pressed;
//     after release the latch stays until "E". The hardware relay cuts motor power as backup.
//   * Never both inputs of one driver on at once; a direction change goes through 0.
//   * Output is capped (runtime cap "C", never above HARD_MAX_PWM) and ramped.
//   * During the ~1-2 s bootloader after any reset the pins float: fit a 2.2k
//     resistor from each of D5, D6, D10, D11 to GND so the drivers read "off" then too,
//     and never reset or re-flash the Arduino with the motor power on.
//
// Serial, 115200 baud, one command per line:
//   E              enable (also clears an X latch)
//   D              disable, stop now
//   X              emergency stop, latched until E
//   B <n>          brake strength: max PWM used to brake on e-stop, 0..HARD_MAX_PWM (default 80)
//   M <l> <r>      open loop: PWM per wheel, -cap..cap (sign = direction). Feeds the watchdog.
//   V <l> <r>      closed loop: wheel speed in encoder counts/s (PI). Feeds the watchdog.
//                  Needs gains set with K first (off by default).
//   K <kp> <ki>    PI gains (PWM per count/s, PWM per count). Example: K 0.002 0.01
//   C <n>          output cap, 0..HARD_MAX_PWM (default 80)
//   R <n>          ramp rate, PWM steps per second, 50..5000 (default 500)
//   W <n>          watchdog, ms, 50..1000 (default 200)
//   Z              zero the encoder counts
//   A <mode>       push assist (hand-rolling help, see assist.h). Feeds the watchdog; only in state 1 (send E first).
//                  0 off, 1 dry run (computes the help and reports it, motors get 0), 2 on,
//                  3 on only while button D12 is held (dead-man). Send it again at least every watchdog period.
//                  M or V turns assist off.
//   Q <k> <value>  assist setting: g gain, f friction feed-forward (PWM), v back-EMF feed-forward (PWM per count/s),
//                  c cap (PWM, at most ASSIST_HARD_CAP), s top speed (counts/s), a top acceleration (counts/s^2)
//   ?              print version and settings
// Replies:
//   "OK <cmd>" / "ERR <text>"
//   "S <ms> <en> <mode> <pwmL> <pwmR> <encL> <encR> <velL> <velR> <estop> <b12> <b13> <amode> <aL> <aR> <atrips>"
//     every 50 ms. amode: assist mode (0..3); aL, aR: the help the assist works out, PWM (also in dry run, where the
//     motors get 0); atrips: assist guard trips (both wheels) since assist was last turned on. New fields only at the end.
//     en: 0 disabled, 1 enabled, 2 e-stop latched, 3 braking; mode: M open loop, V closed loop
//     estop: 1 = pressed (or wire broken); b12, b13: 1 = button pressed
//   "EV ESTOP 1|0", "EV BTN 12|13 1|0", "EV BRAKE done <ms>", "EV ASSIST guard L|R" on changes
//     vel in counts/s, measured over the last 50 ms
//   "I <version> cap=.. ramp=.. wd=.. kp=.. ki=.." for "?" and at boot
//   Encoder: 512 lines x 27:1 = 13824 counts per wheel turn (rising edges of channel A).
//   Tested gains (wheels up, 2026-12-05): K 0.003 0.05. They are not stored: send K after every reset.

// --- pins ---
const uint8_t L_FWD = 6,  L_REV = 5;    // tested 2026-12-05: D5 drives the left wheel backward
const uint8_t R_FWD = 10, R_REV = 11;   // tested 2026-12-05: D10 drives the right wheel forward
const uint8_t L_ENC_A = 2, L_ENC_B = 4;
const uint8_t R_ENC_A = 3, R_ENC_B = 7;
const int8_t L_ENC_SIGN = -1, R_ENC_SIGN = 1;  // tested: forward counts up on both sides
const uint8_t ESTOP_PIN = 8;            // NC contact to GND: HIGH = pressed / broken wire
const uint8_t BTN1_PIN = 12, BTN2_PIN = 13;   // D13 also has the board LED (buffered on the Uno R3: fine as input)

// --- limits ---
const int HARD_MAX_PWM = 153;           // 60 %: the runtime cap can never go above this
const unsigned long STATUS_MS = 50;
const unsigned long CONTROL_MS = 20;
const unsigned long BRAKE_MAX_MS = 1500;    // give up braking after this (relay cuts power anyway)
const unsigned long ESTOP_RELEASE_MS = 200; // contact must be closed this long to count as released
const float BRAKE_GAIN = 0.02f;             // PWM per count/s of wheel speed
const float BRAKE_START_VEL = 200;          // counts/s: slower than this at the press = no braking for that wheel
const unsigned long BRAKE_TICK_MS = 5;      // braking checks the wheels every 5 ms
const int ASSIST_HARD_CAP = 60;             // PWM: the push assist never gives more than this
// Each wheel brakes only against the direction it was turning when the e-stop was pressed. As soon as it
// stops moving that way (no forward counts in one 5 ms tick), that wheel's brake ends for good: output 0.
// (0.3.2 re-measured every 20 ms and braked the other way after an overshoot, which shook a lifted wheel.)

int capPwm = 80;
float rampPerS = 500;                   // PWM steps per second
unsigned long watchdogMs = 200;
float kp = 0, ki = 0;

volatile long encL = 0, encR = 0;
uint8_t state = 0;                      // 0 disabled, 1 enabled, 2 e-stop latched, 3 braking
int brakePwm = 80;
bool estop = true;                      // assume pressed until the pin says otherwise
unsigned long estopClosedSince = 0, brakeStart = 0, lastBrakeTick = 0;
int8_t brakeDirL = 0, brakeDirR = 0;    // direction each wheel is still being braked against (0 = done)
long brakePrevL = 0, brakePrevR = 0;
bool btn1 = false, btn2 = false;
unsigned long btn1Since = 0, btn2Since = 0;
bool closedLoop = false;
float targetL = 0, targetR = 0;         // PWM (open loop) or counts/s (closed loop)
float pwmTargetL = 0, pwmTargetR = 0;   // what the ramp heads for
float outL = 0, outR = 0;               // PWM actually applied
float integL = 0, integR = 0;
float velL = 0, velR = 0;               // counts/s, from the control loop
long prevCtlL = 0, prevCtlR = 0, prevStatL = 0, prevStatR = 0;
float statVelL = 0, statVelR = 0;
unsigned long lastCmd = 0, lastStatus = 0, lastCtl = 0, lastRamp = 0;
uint8_t assistMode = 0;                 // 0 off, 1 dry run, 2 on, 3 on while D12 held
AssistParams assistP;
AssistWheel assistL, assistR;
float assistOutL = 0, assistOutR = 0;   // what the assist works out (applied only in modes 2, 3)
char buf[40];
uint8_t blen = 0;

// One count per rising edge of channel A; channel B gives the direction.
// D4 = PD4, D7 = PD7: read the port directly to keep the interrupt short.
void isrLeft()  { if (PIND & _BV(4)) encL--; else encL++; }
void isrRight() { if (PIND & _BV(7)) encR--; else encR++; }

void writeMotor(uint8_t fwdPin, uint8_t revPin, int v) {
  // Turn the other side off first, so both inputs are never on together.
  if (v > 0)      { analogWrite(revPin, 0); analogWrite(fwdPin, v); }
  else if (v < 0) { analogWrite(fwdPin, 0); analogWrite(revPin, -v); }
  else            { analogWrite(fwdPin, 0); analogWrite(revPin, 0); }
}

void assistOff() {
  assistMode = 0; assist_reset(assistL); assist_reset(assistR); assistOutL = assistOutR = 0;
}

void stopAll() {
  assistOff();
  targetL = targetR = pwmTargetL = pwmTargetR = 0;
  outL = outR = integL = integR = 0;
  writeMotor(L_FWD, L_REV, 0);
  writeMotor(R_FWD, R_REV, 0);
}

float ramp(float out, float target, float step) {
  if ((out > 0 && target < 0) || (out < 0 && target > 0)) target = 0;  // through zero
  if (out < target) return min(out + step, target);
  if (out > target) return max(out - step, target);
  return out;
}

void readEnc(long &l, long &r) {
  noInterrupts(); l = encL; r = encR; interrupts();
  l *= L_ENC_SIGN; r *= R_ENC_SIGN;
}

void printInfo() {
  Serial.print(F("I " FW_VERSION " cap=")); Serial.print(capPwm);
  Serial.print(F(" hardmax=")); Serial.print(HARD_MAX_PWM);
  Serial.print(F(" ramp=")); Serial.print((int)rampPerS);
  Serial.print(F(" wd=")); Serial.print(watchdogMs);
  Serial.print(F(" kp=")); Serial.print(kp, 5);
  Serial.print(F(" ki=")); Serial.print(ki, 5);
  Serial.print(F(" assist g=")); Serial.print(assistP.gain, 5);
  Serial.print(F(" f=")); Serial.print(assistP.ff, 1);
  Serial.print(F(" v=")); Serial.print(assistP.kv, 5);
  Serial.print(F(" c=")); Serial.print((int)assistP.cap);
  Serial.print(F(" s=")); Serial.print((long)assistP.vMax);
  Serial.print(F(" a=")); Serial.println((long)assistP.aMax);
}

// E-stop: brake to zero, then latch (state 2). Also used by "X".
void startBrake() {
  if (state == 3 || state == 2) { if (state == 2) stopAll(); return; }
  stopAll();                            // power off this instant; braking starts next brake tick
  state = 3; brakeStart = lastBrakeTick = millis();
  brakeDirL = velL > BRAKE_START_VEL ? 1 : (velL < -BRAKE_START_VEL ? -1 : 0);
  brakeDirR = velR > BRAKE_START_VEL ? 1 : (velR < -BRAKE_START_VEL ? -1 : 0);
  readEnc(brakePrevL, brakePrevR);
}

// One brake tick for one wheel: returns the PWM, and clears dir once the wheel no longer moves that way.
int brakeWheel(int8_t &dir, long moved, float dt) {
  if (dir == 0) return 0;
  if (moved * dir <= 0) { dir = 0; return 0; }   // stopped or reversing: brake done for this wheel
  float vel = fabs(moved / dt);
  float u = min((float)brakePwm, BRAKE_GAIN * vel);
  return dir > 0 ? -(int)u : (int)u;
}


void readButton(uint8_t pin, bool &pressed, unsigned long &since, unsigned long now) {
  bool raw = digitalRead(pin) == LOW;
  if (raw == pressed) { since = now; return; }
  if (now - since >= 30) {
    pressed = raw; since = now;
    Serial.print(F("EV BTN ")); Serial.print(pin); Serial.print(' '); Serial.println(pressed ? 1 : 0);
  }
}

bool twoArgs(char *p, float &a, float &b) {
  char *end;
  a = strtod(p, &end); if (end == p) return false;
  p = end; b = strtod(p, &end); return end != p;
}

void handle(char *line) {
  char c = line[0];
  char *args = line + 1;
  float a, b;
  if (c == 'E' && !line[1]) {
    if (estop) { Serial.println(F("ERR estop pressed")); return; }
    if (state == 3) { Serial.println(F("ERR braking")); return; }
    state = 1; lastCmd = millis(); integL = integR = 0; Serial.println(F("OK E"));
  } else if (c == 'D' && !line[1]) {
    if (state != 3 && state != 2) state = 0;
    if (state != 3) stopAll();
    Serial.println(F("OK D"));
  } else if (c == 'X' && !line[1]) {
    startBrake(); Serial.println(F("OK X (latched until E)"));
  } else if (c == 'Z' && !line[1]) {
    noInterrupts(); encL = encR = 0; interrupts();
    prevCtlL = prevCtlR = prevStatL = prevStatR = 0;
    Serial.println(F("OK Z"));
  } else if (c == '?' && !line[1]) {
    printInfo();
  } else if ((c == 'M' || c == 'V') && twoArgs(args, a, b)) {
    lastCmd = millis();
    if (state != 1) { Serial.println(state >= 2 ? F("ERR estop") : F("ERR disabled")); return; }
    if (c == 'V' && kp == 0 && ki == 0) { Serial.println(F("ERR no gains: send K first")); return; }
    if (assistMode) assistOff();
    bool cl = (c == 'V');
    if (cl != closedLoop) { integL = integR = 0; closedLoop = cl; }
    targetL = a; targetR = b;
  } else if (c == 'A' && line[1] == ' ') {
    char *end; long n = strtol(args, &end, 10);
    if (end == args || n < 0 || n > 3) { Serial.println(F("ERR A 0..3")); return; }
    lastCmd = millis();
    if (state != 1) { Serial.println(state >= 2 ? F("ERR estop") : F("ERR disabled")); return; }
    if (n != assistMode) {
      if (assistMode == 0) { assist_reset(assistL); assist_reset(assistR); }
      if (n == 0) assistOff();
      assistMode = n;
      targetL = targetR = pwmTargetL = pwmTargetR = 0; integL = integR = 0;
      Serial.print(F("OK A ")); Serial.println(n);
    }
  } else if (c == 'Q' && line[1] == ' ' && line[2] && line[3] == ' ') {
    char k = line[2]; char *end; float x = strtod(line + 4, &end);
    if (end == line + 4) { Serial.println(F("ERR number")); return; }
    if (k == 'g' && x >= 0 && x <= 0.0005f) assistP.gain = x;
    else if (k == 'f' && x >= 0 && x <= 30) assistP.ff = x;
    else if (k == 'v' && x >= 0 && x <= 0.01f) assistP.kv = x;
    else if (k == 'c' && x >= 0 && x <= ASSIST_HARD_CAP) assistP.cap = x;
    else if (k == 's' && x >= 1444 && x <= 28875) assistP.vMax = x;
    else if (k == 'a' && x >= 4300 && x <= 86600) assistP.aMax = x;
    else { Serial.println(F("ERR Q key/range")); return; }
    Serial.print(F("OK Q ")); Serial.println(k);
  } else if (c == 'K' && twoArgs(args, a, b)) {
    if (a < 0 || b < 0 || a > 1 || b > 1) { Serial.println(F("ERR K range 0..1")); return; }
    kp = a; ki = b; integL = integR = 0; Serial.println(F("OK K"));
  } else if (c == 'C' || c == 'R' || c == 'W' || c == 'B') {
    char *end; long n = strtol(args, &end, 10);
    if (end == args) { Serial.println(F("ERR number")); return; }
    if (c == 'C') { capPwm = constrain(n, 0, HARD_MAX_PWM); }
    if (c == 'R') { rampPerS = constrain(n, 50, 5000); }
    if (c == 'W') { watchdogMs = constrain(n, 50, 1000); }
    if (c == 'B') { brakePwm = constrain(n, 0, HARD_MAX_PWM); }
    Serial.print(F("OK ")); Serial.println(c);
  } else {
    Serial.println(F("ERR cmd"));
  }
}

void setup() {
  // Motors off before anything else.
  const uint8_t motorPins[] = {L_FWD, L_REV, R_FWD, R_REV};
  for (uint8_t p : motorPins) { digitalWrite(p, LOW); pinMode(p, OUTPUT); }

  pinMode(L_ENC_A, INPUT); pinMode(L_ENC_B, INPUT);
  pinMode(R_ENC_A, INPUT); pinMode(R_ENC_B, INPUT);
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  pinMode(BTN1_PIN, INPUT_PULLUP); pinMode(BTN2_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrRight, RISING);

  Serial.begin(115200);
  printInfo();
  Serial.println(F("disabled. Send E, then M <l> <r> or V <l> <r> at least every watchdog period."));
  lastRamp = lastCtl = lastStatus = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (blen) { buf[blen] = 0; handle(buf); blen = 0; }
    } else if (blen < sizeof(buf) - 1) {
      buf[blen++] = c;
    } else {
      blen = 0; Serial.println(F("ERR long"));
    }
  }

  unsigned long now = millis();

  // E-stop: pressed acts at once (one reading); release needs ESTOP_RELEASE_MS of closed contact.
  if (digitalRead(ESTOP_PIN) == HIGH) {
    estopClosedSince = now;
    if (!estop) { estop = true; Serial.println(F("EV ESTOP 1")); }
    if (state == 0 || state == 1) startBrake();
  } else if (estop && now - estopClosedSince >= ESTOP_RELEASE_MS) {
    estop = false; Serial.println(F("EV ESTOP 0"));
  }
  readButton(BTN1_PIN, btn1, btn1Since, now);
  readButton(BTN2_PIN, btn2, btn2Since, now);

  if (state == 1 && now - lastCmd > watchdogMs) {
    state = 0; stopAll(); Serial.println(F("ERR watchdog: stopped"));
  }

  // Control loop: measure speed, work out the PWM to head for.
  if (now - lastCtl >= CONTROL_MS) {
    float dt = (now - lastCtl) / 1000.0f;
    lastCtl = now;
    long l, r; readEnc(l, r);
    velL = (l - prevCtlL) / dt; velR = (r - prevCtlR) / dt;
    prevCtlL = l; prevCtlR = r;
    if (state == 3) {
      // braking runs in its own faster tick below
    } else if (state != 1) {
      pwmTargetL = pwmTargetR = 0;
    } else if (assistMode) {
      // Push assist: per wheel, from that wheel's encoder only. Dry run (1) works it out but drives 0.
      bool allow = assistMode != 3 || btn1;
      uint8_t tl = assistL.trips, tr = assistR.trips;
      assistOutL = assist_step(assistL, assistP, velL, dt, allow);
      assistOutR = assist_step(assistR, assistP, velR, dt, allow);
      if (assistL.trips != tl) Serial.println(F("EV ASSIST guard L"));
      if (assistR.trips != tr) Serial.println(F("EV ASSIST guard R"));
      float lim = min((float)capPwm, (float)ASSIST_HARD_CAP);
      pwmTargetL = assistMode >= 2 ? constrain(assistOutL, -lim, lim) : 0;
      pwmTargetR = assistMode >= 2 ? constrain(assistOutR, -lim, lim) : 0;
    } else if (!closedLoop) {
      pwmTargetL = constrain(targetL, -capPwm, capPwm);
      pwmTargetR = constrain(targetR, -capPwm, capPwm);
    } else {
      float eL = targetL - velL, eR = targetR - velR;
      // Integrate only while not saturated (anti-windup).
      float uL = kp * eL + ki * (integL + eL * dt);
      float uR = kp * eR + ki * (integR + eR * dt);
      if (fabs(uL) < capPwm) integL += eL * dt;
      if (fabs(uR) < capPwm) integR += eR * dt;
      pwmTargetL = constrain(kp * eL + ki * integL, -capPwm, capPwm);
      pwmTargetR = constrain(kp * eR + ki * integR, -capPwm, capPwm);
      if (targetL == 0 && fabs(velL) < 50) { pwmTargetL = 0; integL = 0; }
      if (targetR == 0 && fabs(velR) < 50) { pwmTargetR = 0; integR = 0; }
    }
  }

  // E-stop braking, every BRAKE_TICK_MS, straight to the drivers (no ramp).
  if (state == 3 && now - lastBrakeTick >= BRAKE_TICK_MS) {
    float dt = (now - lastBrakeTick) / 1000.0f;
    lastBrakeTick = now;
    long l, r; readEnc(l, r);
    int bl = brakeWheel(brakeDirL, l - brakePrevL, dt);
    int br = brakeWheel(brakeDirR, r - brakePrevR, dt);
    brakePrevL = l; brakePrevR = r;
    if ((brakeDirL == 0 && brakeDirR == 0) || now - brakeStart > BRAKE_MAX_MS) {
      state = 2; stopAll();
      Serial.print(F("EV BRAKE done ")); Serial.println(now - brakeStart);
    } else {
      outL = bl; outR = br;
      writeMotor(L_FWD, L_REV, bl);
      writeMotor(R_FWD, R_REV, br);
    }
  }

  // Ramp toward the target and apply, every millisecond.
  if (now != lastRamp && state != 3) {
    float step = rampPerS * (now - lastRamp) / 1000.0f;
    lastRamp = now;
    if (state != 1) { outL = outR = 0; }
    else if (assistMode) {
      // The assist ramps its own help (and its braking help must act at once): no ramp here.
      outL = pwmTargetL; outR = pwmTargetR;
    } else {
      outL = ramp(outL, pwmTargetL, step);
      outR = ramp(outR, pwmTargetR, step);
    }
    writeMotor(L_FWD, L_REV, (int)outL);
    writeMotor(R_FWD, R_REV, (int)outR);
  }

  if (now - lastStatus >= STATUS_MS) {
    float dt = (now - lastStatus) / 1000.0f;
    lastStatus = now;
    long l, r; readEnc(l, r);
    statVelL = (l - prevStatL) / dt; statVelR = (r - prevStatR) / dt;
    prevStatL = l; prevStatR = r;
    Serial.print(F("S ")); Serial.print(now);
    Serial.print(' '); Serial.print(state);
    Serial.print(' '); Serial.print(closedLoop ? 'V' : 'M');
    Serial.print(' '); Serial.print((int)outL);
    Serial.print(' '); Serial.print((int)outR);
    Serial.print(' '); Serial.print(l);
    Serial.print(' '); Serial.print(r);
    Serial.print(' '); Serial.print((long)statVelL);
    Serial.print(' '); Serial.print((long)statVelR);
    Serial.print(' '); Serial.print(estop ? 1 : 0);
    Serial.print(' '); Serial.print(btn1 ? 1 : 0);
    Serial.print(' '); Serial.print(btn2 ? 1 : 0);
    Serial.print(' '); Serial.print(assistMode);
    Serial.print(' '); Serial.print((int)assistOutL);
    Serial.print(' '); Serial.print((int)assistOutR);
    Serial.print(' '); Serial.println((int)assistL.trips + (int)assistR.trips);
  }
}
