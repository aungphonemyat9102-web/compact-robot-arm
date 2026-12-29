/*
  new_arm_control.ino - control program for the NEW compact 5-motor arm (version 4.16)

  Each joint can use one of two kinds of motor:
    - 180-degree servo: goes to an exact position (sliders).
    - 360-degree (continuous) servo: turns only while you hold a button. The
      program can't know where it is and can't stop it from hitting something.
  Elbow, wrist and gripper start as 360-degree. Command Y changes that.

    #  Joint      Motor    Pin   + direction
    0  BASE       MG996R   4     turns left (seen from above)
    1  SHOULDER   MG996R   5     leans forward
    2  ELBOW      SG90     6     forearm folds down
    3  WRIST      SG90     9     hand tips down
    4  GRIPPER    SG90     10    opens

  Positions are degrees from the motor's middle. 0 = middle.

  SAFETY
    - Once the setup is checked, the shoulder and base turn ON BY THEMSELVES
      1.5 s after the Arduino starts. Hold the arm. STOP or O cancels it.
    - Waking starts with a few spaced-out signals, to make the first move softer.
    - Until all 5 joints are checked, each one can only move 15 degrees.
    - The program refuses positions where it works out that the hand would hit
      the table, the base or the tower. This trusts the setup being right.

  Commands (9600 baud, one per line):
    W <joint>          wake a motor (it goes to its last known position)
    O                  all motors off (the arm goes limp - hold it!)
    M <joint> <deg>    move
    X                  stop moving, and hold
    H                  go to the middle position
    K                  go to the parking position
    T <joint> <deg>    fine shift, -20..20
    D <joint>          swap the joint's direction
    F <joint>          this joint is checked
    R                  forget the setup (only while all motors are off)
    V <1-4>            wrist speed (360 motor), remembered.
                       The elbow is always full speed up and slower down.
                       The gripper is always Fast.
    S <joint> <-1|0|1> 360 motor: turn while this is repeated, 0 = stop.
                       Stops by itself 0.35 s after the last one, and after
                       0.6 to 0.9 s in one go (shorter when stronger).
                       180 motor: the same, but it turns up to its limit.
    Y <joint>          switch the joint between 180 and 360 (motors off)
    ?                  report

  Report:  J <5 positions> A <awake bits> C <checked bits> D <swapped bits> T <5 shifts> V <wrist> S <360 bits>
*/
#include <Servo.h>
#include <EEPROM.h>

const byte N = 5;
const byte PINS[N] = {4, 5, 6, 9, 10};
const char *NAMES[N] = {"BASE", "SHOULDER", "ELBOW", "WRIST", "GRIPPER"};
const float US_PER_DEG = 10.5;
const int US_MIN = 555, US_MAX = 2445;   // 90 degrees each way
const int LIM_LO[N] = {-80, -63, -48, -63, -48};
const int LIM_HI[N] = { 80,  40,  48,  63,  48};
const int PARK[N]   = {  0, -63,  48,  35,   0};
const int SETUP_LIM = 15;
const float SPEEDS[4] = {20, 45, 80, 130};       // degrees per second
// Base and shoulder have their own fast speed
float topSpeed(byte i);
float topAccel(byte i);
const byte ALL = (1 << N) - 1;

struct Saved { byte magic; byte checked; byte swapped; int8_t trim[N]; int8_t pos[N]; };
Saved mem;
const byte MAGIC = 0xB6;

Servo servo[N];
float pos[N], vel[N], target[N];
byte awake = 0;
const byte speedLevel = 3;                       // for 180-degree motors above the shoulder

// 360-degree motors
const int ADDR_SPIN = 40;                    // saved apart from the rest
const byte SPIN_MAGIC = 0x5A;
const int ADDR_WRIST = 45;                   // chosen speed (44 and 46 were used by older versions)
// How far the signal is from the still point: farther = faster
const int WRIST_US[4] = {140, 180, 240, 500};       // 4 = full speed
const int ELBOW_UP_US = 700;                 // elbow Up button: more than the old strength 5 (500)
const int ELBOW_DOWN_US = 290;               // elbow Down button: the old strength 2 (340 was a little fast)
const int GRIP_US = 140;                     // gripper: always the old "Fast"
byte wristSpeed = 3;
const unsigned int SPIN_QUIET_MS = 350;
byte spin = 0b11100;
int8_t spinDir[N];
int spinUs(byte i) { return i == 4 ? GRIP_US : i == 2 ? (spinDir[i] < 0 ? ELBOW_UP_US : ELBOW_DOWN_US) : WRIST_US[wristSpeed - 1]; }
unsigned int spinMaxMs(byte i) { int u = spinUs(i); return u >= 500 ? 600 : u > 240 ? 750 : 900; }   // longest press
bool spinTired[N];                           // hit the time limit: let go first
unsigned long spinStart[N], spinHeard[N];
int8_t jogDir[N];                            // 180 motor moving while a button is held
bool moving = false, posDirty = false;
unsigned long lastTick = 0, lastReport = 0, stoppedAt = 0;

// Waking: spaced-out single pulses first, then the normal signal
int8_t waking = -1;
unsigned long wakeStart = 0, lastPulse = 0;

// Joints that still have to turn on by themselves after the start
const unsigned int AUTO_DELAY_MS = 1500;
byte autoLeft = 0;

char line[32];
byte lineLen = 0;

// ---------- Where is the hand? (side view, mm, table = 0) ----------
// Returns how far (mm) the arm is inside a forbidden zone. 0 = fine.
float trouble(const float *p) {
  if (spin & 0b01100) return 0;              // elbow or wrist unknown: can't tell
  const float R = 0.0174533;
  float s = (20 + p[1]) * R;
  float a = s + (-40 + p[2]) * R;            // forearm, down from level
  float h = a + (25 + p[3]) * R;             // hand, down from level
  float f = -17.8 + 78 * sin(s) + 46 * cos(a);
  float z = 99.0 + 78 * cos(s) - 46 * sin(a);
  float ch = cos(h), sh = sin(h), worst = 0;
  // corners of the hand: forward and up from the wrist
  static const int8_t PT[8][2] = {{87,-9},{87,7},{53,-11},{18,-11},{-14,0},{53,31},{12,31},{66,36}};
  for (byte i = 0; i < 8; i++) {
    float pf = f + PT[i][0] * ch + PT[i][1] * sh;
    float pz = z - PT[i][0] * sh + PT[i][1] * ch;
    float need = 3;                          // the table
    if (pf < 64) need = 8;                   // the base's foot
    if (pf < 53) need = 64;                  // the base and turntable
    if (pf < -1) need = 128;                 // the tower
    if (need - pz > worst) worst = need - pz;
  }
  float fold = (p[2] + p[3] - 15) - 90;      // hand folded back onto the arm
  if (fold > worst) worst = fold;
  return worst;
}

bool full() { return (mem.checked | spin) == ALL; }
// Base and shoulder: no limit except the motor's own 90 degrees each way.
// With a 360 elbow or wrist, nothing here stops the arm from hitting things.
int lo(byte i) { return !full() ? -SETUP_LIM : i < 2 ? -90 - mem.trim[i] : LIM_LO[i]; }
int hi(byte i) { return !full() ? SETUP_LIM : i < 2 ? 90 - mem.trim[i] : LIM_HI[i]; }

int pulseFor(byte i) {
  float d = pos[i] + mem.trim[i];
  if (mem.swapped & (1 << i)) d = -d;
  return constrain((int)lround(1500 + d * US_PER_DEG), US_MIN, US_MAX);
}

void saveMem() {
  for (byte i = 0; i < N; i++) mem.pos[i] = (int8_t)lround(pos[i]);
  EEPROM.put(0, mem);                        // only writes bytes that changed
  posDirty = false;
}


void report() {
  Serial.print('J');
  for (byte i = 0; i < N; i++) { Serial.print(' '); Serial.print((int)lround(pos[i])); }
  Serial.print(F(" A ")); Serial.print(awake);
  Serial.print(F(" C ")); Serial.print(mem.checked);
  Serial.print(F(" D ")); Serial.print(mem.swapped);
  Serial.print(F(" T"));
  for (byte i = 0; i < N; i++) { Serial.print(' '); Serial.print(mem.trim[i]); }
  Serial.print(F(" V ")); Serial.print(wristSpeed);
  Serial.print(F(" S ")); Serial.println(spin);
  lastReport = millis();
}

float topSpeed(byte i) { return i == 0 ? 160 : i == 1 ? 120 : SPEEDS[speedLevel - 1]; }
float topAccel(byte i) { return i == 0 ? 800 : i == 1 ? 500 : topSpeed(i) * 2; }

void hold() {
  for (byte i = 0; i < N; i++) {
    target[i] = pos[i]; vel[i] = 0;
    if (jogDir[i]) { jogDir[i] = 0; spinTired[i] = true; }   // let go of the button first
  }
}

// Button let go: slow down smoothly and stay there
void endJog(byte i) {
  jogDir[i] = 0;
  float t = pos[i] + vel[i] * fabs(vel[i]) / (2 * topAccel(i));
  target[i] = constrain(t, min((float)lo(i), pos[i]), max((float)hi(i), pos[i]));
}

void jog(byte i, int dir) {
  spinHeard[i] = millis();
  if (dir == 0) { if (jogDir[i]) endJog(i); spinTired[i] = false; return; }
  if (spinTired[i]) return;
  jogDir[i] = dir > 0 ? 1 : -1;
  target[i] = dir > 0 ? max((float)hi(i), pos[i]) : min((float)lo(i), pos[i]);
}

// No signal: a 360 motor stops, a 180 motor goes limp
void quiet(byte i) {
  spinDir[i] = 0;
  if (servo[i].attached()) {
    // Let a signal that is being sent finish first, so it isn't cut short
    unsigned long t = micros();
    while (digitalRead(PINS[i]) && micros() - t < 3000) {}
    servo[i].detach();
  }
  digitalWrite(PINS[i], LOW);
}

void stopSpins() {
  for (byte i = 0; i < N; i++) if (spin & (1 << i)) { quiet(i); spinTired[i] = true; }
}

void updateSpins() {
  unsigned long now = millis();
  for (byte i = 0; i < N; i++) {
    if (spinTired[i] && now - spinHeard[i] > SPIN_QUIET_MS) spinTired[i] = false;
    if (jogDir[i] && now - spinHeard[i] > SPIN_QUIET_MS) endJog(i);
    if (!spinDir[i]) continue;
    if (now - spinHeard[i] > SPIN_QUIET_MS) quiet(i);
    else if (now - spinStart[i] > spinMaxMs(i)) { quiet(i); spinTired[i] = true; }
  }
}

void turnSpin(byte i, int dir) {
  spinHeard[i] = millis();
  if (dir == 0) { quiet(i); spinTired[i] = false; return; }
  dir = dir > 0 ? 1 : -1;
  if (spinTired[i]) return;
  if (spinDir[i] != dir) { spinStart[i] = millis(); spinDir[i] = dir; }
  int d = (mem.swapped & (1 << i)) ? -dir : dir;
  int us = 1500 + (int)lround(mem.trim[i] * US_PER_DEG) + d * spinUs(i);
  servo[i].writeMicroseconds(us);
  if (!servo[i].attached()) { servo[i].attach(PINS[i], US_MIN, US_MAX); servo[i].writeMicroseconds(us); }
}

void allOff() {
  hold();
  for (byte i = 0; i < N; i++) quiet(i);
  awake = 0; waking = -1; moving = false; autoLeft = 0;
  saveMem();
}

void updateWaking() {
  if (waking < 0) return;
  unsigned long now = millis(), age = now - wakeStart;
  if (age > 2500) {
    byte i = waking;
    waking = -1;
    servo[i].writeMicroseconds(pulseFor(i));
    servo[i].attach(PINS[i], US_MIN, US_MAX);
    servo[i].writeMicroseconds(pulseFor(i));
    awake |= 1 << i;
    Serial.print(F("OK ")); Serial.print(NAMES[i]); Serial.println(F(" is on"));
    report();
    return;
  }
  unsigned int gap = age < 1500 ? 120 : 60;
  if (now - lastPulse >= gap) {
    lastPulse = now;
    digitalWrite(PINS[waking], HIGH);
    delayMicroseconds(pulseFor(waking));
    digitalWrite(PINS[waking], LOW);
  }
}

void startWaking(byte i) {
  waking = i; wakeStart = millis(); lastPulse = 0;
  Serial.print(F("OK turning on ")); Serial.println(NAMES[i]);
}

// Shoulder first, because it holds the arm up. Then the base.
void updateAuto() {
  if (!autoLeft || waking >= 0 || moving || millis() < AUTO_DELAY_MS) return;
  byte i = (autoLeft & 2) ? 1 : 0;
  autoLeft &= ~(1 << i);
  if (!(awake & (1 << i))) startWaking(i);
}

float wantedSpeed(float dist, float maxV, float accel) {
  float v = sqrt(2.0 * accel * fabs(dist));
  if (v > maxV) v = maxV;
  return dist >= 0 ? v : -v;
}

void updateMoves(float dt) {
  float next[N], nv[N];
  bool any = false;
  for (byte i = 0; i < N; i++) {
    float maxV = topSpeed(i), accel = topAccel(i);
    next[i] = pos[i]; nv[i] = 0;
    if (!(awake & (1 << i))) { target[i] = pos[i]; continue; }
    float dist = target[i] - pos[i];
    if (fabs(dist) < 0.1 && fabs(vel[i]) <= accel * dt) { next[i] = target[i]; continue; }
    any = true;
    float want = wantedSpeed(dist, maxV, accel);
    nv[i] = constrain(want, vel[i] - accel * dt, vel[i] + accel * dt);
    next[i] = pos[i] + nv[i] * dt;
    // never step past the target from the slow side
    if ((dist > 0 && next[i] > target[i] && nv[i] <= accel * dt * 2) ||
        (dist < 0 && next[i] < target[i] && nv[i] >= -accel * dt * 2)) { next[i] = target[i]; nv[i] = 0; }
    if (next[i] < lo(i) && nv[i] < 0 && pos[i] >= lo(i)) { next[i] = lo(i); nv[i] = 0; }
    if (next[i] > hi(i) && nv[i] > 0 && pos[i] <= hi(i)) { next[i] = hi(i); nv[i] = 0; }
  }
  if (any) {
    float t = trouble(next);
    if (t > 0 && t > trouble(pos)) {
      hold();
      Serial.println(F("ERR stopped: the hand would hit the base, tower or table"));
      any = false;
    } else {
      for (byte i = 0; i < N; i++) { pos[i] = next[i]; vel[i] = nv[i]; }
      posDirty = true;
    }
  } else {
    for (byte i = 0; i < N; i++) { pos[i] = next[i]; vel[i] = 0; }
  }
  for (byte i = 0; i < N; i++)
    if (awake & (1 << i)) servo[i].writeMicroseconds(pulseFor(i));

  if (moving && !any) { stoppedAt = millis(); report(); }
  else if (any && millis() - lastReport > 400) report();
  moving = any;
  if (!moving && posDirty && millis() - stoppedAt > 1500) saveMem();
}

bool goAll(const float *g) {
  if (spin) { Serial.println(F("ERR not possible with 360 motors")); return false; }
  if (awake != ALL || mem.checked != ALL) {
    Serial.println(F("ERR turn on and check all 5 joints first"));
    return false;
  }
  for (byte i = 0; i < N; i++) target[i] = g[i];
  return true;
}

void handleCommand(char *cmd) {
  while (*cmd == ' ') cmd++;
  char type = toupper(cmd[0]);
  int j = -1, v = 0;
  int count = sscanf(cmd + 1, "%d %d", &j, &v);
  bool okJ = count >= 1 && j >= 0 && j < N;
  byte bit = okJ ? 1 << j : 0;

  if (okJ && (spin & bit) && (type == 'W' || type == 'M' || type == 'F')) {
    Serial.println(F("ERR that joint has a 360 motor: hold its buttons"));
    return;
  }

  switch (type) {
    case 'S':
      if (count < 2 || !okJ) { Serial.println(F("ERR use: S <joint> <-1, 0 or 1>")); break; }
      if (spin & bit) turnSpin(j, v);
      else if (awake & bit) jog(j, v);
      else if (v) Serial.println(F("ERR that motor is off"));
      break;
    case 'Y':
      if (!okJ || j < 2) { Serial.println(F("ERR use: Y <joint 2-4>")); break; }
      if (awake || waking >= 0) { Serial.println(F("ERR turn all motors off first")); break; }
      quiet(j);
      spin ^= bit;
      mem.checked &= ~bit; mem.swapped &= ~bit; mem.trim[j] = 0;
      pos[j] = target[j] = 0;
      saveMem(); saveSpin();
      Serial.print(F("OK ")); Serial.print(NAMES[j]);
      Serial.println((spin & bit) ? F(" is now 360") : F(" is now 180"));
      report();
      break;
    case 'W':
      if (!okJ) { Serial.println(F("ERR use: W <joint 0-4>")); break; }
      if (awake & bit) { Serial.println(F("OK already on")); break; }
      if (waking == j || (autoLeft & bit)) { Serial.println(F("OK already turning on")); break; }
      if (waking >= 0 || moving) { Serial.println(F("ERR wait, one motor at a time")); break; }
      startWaking(j);
      break;
    case 'O':
      allOff();
      Serial.println(F("OK all motors off"));
      report();
      break;
    case 'X':
      waking = -1; autoLeft = 0;             // also gives up turning motors on
      stopSpins();
      hold();
      Serial.println(F("OK stopped"));
      report();
      break;
    case 'M': {
      if (count < 2 || !okJ) { Serial.println(F("ERR use: M <joint 0-4> <degrees>")); break; }
      if (!(awake & bit)) { Serial.println(F("ERR that motor is off")); break; }
      float g[N];
      for (byte i = 0; i < N; i++) g[i] = target[i];
      g[j] = constrain(v, lo(j), hi(j));
      float t = trouble(g);
      if (t > 0 && t > trouble(pos)) {
        Serial.println(F("ERR not safe: the hand would hit the base, tower or table"));
        report();
        break;
      }
      target[j] = g[j];
      Serial.print(F("OK ")); Serial.print(NAMES[j]);
      Serial.print(F(" -> ")); Serial.println((int)g[j]);
      break;
    }
    case 'H': {
      float g[N] = {0, 0, 0, 0, 0};
      g[4] = target[4];                      // don't drop what it holds
      if (goAll(g)) Serial.println(F("OK going to the middle"));
      break;
    }
    case 'K': {
      float g[N];
      for (byte i = 0; i < N; i++) g[i] = PARK[i];
      g[4] = target[4];
      if (goAll(g)) Serial.println(F("OK parking"));
      break;
    }
    case 'T':
      if (count < 2 || !okJ || v < -20 || v > 20) { Serial.println(F("ERR use: T <joint 0-4> <-20..20>")); break; }
      if (abs(v - mem.trim[j]) > 3) { Serial.println(F("ERR shift 3 degrees or less at a time")); break; }
      mem.trim[j] = v;
      saveMem(); report();
      break;
    case 'D':
      if (!okJ) { Serial.println(F("ERR use: D <joint 0-4>")); break; }
      if (moving || waking >= 0) { Serial.println(F("ERR wait until it stops")); break; }
      if (spin & bit) {
        quiet(j);
        mem.swapped ^= bit; saveMem();
        Serial.print(F("OK swapped ")); Serial.println(NAMES[j]);
        report();
        break;
      }
      if (full()) { Serial.println(F("ERR setup is finished. Turn all off, then R to start over")); break; }
      if (fabs(pos[j]) > SETUP_LIM + 0.5) { Serial.println(F("ERR move it closer to the middle first")); break; }
      mem.swapped ^= bit;                    // same place, numbers change sign
      mem.trim[j] = -mem.trim[j];
      pos[j] = -pos[j]; target[j] = pos[j];
      saveMem();
      Serial.print(F("OK swapped ")); Serial.println(NAMES[j]);
      report();
      break;
    case 'F':
      if (!okJ) { Serial.println(F("ERR use: F <joint 0-4>")); break; }
      if (!(awake & bit)) { Serial.println(F("ERR turn it on first")); break; }
      mem.checked |= bit;
      saveMem();
      Serial.print(F("OK checked ")); Serial.println(NAMES[j]);
      if (full()) Serial.println(F("OK setup finished"));
      report();
      break;
    case 'R':
      if (awake || waking >= 0) { Serial.println(F("ERR turn all motors off first")); break; }
      freshMemory();
      Serial.println(F("OK setup forgotten"));
      report();
      break;
    case 'V':
      if (count >= 1 && j >= 1 && j <= 4) { wristSpeed = j; EEPROM.put(ADDR_WRIST, wristSpeed); report(); }
      else Serial.println(F("ERR use: V <1-4>"));
      break;
    case '?': report(); break;
    case 0: break;
    default: Serial.println(F("ERR unknown command"));
  }
}

void saveSpin() { EEPROM.put(ADDR_SPIN, SPIN_MAGIC); EEPROM.put(ADDR_SPIN + 1, spin); }

void freshMemory() {
  mem.magic = MAGIC; mem.checked = 0; mem.swapped = 0;
  for (byte i = 0; i < N; i++) { mem.trim[i] = 0; pos[i] = target[i] = vel[i] = 0; }
  saveMem();
}

void setup() {
  for (byte i = 0; i < N; i++) { digitalWrite(PINS[i], LOW); pinMode(PINS[i], OUTPUT); }
  Serial.begin(9600);
  EEPROM.get(0, mem);
  // Going back from the camera-tuned versions: put the old settings back once
  // (shoulder shift 20, shoulder and gripper swapped). Same real position.
  if (mem.magic == MAGIC && mem.trim[1] == -67 && !(mem.swapped & 2)) {
    mem.pos[1] = constrain(47 - mem.pos[1], -110, 70);
    mem.trim[1] = 20; mem.swapped = 0b10010;
    EEPROM.put(0, mem);
    EEPROM.write(50, 255);
  }
  bool ok = mem.magic == MAGIC && mem.checked <= ALL && mem.swapped <= ALL;
  for (byte i = 0; i < N && ok; i++)
    ok = abs(mem.trim[i]) <= 20 && (i < 2 ? abs(mem.pos[i]) <= 110 : mem.pos[i] >= LIM_LO[i] && mem.pos[i] <= LIM_HI[i]);
  if (ok) for (byte i = 0; i < N; i++) { pos[i] = target[i] = mem.pos[i]; vel[i] = 0; }
  else freshMemory();
  byte m = 0, sp = 0;
  EEPROM.get(ADDR_SPIN, m); EEPROM.get(ADDR_SPIN + 1, sp);
  if (m == SPIN_MAGIC && (sp & ~0b11100) == 0) spin = sp;
  else {                                     // first start of version 4
    for (byte i = 2; i < N; i++) { mem.trim[i] = 0; pos[i] = target[i] = 0; mem.checked &= ~(1 << i); }
    saveMem(); saveSpin();
  }
  byte a = 0;
  EEPROM.get(ADDR_WRIST, a);
  if (a >= 1 && a <= 4) wristSpeed = a;
  autoLeft = mem.checked & 0b11;
  Serial.println(F("READY new arm v4.16"));
  report();
  lastTick = millis();
}

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      line[lineLen] = 0;
      if (lineLen) handleCommand(line);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) line[lineLen++] = ch;
  }
  updateAuto();
  updateWaking();
  updateSpins();
  unsigned long now = millis();
  if (now - lastTick >= 20) {
    float dt = (now - lastTick) / 1000.0;
    if (dt > 0.05) dt = 0.05;
    lastTick = now;
    updateMoves(dt);
  }
}
