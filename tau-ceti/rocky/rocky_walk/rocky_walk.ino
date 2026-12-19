// js walking
// serial monitor 115200, newline
// g stand, w walk, s stop, + / - speed, x limp

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include "robot_config.h"
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR, Wire1);

const unsigned long SETTLE_MS = 1000; // body back to center
const float WALK_STOP_DEG = 15.0; // stops walking if it tips this far
const float STEP_MS_MIN = 1200, STEP_MS_MAX = 5000, STEP_MS_INC = 200;

struct Vec3 { float x, y, z; };
struct Servos { float hip, joint, foot; bool ok; const char* why; };
struct QPlan {
  int L;
  float d[4][2]; // how far each foot slides back
  float f0[4][2]; // where the feet start
  float st[2], land[2], end[2]; // moving foot: lift, land, end
  float b0[2], bA[2], bB[2]; // sway: start, lift, land
};

bool standing = false, relaxed = true, walking = false, stopRequested = false, inGait = false;
Vec3 offsetNow[4] = {{0,0,0},{0,0,0},{0,0,0},{0,0,0}};
Servos cur[4];
float fx[4] = {0,0,0,0}, fy[4] = {0,0,0,0};
int phase = 0;

bool imuOk = false;
float tRoll = 0, tPitch = 0; // tilt in deg
float refRoll = 0, refPitch = 0; // tilt when we started watching
float peakTilt = 0; // most it tipped toward the lifted foot
float watchUx = 0, watchUy = 0; // points at the lifted foot

Vec3 standTarget(int i);

bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
int imuReadReg(uint8_t reg) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(IMU_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}
bool imuAccel(float r[3]) { // in g
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, (uint8_t)6) != 6) return false;
  int16_t v[3];
  for (int k = 0; k < 3; k++) { uint8_t hi = Wire.read(), lo = Wire.read(); v[k] = (int16_t)((hi << 8) | lo); }
  float s[3] = {v[0] / 16384.0f, v[1] / 16384.0f, v[2] / 16384.0f};
  for (int k = 0; k < 3; k++) r[k] = IMU_SIGN[k] * s[IMU_MAP[k]]; // fixes how its mounted
  return true;
}
float tiltAny() {
  return sqrt((tRoll - refRoll) * (tRoll - refRoll) + (tPitch - refPitch) * (tPitch - refPitch));
}
// how far its tipping toward the lifted foot
float tiltNow() {
  if (watchUx == 0 && watchUy == 0) return tiltAny();
  float dp = tPitch - refPitch, dr = tRoll - refRoll;
  return dp * watchUx - dr * watchUy;
}
void imuUpdate() {
  if (!imuOk) return;
  float a[3];
  if (!imuAccel(a)) return;
  float r = degrees(atan2(a[1], a[2]));
  float p = degrees(atan2(-a[0], sqrt(a[1] * a[1] + a[2] * a[2])));
  tRoll  += 0.12f * (r - tRoll);
  tPitch += 0.12f * (p - tPitch);
  float t = tiltNow();
  if (t > peakTilt) peakTilt = t;
}
void watchFromHere(int L) {
  refRoll = tRoll; refPitch = tPitch; peakTilt = 0;
  Vec3 s = standTarget(L);
  float n = sqrt(s.x * s.x + s.y * s.y);
  watchUx = s.x / n; watchUy = s.y / n;
}
bool imuInit() {
  int who = imuReadReg(0x75);
  if (who < 0) return false;
  imuWrite(0x6B, 0x80); delay(100);
  imuWrite(0x6B, 0x01); delay(50);
  imuWrite(0x1A, 0x03);
  imuWrite(0x1C, 0x00);
  if (who != 0x68) imuWrite(0x1D, 0x03);
  delay(50);
  float a[3];
  if (!imuAccel(a)) return false;
  tRoll  = degrees(atan2(a[1], a[2]));
  tPitch = degrees(atan2(-a[0], sqrt(a[1] * a[1] + a[2] * a[2])));
  return true;
}

Vec3 hipPosition(int i) { float V = radians(LEG_ANGLE[i]); return { R * cos(V), R * sin(V), 0 }; }
Vec3 addVec(Vec3 a, Vec3 b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
bool inRange(float a) { return a >= ANGLE_MIN && a <= ANGLE_MAX; }

Servos legIK(int i, Vec3 P) {
  Servos s; s.ok = true; s.why = "";
  Vec3 h = hipPosition(i);
  Vec3 v = { P.x - h.x, P.y - h.y, P.z - h.z };
  float rh = sqrt(v.x * v.x + v.y * v.y);
  if (rh < MIN_HIP_DIST) { s.ok = false; s.why = "foot too close to hip axis"; }
  float yaw = degrees(atan2(v.y, v.x)) - LEG_ANGLE[i];
  while (yaw > 180) yaw -= 360;
  while (yaw < -180) yaw += 360;
  float r = rh - COXA, y = v.z;
  float d = sqrt(r * r + y * y);
  if (s.ok && !(d >= fabs(L1 - L2) && d <= L1 + L2)) { s.ok = false; s.why = "out of reach"; }
  float c = constrain((d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1.0, 1.0);
  float tK = acos(c);
  float tT = atan2(y, r) + atan2(L2 * sin(tK), L1 + L2 * cos(tK));
  s.hip   = HIP_OFF[i]   + HIP_SIGN[i] * yaw * HIP_SCALE[i];
  s.joint = JOINT_OFF[i] + JOINT_SIGN  * degrees(tT);
  s.foot  = FOOT_OFF[i]  + FOOT_SIGN   * degrees(tK);
  if (s.ok && fabs(yaw) > MAX_YAW) { s.ok = false; s.why = "hip turn too big"; }
  if (s.ok && !(inRange(s.hip) && inRange(s.joint) && inRange(s.foot))) { s.ok = false; s.why = "servo out of range"; }
  return s;
}

Vec3 standTarget(int i) {
  Vec3 h = hipPosition(i);
  float a = radians(LEG_ANGLE[i] + STAND_SWING[i]);
  float out = COXA + STAND_R;
  return { h.x + out * cos(a), h.y + out * sin(a), -STAND_H };
}

void writeAngle(int ch, float a) {
  a = constrain(a, ANGLE_MIN, ANGLE_MAX);
  pwm.writeMicroseconds(ch, US_MIN + (int)(a / SERVO_RANGE_DEG * (US_MAX - US_MIN)));
}
void writeLeg(int i, Servos s) {
  if (relaxed) return;
  writeAngle(HIP_CH[i], s.hip); writeAngle(JOINT_CH[i], s.joint); writeAngle(FOOT_CH[i], s.foot);
}

void doRelax() {
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096);
  relaxed = true; standing = false; walking = false; stopRequested = false; inGait = false;
  phase = 0;
  for (int i = 0; i < 4; i++) { fx[i] = fy[i] = 0; offsetNow[i] = {0, 0, 0}; }
  Serial.println(F("RELAXED. All servos limp. g to stand again."));
}

void changeSpeed(char c) {
  bool faster = (c == '+' || c == '=');
  qMs = constrain(qMs + (faster ? -STEP_MS_INC : STEP_MS_INC), STEP_MS_MIN, STEP_MS_MAX);
  // 4 steps = one cycle
  Serial.printf("Speed: %.0f ms per step, about %.0f mm/s%s\n", qMs, STRIDE / (4 * qMs / 1000.0f),
                qMs <= STEP_MS_MIN ? "  (fastest)" : qMs >= STEP_MS_MAX ? "  (slowest)" : "");
}

void requestStop() {
  if (walking && !stopRequested) { stopRequested = true; Serial.println(F("Stopping after this step...")); }
}

// runs during moves so x and s still work
void pollSerialBusy() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'x') doRelax();
    else if (c == 's') requestStop();
    else if (c == '+' || c == '=' || c == '-') changeSpeed(c);
  }
}

// slides all the feet to a new spot
bool rampFeet(Vec3 to[4], unsigned long ms) {
  Vec3 from[4];
  for (int i = 0; i < 4; i++) from[i] = offsetNow[i];
  unsigned long start = millis();
  while (true) {
    float f = (millis() - start) / (float)ms;
    if (f > 1) f = 1;
    for (int i = 0; i < 4; i++) {
      Vec3 o = { from[i].x + (to[i].x - from[i].x) * f,
                 from[i].y + (to[i].y - from[i].y) * f,
                 from[i].z + (to[i].z - from[i].z) * f };
      Servos s = legIK(i, addVec(standTarget(i), o));
      if (s.ok) { writeLeg(i, s); cur[i] = s; offsetNow[i] = o; }
    }
    imuUpdate();
    pollSerialBusy();
    if (relaxed) return false;
    if (f >= 1) break;
    delay(20);
  }
  return true;
}

int diagonalPartner(int leg) { return (leg == 0) ? 3 : (leg == 3) ? 0 : (leg == 1) ? 2 : 1; }

Vec3 bodyShiftDir(int lift) {
  int partner = diagonalPartner(lift);
  int a = -1, b = -1;
  for (int k = 0; k < 4; k++) {
    if (k == lift || k == partner) continue;
    if (a < 0) a = k; else b = k;
  }
  Vec3 A_ = standTarget(a), B_ = standTarget(b), P_ = standTarget(partner);
  float ex = B_.x - A_.x, ey = B_.y - A_.y;
  float L = sqrt(ex * ex + ey * ey);
  float nx = -ey / L, ny = ex / L;
  if ((P_.x - A_.x) * nx + (P_.y - A_.y) * ny < 0) { nx = -nx; ny = -ny; }
  return { nx, ny, 0 };
}

float triMargin(float qx, float qy, const float tx[3], const float ty[3]) {
  float best = 1e9;
  for (int k = 0; k < 3; k++) {
    int a = k, b = (k + 1) % 3, o = (k + 2) % 3;
    float ex = tx[b] - tx[a], ey = ty[b] - ty[a];
    float L = sqrt(ex * ex + ey * ey);
    float nx = -ey / L, ny = ex / L;
    if ((tx[o] - tx[a]) * nx + (ty[o] - ty[a]) * ny < 0) { nx = -nx; ny = -ny; }
    best = min(best, (qx - tx[a]) * nx + (qy - ty[a]) * ny);
  }
  return best;
}

// smooth walk: one leg at a time, body keeps moving and leans away from the lifted foot
// checks every step before moving, if it cant reach it moves the body less
// one leg at a time
const float S0 = 0.40, S1 = 0.90; // foot is up from 40% to 90% of the step
const float SWING_MOVE = 0.25; // how much the body moves while a foot is up
float bsNow[2] = {0, 0}; // body sway rn (mm)

float ease(float a) { a = constrain(a, 0.0f, 1.0f); return (1 - cos(PI * a)) / 2; }

float prog(float u) { // body progress 0 to 1, slower when a foot is up
  float a = (1 - SWING_MOVE) / (S0 + (1 - S1));
  float b = SWING_MOVE / (S1 - S0);
  if (u <= S0) return a * u;
  if (u <= S1) return a * S0 + b * (u - S0);
  return a * S0 + SWING_MOVE + a * (u - S1);
}

void qFoot(const QPlan &p, int i, float u, float &x, float &y, float &z) {
  z = 0;
  if (i != p.L || u <= S0) { x = p.f0[i][0] - p.d[i][0] * prog(u); y = p.f0[i][1] - p.d[i][1] * prog(u); return; }
  if (u >= S1) {
    float t = prog(u) - prog(S1);
    x = p.land[0] - p.d[i][0] * t; y = p.land[1] - p.d[i][1] * t; return;
  }
  float a = (u - S0) / (S1 - S0), e = ease(a);
  x = p.st[0] + (p.land[0] - p.st[0]) * e;
  y = p.st[1] + (p.land[1] - p.st[1]) * e;
  z = LIFT * sin(PI * a);
}

Vec3 qOffset(const QPlan &p, int i, float u) {
  float x, y, z, b[2];
  qFoot(p, i, u, x, y, z);
  if (u <= S0) { float e = ease(u / S0); b[0] = p.b0[0] + (p.bA[0] - p.b0[0]) * e; b[1] = p.b0[1] + (p.bA[1] - p.b0[1]) * e; }
  else if (u <= S1) { float a = (u - S0) / (S1 - S0); b[0] = p.bA[0] + (p.bB[0] - p.bA[0]) * a; b[1] = p.bA[1] + (p.bB[1] - p.bA[1]) * a; }
  else { b[0] = p.bB[0]; b[1] = p.bB[1]; }
  if (u > S0 && u < S1 && i != p.L && i != diagonalPartner(p.L))
    z = -SAG_COMP * constrain(2 * sin(PI * (u - S0) / (S1 - S0)), 0.0f, 1.0f);
  return { x - b[0], y - b[1], z };
}

float qMargin(const QPlan &p, Vec3 n, float t, float u) {
  float tx[3], ty[3]; int j = 0;
  for (int k = 0; k < 4; k++) {
    if (k == p.L) continue;
    float x, y, z; qFoot(p, k, u, x, y, z);
    Vec3 s = standTarget(k);
    tx[j] = s.x + x; ty[j] = s.y + y; j++;
  }
  return triMargin(COM_X + n.x * t, COM_Y + n.y * t, tx, ty);
}

float qNeed(const QPlan &p, Vec3 n, float u) { // smallest lean that works, -1 if none
  for (int j = 0; j <= 160; j++) if (qMargin(p, n, j * 0.5f, u) >= stabilityMargin) return j * 0.5f;
  return -1;
}

bool qBuild(QPlan &p, int L, float c[4][2], float k, const float end[2]) {
  p.L = L;
  for (int i = 0; i < 4; i++) {
    p.d[i][0] = c[i][0] * k / 4; p.d[i][1] = c[i][1] * k / 4;
    p.f0[i][0] = fx[i]; p.f0[i][1] = fy[i];
  }
  p.end[0] = end[0]; p.end[1] = end[1];
  p.st[0] = fx[L] - p.d[L][0] * prog(S0);         p.st[1] = fy[L] - p.d[L][1] * prog(S0);
  p.land[0] = end[0] + p.d[L][0] * (1 - prog(S1)); p.land[1] = end[1] + p.d[L][1] * (1 - prog(S1));
  p.b0[0] = bsNow[0]; p.b0[1] = bsNow[1];

  Vec3 n = bodyShiftDir(L);
  float tA = qNeed(p, n, S0), tB = qNeed(p, n, S1);
  if (tA < 0 || tB < 0) return false;
  float pad = -1;
  for (int j = 0; j <= 40 && pad < 0; j++) { // check the middle of the step too
    float pp = j * 0.5f; bool ok = true;
    for (int q = 0; q <= 10 && ok; q++)
      ok = qMargin(p, n, tA + (tB - tA) * q / 10.0f + pp, S0 + (S1 - S0) * q / 10.0f) >= stabilityMargin;
    if (ok) pad = pp;
  }
  if (pad < 0) return false;
  p.bA[0] = n.x * (tA + pad); p.bA[1] = n.y * (tA + pad);
  p.bB[0] = n.x * (tB + pad); p.bB[1] = n.y * (tB + pad);

  for (int q = 0; q <= 30; q++) // can every leg actually reach
    for (int i = 0; i < 4; i++)
      if (!legIK(i, addVec(standTarget(i), qOffset(p, i, q / 30.0f))).ok) return false;
  return true;
}

// does the step
bool qRun(const QPlan &p, unsigned long ms) {
  unsigned long start = millis();
  bool watching = false;
  while (true) {
    float u = (millis() - start) / (float)ms;
    if (u > 1) u = 1;
    for (int i = 0; i < 4; i++) {
      Vec3 o = qOffset(p, i, u);
      Servos s = legIK(i, addVec(standTarget(i), o));
      if (s.ok) { writeLeg(i, s); cur[i] = s; offsetNow[i] = o; }
    }
    imuUpdate();
    pollSerialBusy();
    if (relaxed) return false;
    if (!watching && u >= S0) { watchFromHere(p.L); watching = true; }
    if (watching && u <= S1 && tiltNow() > WALK_STOP_DEG) {
      Serial.println(F("Tipping: stopped. s = put the feet back to standing, x = relax."));
      return false;
    }
    if (u >= 1) break;
    delay(20);
  }
  return true;
}

void cycleMove(float vx, float vy, float wz, float c[4][2]) {
  const float TURN_PER_CYCLE = 10.0;
  float th = radians(TURN_PER_CYCLE) * wz, cs = cos(th), sn = sin(th), longest = 0;
  float S = STRIDE;
  for (int i = 0; i < 4; i++) {
    Vec3 p = standTarget(i);
    c[i][0] = vx * S + (cs * p.x - sn * p.y - p.x);
    c[i][1] = vy * S + (sn * p.x + cs * p.y - p.y);
    longest = max(longest, (float)sqrt(c[i][0] * c[i][0] + c[i][1] * c[i][1]));
  }
  if (longest > S)
    for (int i = 0; i < 4; i++) { c[i][0] *= S / longest; c[i][1] *= S / longest; }
  c[0][0] *= leftStrideK; c[0][1] *= leftStrideK; // left legs
  c[2][0] *= leftStrideK; c[2][1] *= leftStrideK;
}

// one step, recenter = put the foot back to standing
bool smoothStep(float vx, float vy, float wz, bool recenter) {
  int L = ORDER[phase];
  float c[4][2] = {{0,0},{0,0},{0,0},{0,0}};
  if (!recenter) cycleMove(vx, vy, wz, c);
  float end[2] = { c[L][0] / 4, c[L][1] / 4 };
  QPlan p;
  bool ok = false;
  const float tries[5] = {1.0f, 0.75f, 0.5f, 0.25f, 0.0f};
  for (int t = (recenter ? 4 : 0); t < 5 && !ok; t++) ok = qBuild(p, L, c, tries[t], end);
  if (!ok) { // still no so put the foot back to standing
    end[0] = end[1] = 0;
    ok = qBuild(p, L, c, 0, end);
  }
  if (!ok) { Serial.println(F("Step not reachable. Stopping.")); return false; }
  if (!qRun(p, qMs)) return false;
  for (int i = 0; i < 4; i++) {
    if (i == L) { fx[i] = p.end[0]; fy[i] = p.end[1]; }
    else { fx[i] -= p.d[i][0]; fy[i] -= p.d[i][1]; }
  }
  bsNow[0] = p.bB[0]; bsNow[1] = p.bB[1];
  phase = (phase + 1) % 4;
  return true;
}

void smoothEnd() {
  Serial.println(F("Returning feet to stand..."));
  for (int k = 0; k < 4 && !relaxed; k++) if (!smoothStep(0, 0, 0, true)) return;
  Vec3 home[4];
  for (int i = 0; i < 4; i++) home[i] = {0, 0, 0};
  if (!rampFeet(home, SETTLE_MS)) return;
  bsNow[0] = bsNow[1] = 0;
  inGait = false; phase = 0;
  Serial.println(F("Standing."));
}

void standUp() {
  if (inGait) { Serial.println(F("Stop walking first (s).")); return; }
  Servos target[4];
  for (int i = 0; i < 4; i++) {
    target[i] = legIK(i, standTarget(i));
    if (!target[i].ok) { Serial.print(F("Stand pose unreachable for b")); Serial.print(i + 1); Serial.print(F(": ")); Serial.println(target[i].why); return; }
  }
  if (standing) { Serial.println(F("Already standing.")); return; }
  relaxed = false;
  // one leg at a time
  for (int i = 0; i < 4; i++) {
    Servos mid = {90, 90, 90, true, ""};
    writeLeg(i, mid);
    unsigned long start = millis();
    while (true) {
      float f = (millis() - start) / 2000.0f;
      if (f > 1) f = 1;
      Servos s = { mid.hip + (target[i].hip - mid.hip) * f, mid.joint + (target[i].joint - mid.joint) * f, mid.foot + (target[i].foot - mid.foot) * f, true, "" };
      writeLeg(i, s);
      pollSerialBusy();
      if (relaxed) return;
      if (f >= 1) break;
      delay(20);
    }
    cur[i] = target[i];
    offsetNow[i] = {0, 0, 0};
    delay(800);
  }
  standing = true;
  Serial.println(F("Standing. w = walk."));
}

void help() {
  Serial.println(F("g stand | w walk | s stop | + faster | - slower | x emergency relax"));
}

void handle(char c) {
  if (c == '\n' || c == '\r' || c == ' ') return;
  switch (c) {
    case 'g': standUp(); break;
    case 'x': doRelax(); break;
    case '+': case '=': case '-': changeSpeed(c); break;
    case 'w':
      if (!standing) { Serial.println(F("Stand first (g).")); break; }
      if (walking) { Serial.println(F("Already walking.")); break; }
      if (inGait) { Serial.println(F("Press s first to put the feet back to standing.")); break; }
      inGait = true; walking = true; stopRequested = false;
      Serial.printf("Walking (%.0f ms per step, %.0f mm/cycle). s = stop.\n", qMs, STRIDE);
      break;
    case 's':
      if (walking) requestStop();
      else if (inGait) smoothEnd(); // stopped halfway so put the feet back
      else Serial.println(F("Not walking."));
      break;
    default: help();
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\nrocky_walk boot. Keep the robot still..."));
  Wire1.begin(PCA_SDA, PCA_SCL);
  Wire1.setTimeOut(10);
  pwm.begin();
  pwm.setOscillatorFrequency(OSC_FREQ);
  pwm.setPWMFreq(SERVO_FREQ);
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096); // starts limp

  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(10);
  imuOk = imuInit();
  Serial.println(imuOk ? F("IMU ok.") : F("IMU NOT FOUND: no automatic tip-stop, watch the robot."));
  help();
}

void loop() {
  imuUpdate();
  if (Serial.available()) handle(Serial.read());
  if (walking) {
    if (!smoothStep(1, 0, yawTrim, false)) walking = false;
    if (walking && stopRequested && !relaxed) {
      walking = false; stopRequested = false;
      smoothEnd();
    }
  }
  delay(10);
}
