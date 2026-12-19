// finds how far it can lean before it tips, also walks
// serial monitor 115200, newline
// g stand, x limp, s stop, 1-4 lift that leg, a lift all 4
// w / b walk, f / r smooth walk, u / j stride, e / q speed
// n / m margin, p print, i check the imu, y hip test
// , . turn trim, [ ] left stride, < > left hip scale
// z legs straight out, then 1-4 leg, h t k joint, + - nudge, d print offsets
// 9 puts every servo at 90
// to test: g, a, then n and a again until a leg dips. use the last good margin + 5

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int PCA_SDA = 13, PCA_SCL = 14;
const int IMU_SDA = 21, IMU_SCL = 22;
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire1);

const int US_MIN = 670;
const int US_MAX = 2470;
const float ANGLE_MIN = 13.0;
const float ANGLE_MAX = 153.0;

const int HIP_CH[4]   = {1, 4, 8, 12};
const int JOINT_CH[4] = {2, 5, 9, 13};
const int FOOT_CH[4]  = {3, 6, 10, 14};

// how thick the grip pads are, measure it !! makes the leg longer
const float FOOT_PAD = 2;
const float L1   = 118.25;
const float L2   = 81.81 + FOOT_PAD;
const float R    = 76.98;
const float COXA = 55.0;
const float LEG_ANGLE[4] = {72, 288, 144, 216};

const float STAND_H = 160.0; // lower + wider so it can take bigger steps
const float STAND_R = 60.0; // feet further out, more reach but more load on the thighs
const float STAND_SWING[4] = {-30, 30, -30, 30};

const float HIP_SIGN[4] = {1, 1, 1, 1};
const float JOINT_SIGN  = -1;
const float FOOT_SIGN   = -1;
// z changes these live, d prints them
float HIP_OFF[4]   = {73, 80, 70, 73};
// servo degrees per real degree, < > changes the left ones
float HIP_SCALE[4] = {1.0, 1.0, 1.0, 1.0};
float JOINT_OFF[4] = {40, 55, 50, 45};
float FOOT_OFF[4]  = {125, 132, 124, 122};

const float MAX_YAW      = 60.0;
const float MIN_HIP_DIST = 5.0;

float STRIDE = 30.0; // mm per 4 steps, u / j changes it
const float BACK_STRIDE_MAX = 60.0;
const float LIFT     = 35.0;
const float SAG_COMP = 10.0;
const float COM_X = -15.6; // mm forward of center, measured
const float COM_Y = -4.3; // mm left of center, measured
float stabilityMargin = 20.0; // dipped at 14 + 5 to be safe, m / n changes it
const int ORDER[4] = {2, 0, 3, 1};
const unsigned long SHIFT_MS = 1000, LIFT_MS = 1000, SWING_MS = 800, LOWER_MS = 1000;
const unsigned long HOLD_MS  = 2000; // how long the foot stays up

const float DIP_WARN_DEG  = 3.0; // dipped
const float TIP_ABORT_DEG = 6.0; // tipped, put the foot down
const float WALK_STOP_DEG = 15.0; // stops walking if it tips this far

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
bool inAssembly = false; // in z pose
bool hipTestOn = false; // in the hip test
// makes the left legs step more or less so it walks straight
float leftStrideK = 1.0;
int calLeg = 0, calJoint = 0; // leg 0-3, joint 0 hip 1 thigh 2 knee
float strideFor(float vx) { return vx < 0 ? min(STRIDE, BACK_STRIDE_MAX) : STRIDE; } // backward has its own max
Vec3 offsetNow[4] = {{0,0,0},{0,0,0},{0,0,0},{0,0,0}};
Servos cur[4];
float fx[4] = {0,0,0,0}, fy[4] = {0,0,0,0};
int phase = 0;
float lastShift = 0; // mm

const uint8_t IMU_ADDR = 0x68;
bool imuOk = false;
float tRoll = 0, tPitch = 0; // tilt in deg
float refRoll = 0, refPitch = 0; // tilt when we started watching
float peakTilt = 0; // most it tipped toward the lifted foot
float peakAny = 0; // most it tipped in any direction
float watchUx = 0, watchUy = 0; // points at the lifted foot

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
  r[0] = s[1]; r[1] = -s[0]; r[2] = s[2];
  return true;
}
void imuUpdate() {
  if (!imuOk) return;
  float a[3];
  if (!imuAccel(a)) return;
  float r = degrees(atan2(a[1], a[2]));
  float p = degrees(atan2(-a[0], sqrt(a[1] * a[1] + a[2] * a[2])));
  // smooths it a lot bc the servos shake the imu
  tRoll  += 0.12f * (r - tRoll);
  tPitch += 0.12f * (p - tPitch);
  float d = tiltAny();
  if (d > peakAny) peakAny = d;
  float t = tiltNow();
  if (t > peakTilt) peakTilt = t;
}
// starts watching leg L, -1 = any direction
// roll + = right side down, pitch + = nose down
void watchFromHere(int L = -1) {
  refRoll = tRoll; refPitch = tPitch; peakTilt = 0; peakAny = 0;
  watchUx = watchUy = 0;
  if (L >= 0) {
    Vec3 s = standTarget(L);
    float n = sqrt(s.x * s.x + s.y * s.y);
    watchUx = s.x / n; watchUy = s.y / n;
  }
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
bool imuInit() {
  int who = imuReadReg(0x75);
  if (who < 0) return false;
  imuWrite(0x6B, 0x80); delay(100);
  imuWrite(0x6B, 0x01); delay(50);
  imuWrite(0x1A, 0x03);
  imuWrite(0x1C, 0x00);
  if (who != 0x68) imuWrite(0x1D, 0x03);
  delay(50);
  // start at the current tilt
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
  if (s.ok && !(inRange(s.hip) && inRange(s.joint) && inRange(s.foot))) { s.ok = false; s.why = "servo past 13-153"; }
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
  pwm.writeMicroseconds(ch, US_MIN + (int)(a / 180.0 * (US_MAX - US_MIN)));
}
void writeLeg(int i, Servos s) {
  if (relaxed) return;
  writeAngle(HIP_CH[i], s.hip); writeAngle(JOINT_CH[i], s.joint); writeAngle(FOOT_CH[i], s.foot);
}

void doRelax() {
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096);
  relaxed = true; standing = false; walking = false; stopRequested = false; inGait = false; inAssembly = false; hipTestOn = false;
  phase = 0;
  for (int i = 0; i < 4; i++) { fx[i] = fy[i] = 0; offsetNow[i] = {0, 0, 0}; }
  Serial.println(F("RELAXED. All servos limp. g to stand again."));
}

// runs during moves so x and s still work
void pollSerialBusy() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'x') doRelax();
    else if (c == 's' && walking) { stopRequested = true; Serial.println(F("Stopping after this step...")); }
    else if (c == ',' || c == '.') adjustTrim(c); // works while walking too
    else if (c == '[' || c == ']') adjustLeftK(c); // works while walking too
  }
}

// slides all the feet to a new spot
bool rampFeet(Vec3 to[4], unsigned long ms, float tipLimit = 0) {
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
    if (tipLimit > 0 && tiltNow() > tipLimit) return false;
    if (f >= 1) break;
    delay(20);
  }
  return true;
}

void holdWatching(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms && !relaxed) {
    imuUpdate(); pollSerialBusy();
    if (tiltNow() > TIP_ABORT_DEG) return;
    delay(20);
  }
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

Vec3 shiftFor(int L) {
  float tx[3], ty[3];
  int j = 0;
  for (int k = 0; k < 4; k++) {
    if (k == L) continue;
    Vec3 p = standTarget(k);
    tx[j] = p.x + fx[k]; ty[j] = p.y + fy[k]; j++;
  }
  Vec3 n = bodyShiftDir(L);
  float bestT = 0, bestM = -1e9;
  for (int i = 0; i <= 120; i++) {
    float t = i * 0.5f;
    float m = triMargin(COM_X + n.x * t, COM_Y + n.y * t, tx, ty);
    if (m >= stabilityMargin) { lastShift = t; return { n.x * t, n.y * t, 0 }; }
    if (m > bestM) { bestM = m; bestT = t; }
  }
  lastShift = bestT;
  return { n.x * bestT, n.y * bestT, 0 };
}

void buildOffsets(Vec3 off[4], Vec3 bs, int liftLeg, float liftZ) {
  for (int i = 0; i < 4; i++) {
    off[i] = { fx[i] - bs.x, fy[i] - bs.y, 0 };
    if (liftLeg >= 0) {
      if (i == liftLeg) off[i].z = liftZ;
      else if (i != diagonalPartner(liftLeg)) off[i].z = -SAG_COMP;
    }
  }
}

bool poseOk(Vec3 off[4], bool quiet) {
  for (int i = 0; i < 4; i++) {
    Servos s = legIK(i, addVec(standTarget(i), off[i]));
    if (!s.ok) {
      if (!quiet) { Serial.print(F("  b")); Serial.print(i + 1); Serial.print(F(" can't reach: ")); Serial.println(s.why); }
      return false;
    }
  }
  return true;
}

// 0 = fine, 1 = dipped, 2 = tipped, -1 = couldnt do it
int liftTest(int L) {
  if (!standing || inGait) { Serial.println(F("Stand first (g).")); return -1; }
  Vec3 bs = shiftFor(L);
  Vec3 pShift[4], pLift[4], home[4];
  buildOffsets(pShift, bs, -1, 0);
  buildOffsets(pLift, bs, L, LIFT);
  for (int i = 0; i < 4; i++) home[i] = {0, 0, 0};
  if (!poseOk(pShift, false) || !poseOk(pLift, false)) return -1;

  Serial.print(F("b")); Serial.print(L + 1);
  Serial.print(F(": margin ")); Serial.print(stabilityMargin, 1);
  Serial.print(F(" mm, body shift ")); Serial.print(lastShift, 1); Serial.print(F(" mm ... "));

  if (!rampFeet(pShift, SHIFT_MS)) return -1;
  for (int k = 0; k < 50; k++) { imuUpdate(); delay(10); } // let it settle
  watchFromHere(L);

  bool held = rampFeet(pLift, LIFT_MS, TIP_ABORT_DEG);
  if (held) { holdWatching(HOLD_MS); held = tiltNow() <= TIP_ABORT_DEG; }
  if (relaxed) return -1;
  float peak = peakTilt, any = peakAny;

  rampFeet(pShift, held ? LOWER_MS : 300); // tipping so put it down fast
  rampFeet(home, SHIFT_MS);

  int result = !held ? 2 : (peak > DIP_WARN_DEG ? 1 : 0);
  Serial.print(F("dip toward b")); Serial.print(L + 1); Serial.print(F(" ")); Serial.print(max(0.0f, peak), 1);
  Serial.print(F(" deg (any-direction tilt ")); Serial.print(any, 1); Serial.print(F(")  -> "));
  Serial.println(result == 0 ? F("OK") : result == 1 ? F("DIPPED (too close)") : F("TIPPED (foot put back down)"));
  return result;
}

void liftTestAll() {
  if (!imuOk) Serial.println(F("(No IMU: watch the body yourself; dip numbers will read 0.)"));
  int worst = 0;
  for (int k = 0; k < 4 && !relaxed; k++) {
    int r = liftTest(ORDER[k]);
    if (r < 0) return;
    if (r > worst) worst = r;
    if (r == 2) break; // already tipped so stop
    delay(300);
  }
  Serial.print(F("== margin ")); Serial.print(stabilityMargin, 1); Serial.print(F(" mm: "));
  Serial.println(worst == 0 ? F("all OK. Try n and run a again.")
                            : F("NOT OK. Use (last all-OK margin) + 5 mm."));
}

bool planStep(int L, float nFx, float nFy, Vec3 p[4][4], bool quiet) {
  Vec3 bs = shiftFor(L);
  float oFx = fx[L], oFy = fy[L];
  buildOffsets(p[0], bs, -1, 0);
  buildOffsets(p[1], bs, L, LIFT);
  fx[L] = nFx; fy[L] = nFy;
  buildOffsets(p[2], bs, L, LIFT);
  buildOffsets(p[3], bs, -1, 0);
  fx[L] = oFx; fy[L] = oFy;
  for (int k = 0; k < 4; k++) if (!poseOk(p[k], quiet)) return false;
  return true;
}

bool stepLeg(int L, float nFx, float nFy) {
  Vec3 p[4][4];
  if (!planStep(L, nFx, nFy, p, false)) { Serial.println(F("Step not reachable.")); return false; }
  if (!rampFeet(p[0], SHIFT_MS)) return false;
  watchFromHere(L);
  if (!rampFeet(p[1], LIFT_MS, WALK_STOP_DEG)) { Serial.println(F("Tipping: stopped.")); return false; }
  if (!rampFeet(p[2], SWING_MS, WALK_STOP_DEG)) { Serial.println(F("Tipping: stopped.")); return false; }
  fx[L] = nFx; fy[L] = nFy;
  if (!rampFeet(p[3], LOWER_MS)) return false;
  Serial.print(F("Step b")); Serial.print(L + 1);
  Serial.print(F("  shift ")); Serial.print(lastShift, 1);
  Serial.print(F(" mm  dip toward foot ")); Serial.print(max(0.0f, peakTilt), 1); Serial.println(F(" deg"));
  return true;
}

void walkStep(float vx) {
  int L = ORDER[phase];
  float cx = vx * strideFor(vx);
  const float tries[4] = {1.0f, 0.75f, 0.5f, 0.25f};
  float k = 0;
  Vec3 tmp[4][4];
  for (int t = 0; t < 4; t++) if (planStep(L, cx / 2 * tries[t], 0, tmp, true)) { k = tries[t]; break; }
  if (!stepLeg(L, cx / 2 * k, 0)) { walking = false; return; }
  for (int i = 0; i < 4; i++) fx[i] -= cx / 4 * k;
  phase = (phase + 1) % 4;
}

void endGait() {
  Serial.println(F("Returning feet to stand..."));
  for (int k = 0; k < 4 && !relaxed; k++) if (!stepLeg(ORDER[k], 0, 0)) return;
  Vec3 home[4];
  for (int i = 0; i < 4; i++) home[i] = {0, 0, 0};
  rampFeet(home, SHIFT_MS);
  inGait = false; phase = 0;
  Serial.println(F("Standing."));
}

// smooth walk: one leg at a time, body keeps moving and leans away from the lifted foot
// checks every step before moving, if it cant reach it moves the body less
float qMs = 2400; // ms per step, e / q changes it
const float S0 = 0.40, S1 = 0.90; // foot is up from 40% to 90% of the step
const float SWING_MOVE = 0.25; // how much the body moves while a foot is up
float bsNow[2] = {0, 0}; // body sway rn (mm)
bool smoothMode = false; // which walk its doing

float ease(float a) { a = constrain(a, 0.0f, 1.0f); return (1 - cos(PI * a)) / 2; }

float prog(float u) { // body progress 0 to 1, slower when a foot is up
  float a = (1 - SWING_MOVE) / (S0 + (1 - S1));
  float b = SWING_MOVE / (S1 - S0);
  if (u <= S0) return a * u;
  if (u <= S1) return a * S0 + b * (u - S0);
  return a * S0 + SWING_MOVE + a * (u - S1);
}

// where foot i is at time u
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

// same but w the lean added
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

// how far inside the 3 feet the CoM is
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

float lastSway = 0;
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
  lastSway = max(tA, tB) + pad;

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
      Serial.println(F("Tipping: stopped."));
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
  float S = strideFor(vx);
  for (int i = 0; i < 4; i++) {
    Vec3 p = standTarget(i);
    c[i][0] = vx * S + (cs * p.x - sn * p.y - p.x);
    c[i][1] = vy * S + (sn * p.x + cs * p.y - p.y);
    longest = max(longest, (float)sqrt(c[i][0] * c[i][0] + c[i][1] * c[i][1]));
  }
  if (longest > S)
    for (int i = 0; i < 4; i++) { c[i][0] *= S / longest; c[i][1] *= S / longest; }
  // makes the left legs step more or less so it walks straight
  c[0][0] *= leftStrideK; c[0][1] *= leftStrideK;
  c[2][0] *= leftStrideK; c[2][1] *= leftStrideK;
}

// one step, recenter = put the foot back to standing
bool smoothStep(float vx, float vy, float wz, bool recenter) {
  int L = ORDER[phase];
  float c[4][2] = {{0,0},{0,0},{0,0},{0,0}};
  if (!recenter) cycleMove(vx, vy, wz, c);
  float end[2] = { c[L][0] / 4, c[L][1] / 4 }; // only the body slows down
  QPlan p;
  float k = 0;
  bool ok = false;
  const float tries[5] = {1.0f, 0.75f, 0.5f, 0.25f, 0.0f};
  for (int t = (recenter ? 4 : 0); t < 5 && !ok; t++) { k = tries[t]; ok = qBuild(p, L, c, k, end); }
  if (!ok) { // still no so put the foot back to standing
    end[0] = end[1] = 0; k = 0;
    ok = qBuild(p, L, c, 0, end);
  }
  if (!ok) { Serial.println(F("Smooth step not reachable. Stopping.")); return false; }
  if (!qRun(p, qMs)) return false;
  for (int i = 0; i < 4; i++) {
    if (i == L) { fx[i] = p.end[0]; fy[i] = p.end[1]; }
    else { fx[i] -= p.d[i][0]; fy[i] -= p.d[i][1]; }
  }
  bsNow[0] = p.bB[0]; bsNow[1] = p.bB[1];
  phase = (phase + 1) % 4;
  Serial.printf("Smooth b%d  body %3.0f%%  sway %4.1f mm  dip toward foot %.1f deg\n", L + 1, k * 100, lastSway, max(0.0f, peakTilt));
  return true;
}

void smoothEnd() {
  Serial.println(F("Returning feet to stand..."));
  for (int k = 0; k < 4 && !relaxed; k++) if (!smoothStep(0, 0, 0, true)) return;
  Vec3 home[4];
  for (int i = 0; i < 4; i++) home[i] = {0, 0, 0};
  rampFeet(home, SHIFT_MS);
  bsNow[0] = bsNow[1] = 0;
  inGait = false; smoothMode = false; phase = 0;
  Serial.println(F("Standing."));
}

void standUp() {
  if (inGait) { Serial.println(F("Stop walking first (s).")); return; }
  Servos target[4];
  for (int i = 0; i < 4; i++) {
    target[i] = legIK(i, standTarget(i));
    if (!target[i].ok) { Serial.print(F("Stand pose unreachable for b")); Serial.print(i + 1); Serial.print(F(": ")); Serial.println(target[i].why); return; }
  }
  if (standing) {
    Vec3 home[4];
    for (int i = 0; i < 4; i++) home[i] = {0, 0, 0};
    rampFeet(home, 800);
    Serial.println(F("Standing."));
    return;
  }
  bool wasLimp = relaxed;
  relaxed = false;
  // one leg at a time
  for (int i = 0; i < 4; i++) {
    Servos mid = wasLimp ? Servos{90, 90, 90, true, ""} : cur[i];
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
  Serial.println(F("Standing."));
}

void printState() {
  Serial.print(F("Margin ")); Serial.print(stabilityMargin, 1);
  Serial.print(F(" mm   FOOT_PAD ")); Serial.print(FOOT_PAD, 1);
  Serial.print(F(" mm   IMU ")); Serial.println(imuOk ? F("ok") : F("MISSING"));
  for (int L = 0; L < 4; L++) {
    shiftFor(L);
    Serial.print(F("  lift b")); Serial.print(L + 1); Serial.print(F(" needs body shift "));
    Serial.print(lastShift, 1); Serial.println(F(" mm"));
  }
  for (int i = 0; i < 4; i++) {
    Servos s = legIK(i, addVec(standTarget(i), offsetNow[i]));
    Serial.print(F("  b")); Serial.print(i + 1);
    Serial.print(F(" hip ")); Serial.print(s.hip, 1);
    Serial.print(F(" joint ")); Serial.print(s.joint, 1);
    Serial.print(F(" foot ")); Serial.print(s.foot, 1);
    Serial.println(s.ok ? F("") : F("  (unreachable)"));
  }
}

void help() {
  Serial.println(F("g stand | 1-4 lift-test leg | a test all | n/m margin -/+2.5 | p print | w/b walk fwd/back | s stop | x relax"));
  Serial.println(F("z assembly pose (then 1-4 leg, h/t/k joint, +/- nudge, d print) | 9 all servos at 90"));
  Serial.println(F("SMOOTH GAIT: f forward / r reverse | u/j stride +/-5 mm | e/q step faster/slower | , . turn trim | [ ] left stride | < > left hip scale | i IMU | y hip range"));
}

// legs straight out, one at a time so they dont all pull current
// one leg at a time
void writeAssemblyPose(bool stagger) {
  for (int i = 0; i < 4; i++) {
    cur[i] = {HIP_OFF[i], JOINT_OFF[i], FOOT_OFF[i], true, ""};
    writeLeg(i, cur[i]);
    if (stagger) { unsigned long t = millis(); while (millis() - t < 300) { pollSerialBusy(); if (relaxed) return; delay(10); } }
  }
}

void enterAssembly(bool all90) {
  if (inGait) { Serial.println(F("Stop walking first (s).")); return; }
  relaxed = false;
  standing = false; // g does the full stand up again
  if (all90) {
    inAssembly = false;
    for (int i = 0; i < 4; i++) { Servos s = {90, 90, 90, true, ""}; writeLeg(i, s); cur[i] = s; delay(300); }
    Serial.println(F("All 12 servos at 90. (For straight + flat legs use z instead.) g = stand, x = relax."));
    return;
  }
  inAssembly = true;
  writeAssemblyPose(true);
  if (relaxed) return;
  Serial.println(F("Assembly pose: every leg should be STRAIGHT OUT from the body and FLAT."));
  Serial.println(F("Attach horns to match. Then fine-tune: 1-4 leg, h/t/k joint, + or - 1 deg, d prints offsets."));
}

void printOffsets() {
  Serial.println(F("Paste over the offsets in BOTH sketches (balance_test + inverse_v2_balance_ros):"));
  Serial.printf("float HIP_OFF[4]   = {%.0f, %.0f, %.0f, %.0f};\n", HIP_OFF[0], HIP_OFF[1], HIP_OFF[2], HIP_OFF[3]);
  Serial.printf("float JOINT_OFF[4] = {%.0f, %.0f, %.0f, %.0f};\n", JOINT_OFF[0], JOINT_OFF[1], JOINT_OFF[2], JOINT_OFF[3]);
  Serial.printf("float FOOT_OFF[4]  = {%.0f, %.0f, %.0f, %.0f};\n", FOOT_OFF[0], FOOT_OFF[1], FOOT_OFF[2], FOOT_OFF[3]);
  Serial.println(F("They're active now until reset; g stands with them."));
}

// true if it used the key
bool handleCal(char c) {
  if (!inAssembly) return false;
  const char* jname[3] = {"hip", "thigh", "knee"};
  if (c >= '1' && c <= '4') calLeg = c - '1';
  else if (c == 'h') calJoint = 0;
  else if (c == 't') calJoint = 1;
  else if (c == 'k') calJoint = 2;
  else if (c == 'd') { printOffsets(); return true; }
  else if (c == '+' || c == '=' || c == '-') {
    float* off = (calJoint == 0) ? &HIP_OFF[calLeg] : (calJoint == 1) ? &JOINT_OFF[calLeg] : &FOOT_OFF[calLeg];
    *off = constrain(*off + (c == '-' ? -1 : 1), ANGLE_MIN, ANGLE_MAX);
    writeAssemblyPose(false);
  } else return false;
  float val = (calJoint == 0) ? HIP_OFF[calLeg] : (calJoint == 1) ? JOINT_OFF[calLeg] : FOOT_OFF[calLeg];
  Serial.printf("Selected b%d %s, offset = %.0f\n", calLeg + 1, jname[calJoint], val);
  return true;
}

// hold the robot in the air !! + swings the foot forward, - back
int htLeg = 0;
float htDelta = 0; // deg from standing, + is forward
Servos htStand[4];

void hipTestWrite() {
  float side = (htLeg == 0 || htLeg == 2) ? -1 : 1; // left legs are flipped
  Servos s = htStand[htLeg];
  s.hip = htStand[htLeg].hip + side * htDelta;
  writeLeg(htLeg, s);
  float yawStraight = (s.hip - HIP_OFF[htLeg]) / HIP_SIGN[htLeg]; // deg from straight out
  Serial.printf("b%d hip: %+.0f deg from standing (%s), %+.0f from straight-out, servo %.0f%s\n",
                htLeg + 1, htDelta, htDelta >= 0 ? "toward FRONT" : "toward BACK", yawStraight, s.hip,
                (s.hip <= ANGLE_MIN || s.hip >= ANGLE_MAX) ? "  << SERVO LIMIT (13-153)" :
                fabs(yawStraight) > MAX_YAW ? "  (past the code's 60 deg walking limit)" : "");
}

void hipTestStart() {
  if (!standing || inGait) { Serial.println(F("Stand first (g), not walking.")); return; }
  for (int i = 0; i < 4; i++) { htStand[i] = legIK(i, standTarget(i)); writeLeg(i, htStand[i]); }
  hipTestOn = true; htLeg = 0; htDelta = 0;
  Serial.println(F("HIP RANGE TEST. Hold the robot in the air! 1-4 pick leg, + front / - back (5 deg), y = done."));
  hipTestWrite();
}

// true if it used the key
bool handleHipTest(char c) {
  if (c == 'y') {
    if (!hipTestOn) { hipTestStart(); return true; }
    hipTestOn = false;
    for (int i = 0; i < 4; i++) writeLeg(i, htStand[i]);
    Serial.println(F("Hip test done: back to the standing pose."));
    return true;
  }
  if (!hipTestOn) return false;
  if (c >= '1' && c <= '4') {
    writeLeg(htLeg, htStand[htLeg]); // put the last leg back
    htLeg = c - '1'; htDelta = 0;
  } else if (c == '+' || c == '=' || c == '-') {
    htDelta += (c == '-') ? -5 : 5;
    float side = (htLeg == 0 || htLeg == 2) ? -1 : 1;
    float servo = htStand[htLeg].hip + side * htDelta;
    if (servo < ANGLE_MIN || servo > ANGLE_MAX) { htDelta -= (c == '-') ? -5 : 5; Serial.println(F("  (can't go further: servo limit 13-153)")); }
  } else if (c != 'x') { Serial.println(F("Hip test: 1-4 leg, + front / - back, y done, x relax.")); return true; }
  else return false; // x still goes limp
  hipTestWrite();
  return true;
}

float walkDir = 1;
// fixes it if it curves, - is right. 1.0 = 10 deg per cycle
float yawTrim = 0.0;

void adjustTrim(char c) {
  yawTrim = constrain(yawTrim + (c == ',' ? 0.05f : -0.05f), -1.0f, 1.0f);
  Serial.printf("Turn trim %+.2f (%.1f deg/cycle %s) - applies from the next step%s\n", yawTrim, fabs(yawTrim) * 10,
                yawTrim < 0 ? "right" : "left", (walking && !smoothMode) ? "  [only the smooth gait f/r uses it]" : "");
}

void adjustLeftK(char c) {
  leftStrideK = constrain(leftStrideK + (c == ']' ? 0.05f : -0.05f), 0.5f, 1.6f);
  float S = strideFor(walkDir);
  Serial.printf("Left stride x%.2f: right legs %.0f mm, left legs %.0f mm per cycle - applies from the next step%s\n",
                leftStrideK, S, S * leftStrideK, (walking && !smoothMode) ? "  [only the smooth gait f/r uses it]" : "");
}

void adjustLeftHipScale(char c) {
  if (inGait || walking) { Serial.println(F("Stop walking first (s), then < >.")); return; }
  float k = constrain(HIP_SCALE[0] + (c == '>' ? 0.05f : -0.05f), 0.5f, 1.6f);
  HIP_SCALE[0] = HIP_SCALE[2] = k;
  for (int i = 0; i < 4; i++) // check it can still stand
    if (!legIK(i, standTarget(i)).ok) {
      HIP_SCALE[0] = HIP_SCALE[2] = constrain(k + (c == '>' ? -0.05f : 0.05f), 0.5f, 1.6f);
      Serial.println(F("Can't: the stand pose would go past a servo limit."));
      return;
    }
  Serial.printf("Left hip scale x%.2f (b1, b3)   paste: float HIP_SCALE[4] = {%.2f, %.2f, %.2f, %.2f};\n",
                k, HIP_SCALE[0], HIP_SCALE[1], HIP_SCALE[2], HIP_SCALE[3]);
  if (standing && !inAssembly && !hipTestOn)
    for (int i = 0; i < 4; i++) writeLeg(i, legIK(i, standTarget(i))); // show it right away
}

void handle(char c) {
  if (c == '\n' || c == '\r' || c == ' ') return;
  if (c == ',' || c == '.') { adjustTrim(c); return; }
  if (c == '[' || c == ']') { adjustLeftK(c); return; }
  if (c == '<' || c == '>') { adjustLeftHipScale(c); return; }
  if (walking && c != 's' && c != 'x') { Serial.println(F("Walking: only s, x, or , . (turn trim).")); return; }
  if (handleCal(c)) return;
  if (handleHipTest(c)) return;
  if (c == 'z') { enterAssembly(false); return; }
  if (c == '9') { enterAssembly(true); return; }
  if (c == 'g') inAssembly = false;
  if (inAssembly && c != 'x' && c != 'p') { Serial.println(F("In assembly pose: 1-4 h t k + - d, or g to stand, x to relax.")); return; }
  switch (c) {
    case 'g': standUp(); break;
    case 'x': doRelax(); break;
    case '1': case '2': case '3': case '4': liftTest(c - '1'); break;
    case 'a': liftTestAll(); break;
    case 'n': stabilityMargin = max(5.0f, stabilityMargin - 2.5f); Serial.print(F("Margin ")); Serial.println(stabilityMargin, 1); break;
    case 'm': stabilityMargin = min(45.0f, stabilityMargin + 2.5f); Serial.print(F("Margin ")); Serial.println(stabilityMargin, 1); break;
    case 'p': printState(); break;
    case 'i': { // prints the imu for 10 s
      Serial.println(F("IMU check for 10 s. Tilt the robot by hand:"));
      Serial.println(F("  NOSE DOWN  -> pitch should go UP (+)      LEFT SIDE DOWN -> roll should go DOWN (-)"));
      unsigned long t0 = millis(), lastPrint = 0;
      while (millis() - t0 < 10000) {
        imuUpdate();
        if (millis() - lastPrint > 400) {
          lastPrint = millis();
          Serial.printf("  pitch %+5.1f   roll %+5.1f\n", tPitch, tRoll);
        }
        if (Serial.available() && Serial.peek() == 'x') { Serial.read(); doRelax(); break; }
        delay(10);
      }
      Serial.println(F("IMU check done."));
      break;
    }
    case 'w': case 'b': case 'f': case 'r': {
      if (!standing) { Serial.println(F("Stand first (g).")); break; }
      bool smooth = (c == 'f' || c == 'r');
      float dir = (c == 'w' || c == 'f') ? 1 : -1;
      if (inGait && (smooth != smoothMode || dir != walkDir)) { Serial.println(F("Stop first (s), then change gait or direction.")); break; }
      walkDir = dir; smoothMode = smooth;
      inGait = true; walking = true; stopRequested = false;
      Serial.printf("Walking (%s gait, %.0f mm/cycle). s = stop, x = relax.\n", smooth ? "smooth" : "step", STRIDE);
      break;
    }
    case 's':
      if (walking) { stopRequested = true; Serial.println(F("Stopping after this step...")); }
      else if (inGait) { if (smoothMode) smoothEnd(); else endGait(); }
      break;
    case 'u': case 'j':
      STRIDE = constrain(STRIDE + (c == 'u' ? 5.0f : -5.0f), 10.0f, 100.0f);
      Serial.printf("Stride %.0f mm/cycle%s\n", STRIDE, STRIDE > BACK_STRIDE_MAX ? "  (forward only; backward stays at 60)" : "");
      break;
    case 'e': case 'q':
      qMs = constrain(qMs + (c == 'q' ? 200.0f : -200.0f), 1200.0f, 5000.0f);
      Serial.printf("Smooth step time %.0f ms (old step gait takes 3800)\n", qMs);
      break;
    default: help();
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\nbalance_test boot. Keep the robot still..."));
  Wire1.begin(PCA_SDA, PCA_SCL);
  Wire1.setTimeOut(10);
  pwm.begin();
  pwm.setOscillatorFrequency(27488192);
  pwm.setPWMFreq(50);
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096); // starts limp

  Wire.begin(IMU_SDA, IMU_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(10);
  imuOk = imuInit();
  Serial.println(imuOk ? F("IMU ok.") : F("IMU NOT FOUND: test still runs, but watch the body by eye."));

  Serial.println(F("Standing-pose IK check:"));
  for (int i = 0; i < 4; i++) {
    Servos s = legIK(i, standTarget(i));
    Serial.print(F("  b")); Serial.print(i + 1); Serial.print(s.ok ? F(" OK ") : F(" FAIL "));
    Serial.println(s.why);
  }
  help();
}

void loop() {
  imuUpdate();
  if (Serial.available()) handle(Serial.read());
  if (walking) {
    if (smoothMode) { if (!smoothStep(walkDir, 0, yawTrim, false)) walking = false; }
    else walkStep(walkDir);
    if (walking && stopRequested && !relaxed) {
      walking = false; stopRequested = false;
      if (smoothMode) smoothEnd(); else endGait();
    }
  }
  delay(10);
  
}
