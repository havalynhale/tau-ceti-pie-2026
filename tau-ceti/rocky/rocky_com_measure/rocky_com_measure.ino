// finds the center of mass by lifting each leg until it dips
// serial monitor 115200, newline. g stand, c start (~4 min), x limp
// keep a hand near it, then paste the numbers into robot_config.h

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include "robot_config.h"
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR, Wire1);

const float START_MARGIN = 35.0; // starts safe
const float STEP_MARGIN  = 2.5;
const float MIN_MARGIN   = 0.0, MAX_MARGIN = 55.0;
const float DIP_DEG = 3.0; // counts as a dip
const float TIP_DEG = 6.0; // too much, put the foot down
const unsigned long SHIFT_MS = 1000, LIFT_MS = 1000, HOLD_MS = 1500, LOWER_MS = 1000;

struct Vec3 { float x, y, z; };
struct Servos { float hip, joint, foot; bool ok; };

bool standing = false, relaxed = true;
Vec3 offsetNow[4] = {{0,0,0},{0,0,0},{0,0,0},{0,0,0}};

bool imuOk = false;
float tRoll = 0, tPitch = 0, refRoll = 0, refPitch = 0, peakToward = 0;
float watchUx = 0, watchUy = 0;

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
bool imuAccel(float r[3]) {
  Wire.beginTransmission(IMU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(IMU_ADDR, (uint8_t)6) != 6) return false;
  int16_t v[3];
  for (int k = 0; k < 3; k++) { uint8_t hi = Wire.read(), lo = Wire.read(); v[k] = (int16_t)((hi << 8) | lo); }
  float s[3] = {v[0] / 16384.0f, v[1] / 16384.0f, v[2] / 16384.0f};
  for (int k = 0; k < 3; k++) r[k] = IMU_SIGN[k] * s[IMU_MAP[k]]; // fixes how its mounted
  return true;
}
float tiltToward() { // how far its tipping toward the lifted foot
  return (tPitch - refPitch) * watchUx - (tRoll - refRoll) * watchUy;
}
void imuUpdate() {
  if (!imuOk) return;
  float a[3];
  if (!imuAccel(a)) return;
  float r = degrees(atan2(a[1], a[2]));
  float p = degrees(atan2(-a[0], sqrt(a[1] * a[1] + a[2] * a[2])));
  tRoll += 0.12f * (r - tRoll);
  tPitch += 0.12f * (p - tPitch);
  float t = tiltToward();
  if (t > peakToward) peakToward = t;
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
  Servos s; s.ok = true;
  Vec3 h = hipPosition(i);
  Vec3 v = { P.x - h.x, P.y - h.y, P.z - h.z };
  float rh = sqrt(v.x * v.x + v.y * v.y);
  if (rh < MIN_HIP_DIST) s.ok = false;
  float yaw = degrees(atan2(v.y, v.x)) - LEG_ANGLE[i];
  while (yaw > 180) yaw -= 360;
  while (yaw < -180) yaw += 360;
  float r = rh - COXA, y = v.z, d = sqrt(r * r + y * y);
  if (!(d >= fabs(L1 - L2) && d <= L1 + L2)) s.ok = false;
  float c = constrain((d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1.0, 1.0);
  float tK = acos(c);
  float tT = atan2(y, r) + atan2(L2 * sin(tK), L1 + L2 * cos(tK));
  s.hip   = HIP_OFF[i]   + HIP_SIGN[i] * yaw * HIP_SCALE[i];
  s.joint = JOINT_OFF[i] + JOINT_SIGN  * degrees(tT);
  s.foot  = FOOT_OFF[i]  + FOOT_SIGN   * degrees(tK);
  if (fabs(yaw) > MAX_YAW || !(inRange(s.hip) && inRange(s.joint) && inRange(s.foot))) s.ok = false;
  return s;
}

Vec3 standTarget(int i) {
  Vec3 h = hipPosition(i);
  float a = radians(LEG_ANGLE[i] + STAND_SWING[i]), out = COXA + STAND_R;
  return { h.x + out * cos(a), h.y + out * sin(a), -STAND_H };
}

int diagonalPartner(int leg) { return (leg == 0) ? 3 : (leg == 3) ? 0 : (leg == 1) ? 2 : 1; }

// which way to lean before lifting leg L
void neighbours(int L, int &a, int &b) {
  int p = diagonalPartner(L); a = -1; b = -1;
  for (int k = 0; k < 4; k++) { if (k == L || k == p) continue; if (a < 0) a = k; else b = k; }
}
Vec3 shiftDir(int L) {
  int a, b; neighbours(L, a, b);
  Vec3 A = standTarget(a), B = standTarget(b), P = standTarget(diagonalPartner(L));
  float ex = B.x - A.x, ey = B.y - A.y, n = sqrt(ex * ex + ey * ey);
  float nx = -ey / n, ny = ex / n;
  if ((P.x - A.x) * nx + (P.y - A.y) * ny < 0) { nx = -nx; ny = -ny; }
  return { nx, ny, 0 };
}

float triMargin(float qx, float qy, const float tx[3], const float ty[3]) {
  float best = 1e9;
  for (int k = 0; k < 3; k++) {
    int a = k, b = (k + 1) % 3, o = (k + 2) % 3;
    float ex = tx[b] - tx[a], ey = ty[b] - ty[a], n = sqrt(ex * ex + ey * ey);
    float nx = -ey / n, ny = ex / n;
    if ((tx[o] - tx[a]) * nx + (ty[o] - ty[a]) * ny < 0) { nx = -nx; ny = -ny; }
    best = min(best, (qx - tx[a]) * nx + (qy - ty[a]) * ny);
  }
  return best;
}

// how far to lean for this margin, -1 = cant
float shiftForMargin(int L, float margin) {
  float tx[3], ty[3]; int j = 0;
  for (int k = 0; k < 4; k++) { if (k == L) continue; Vec3 p = standTarget(k); tx[j] = p.x; ty[j] = p.y; j++; }
  Vec3 n = shiftDir(L);
  for (int i = 0; i <= 160; i++) {
    float t = i * 0.5f;
    if (triMargin(COM_X + n.x * t, COM_Y + n.y * t, tx, ty) >= margin) return t;
  }
  return -1;
}

// distance from the tipping edge
float edgeDist(int L, float qx, float qy) {
  int a, b; neighbours(L, a, b);
  Vec3 A = standTarget(a), n = shiftDir(L);
  return (qx - A.x) * n.x + (qy - A.y) * n.y;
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
  relaxed = true; standing = false;
  for (int i = 0; i < 4; i++) offsetNow[i] = {0, 0, 0};
  Serial.println(F("RELAXED. All servos limp. g to stand again."));
}
void pollX() {
  while (Serial.available()) if (Serial.read() == 'x') doRelax();
}
bool rampFeet(Vec3 to[4], unsigned long ms, float tipLimit = 0) {
  Vec3 from[4];
  for (int i = 0; i < 4; i++) from[i] = offsetNow[i];
  unsigned long start = millis();
  while (true) {
    float f = min(1.0f, (millis() - start) / (float)ms);
    for (int i = 0; i < 4; i++) {
      Vec3 o = { from[i].x + (to[i].x - from[i].x) * f, from[i].y + (to[i].y - from[i].y) * f,
                 from[i].z + (to[i].z - from[i].z) * f };
      Servos s = legIK(i, addVec(standTarget(i), o));
      if (s.ok) { writeLeg(i, s); offsetNow[i] = o; }
    }
    imuUpdate(); pollX();
    if (relaxed) return false;
    if (tipLimit > 0 && tiltToward() > tipLimit) return false;
    if (f >= 1) return true;
    delay(20);
  }
}
void waitImu(unsigned long ms) {
  unsigned long t = millis();
  while (millis() - t < ms && !relaxed) { imuUpdate(); pollX(); delay(10); }
}

void standUp() {
  Servos target[4];
  for (int i = 0; i < 4; i++) {
    target[i] = legIK(i, standTarget(i));
    if (!target[i].ok) { Serial.printf("Stand pose unreachable for b%d\n", i + 1); return; }
  }
  if (standing) { Vec3 home[4] = {{0,0,0},{0,0,0},{0,0,0},{0,0,0}}; rampFeet(home, 800); Serial.println(F("Standing.")); return; }
  relaxed = false;
  for (int i = 0; i < 4; i++) {
    Servos mid = {90, 90, 90, true};
    unsigned long start = millis();
    while (true) {
      float f = min(1.0f, (millis() - start) / 2000.0f);
      Servos s = { mid.hip + (target[i].hip - mid.hip) * f, mid.joint + (target[i].joint - mid.joint) * f,
                   mid.foot + (target[i].foot - mid.foot) * f, true };
      writeLeg(i, s); pollX();
      if (relaxed) return;
      if (f >= 1) break;
      delay(20);
    }
    offsetNow[i] = {0, 0, 0};
    waitImu(800);
  }
  standing = true;
  Serial.println(F("Standing. Send c to start the measurement."));
}

// 0 = fine, 1 = dipped, 2 = tipped, -1 = couldnt do it
int tryLift(int L, float margin, float &shiftOut) {
  float t = shiftForMargin(L, margin);
  if (t < 0) return -1;
  shiftOut = t;
  Vec3 n = shiftDir(L);
  Vec3 pShift[4], pLift[4], home[4];
  for (int i = 0; i < 4; i++) {
    pShift[i] = { -n.x * t, -n.y * t, 0 };
    pLift[i]  = pShift[i];
    home[i]   = {0, 0, 0};
    if (i == L) pLift[i].z = LIFT;
    else if (i != diagonalPartner(L)) pLift[i].z = -SAG_COMP;
  }
  for (int i = 0; i < 4; i++)
    if (!legIK(i, addVec(standTarget(i), pShift[i])).ok || !legIK(i, addVec(standTarget(i), pLift[i])).ok) return -1;

  if (!rampFeet(pShift, SHIFT_MS)) return -1;
  waitImu(500);
  refRoll = tRoll; refPitch = tPitch; peakToward = 0;
  Vec3 c = standTarget(L);
  float nn = sqrt(c.x * c.x + c.y * c.y);
  watchUx = c.x / nn; watchUy = c.y / nn;

  bool held = rampFeet(pLift, LIFT_MS, TIP_DEG);
  if (held) {
    unsigned long t0 = millis();
    while (millis() - t0 < HOLD_MS && !relaxed) {
      imuUpdate(); pollX();
      if (tiltToward() > TIP_DEG) { held = false; break; }
      delay(10);
    }
  }
  if (relaxed) return -1;
  float peak = peakToward;
  rampFeet(pShift, held ? LOWER_MS : 300);
  rampFeet(home, SHIFT_MS);
  waitImu(300);
  int res = !held ? 2 : (peak > DIP_DEG ? 1 : 0);
  Serial.printf("  b%d  margin %4.1f  shift %4.1f mm  dip %4.1f deg  -> %s\n", L + 1, margin, t, max(0.0f, peak),
                res == 0 ? "OK" : res == 1 ? "DIPPED" : "TIPPED");
  return res;
}

// finds the margin where this leg starts dipping
bool findThreshold(int L, float &mThresh, float &tThresh) {
  float m = START_MARGIN, t, okM = -1, dipM = -1;
  int r = tryLift(L, m, t);
  if (r < 0) return false;
  if (r == 0) { // fine so go down until it dips
    okM = m;
    while (m - STEP_MARGIN >= MIN_MARGIN) {
      m -= STEP_MARGIN;
      r = tryLift(L, m, t);
      if (r < 0) return false;
      if (r > 0) { dipM = m; break; }
      okM = m;
    }
    if (dipM < 0) { Serial.printf("  b%d never dipped down to %.1f: using that as its limit\n", L + 1, MIN_MARGIN); dipM = okM - STEP_MARGIN; }
  } else { // already dipping so go up
    dipM = m;
    while (m + STEP_MARGIN <= MAX_MARGIN) {
      m += STEP_MARGIN;
      r = tryLift(L, m, t);
      if (r < 0) return false;
      if (r == 0) { okM = m; break; }
      dipM = m;
    }
    if (okM < 0) { Serial.printf("  b%d still dips at %.1f: something else is wrong (check that leg)\n", L + 1, MAX_MARGIN); return false; }
  }
  mThresh = (okM + dipM) / 2;
  tThresh = shiftForMargin(L, mThresh);
  if (tThresh < 0) tThresh = shiftForMargin(L, okM);
  return tThresh >= 0;
}

// cramers rule
bool solve3(float A[3][3], float b[3], float x[3]) {
  auto det = [](float M[3][3]) {
    return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
         + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
  };
  float D = det(A);
  if (fabs(D) < 1e-6) return false;
  for (int c = 0; c < 3; c++) {
    float M[3][3];
    for (int r = 0; r < 3; r++) for (int k = 0; k < 3; k++) M[r][k] = (k == c) ? b[r] : A[r][k];
    x[c] = det(M) / D;
  }
  return true;
}

void runMeasurement() {
  if (!standing) { Serial.println(F("Stand first (g).")); return; }
  if (!imuOk) { Serial.println(F("No IMU: can't measure.")); return; }
  Serial.println(F("\n=== Measuring. ~4 min. x = stop at any time. ==="));
  float d[4], nx[4], ny[4], mth[4];
  int legs[4], n = 0;
  for (int k = 0; k < 4; k++) {
    int L = ORDER[k];
    Serial.printf("Leg b%d:\n", L + 1);
    float m, t;
    if (!findThreshold(L, m, t)) { if (relaxed) return; Serial.printf("  b%d: no result, skipped\n", L + 1); continue; }
    Vec3 s = shiftDir(L);
    // where we thought the CoM was when it dipped
    d[n] = edgeDist(L, COM_X + s.x * t, COM_Y + s.y * t);
    nx[n] = s.x; ny[n] = s.y; mth[n] = m; legs[n] = L; n++;
    Serial.printf("  => b%d starts dipping at margin %.2f (shift %.1f mm)\n", L + 1, m, t);
  }
  if (n < 3) { Serial.println(F("Not enough legs measured (need 3+). Nothing to fit.")); return; }

  // real CoM is the same distance from the edge at every dip, so least squares it
  float A[3][3] = {{0,0,0},{0,0,0},{0,0,0}}, b[3] = {0,0,0};
  for (int i = 0; i < n; i++) {
    float row[3] = { -nx[i], -ny[i], 1 };
    for (int r = 0; r < 3; r++) { b[r] += row[r] * d[i]; for (int c = 0; c < 3; c++) A[r][c] += row[r] * row[c]; }
  }
  float x[3];
  if (!solve3(A, b, x)) { Serial.println(F("Fit failed (legs too similar).")); return; }
  float dX = x[0], dY = x[1], mStar = x[2];
  float res = 0;
  for (int i = 0; i < n; i++) { float e = d[i] + dX * nx[i] + dY * ny[i] - mStar; res += e * e; }
  float newX = COM_X + dX, newY = COM_Y + dY;
  float rms = sqrt(res / n);
  float newMargin = ceil((mStar + 5.0f) / 2.5f) * 2.5f;

  Serial.println(F("\n=== RESULT ==="));
  for (int i = 0; i < n; i++) Serial.printf("  b%d dipped at margin %.2f\n", legs[i] + 1, mth[i]);
  Serial.printf("Centre of mass: %.1f mm forward, %.1f mm left  (old estimate %.1f, %.1f; moved %.1f mm)\n",
                newX, newY, COM_X, COM_Y, sqrt(dX * dX + dY * dY));
  Serial.printf("With that, every leg starts dipping at a true margin of about %.1f mm (fit error %.1f mm)\n", mStar, rms);
  if (sqrt(dX * dX + dY * dY) > 40 || rms > 5)
    Serial.println(F("WARNING: big change or poor fit. Run it again before trusting it."));
  Serial.println(F("\nPASTE THESE into rocky/robot_config.h, then run sync_config.bat:"));
  Serial.printf("const float COM_X = %.1f;\n", newX);
  Serial.printf("const float COM_Y = %.1f;\n", newY);
  Serial.printf("float stabilityMargin = %.1f;   // dip point %.1f + 5 buffer\n", newMargin, mStar);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("\ncom_measure boot. Keep the robot still..."));
  Wire1.begin(PCA_SDA, PCA_SCL); Wire1.setTimeOut(10);
  pwm.begin(); pwm.setOscillatorFrequency(OSC_FREQ); pwm.setPWMFreq(SERVO_FREQ);
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096);
  Wire.begin(IMU_SDA, IMU_SCL); Wire.setClock(400000); Wire.setTimeOut(10);
  imuOk = imuInit();
  Serial.println(imuOk ? F("IMU ok.") : F("IMU NOT FOUND: can't measure."));
  Serial.println(F("g = stand | c = start measurement (~4 min) | x = relax"));
}

void loop() {
  imuUpdate();
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'g') standUp();
    else if (c == 'c') runMeasurement();
    else if (c == 'x') doRelax();
    else if (c != '\n' && c != '\r') Serial.println(F("g = stand | c = start measurement | x = relax"));
  }
  delay(10);
}
