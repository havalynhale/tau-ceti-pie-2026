// calibrates one leg at a time, serial monitor 115200, newline
// 1-4 pick the leg, x limp
// 9 all 3 servos to 90, put the horns on w the leg in its standing shape
// z leg straight out, h t k pick the joint, + - 1 deg, ] [ 5 deg, d print offsets
// s stand, u lift the foot. if it goes the wrong way flip that SIGN
// hold the leg for the first command bc its gonna jump

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "robot_config.h"
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR, Wire1);

struct Vec3 { float x, y, z; };
int leg = 0, joint = 0; // leg 0-3, joint 0 hip 1 thigh 2 knee
float cur[3] = {90, 90, 90}; // last angles
bool known = false; // false until it moves once
enum Pose { NONE, NINETY, STRAIGHT, STAND, LIFTED } pose = NONE;
const char* JN[3] = {"hip", "thigh", "knee"};

int chOf(int j) { return j == 0 ? HIP_CH[leg] : j == 1 ? JOINT_CH[leg] : FOOT_CH[leg]; }
float* offOf(int j) { return j == 0 ? &HIP_OFF[leg] : j == 1 ? &JOINT_OFF[leg] : &FOOT_OFF[leg]; }

void writeAngle(int ch, float a) {
  a = constrain(a, ANGLE_MIN, ANGLE_MAX);
  pwm.writeMicroseconds(ch, US_MIN + (int)(a / SERVO_RANGE_DEG * (US_MAX - US_MIN)));
}

void relax() {
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096);
  known = false; pose = NONE;
  Serial.println(F("Relaxed (all servos limp)."));
}

// moves the leg slowly
void moveTo(const float tgt[3], int ms) {
  if (!known) { for (int j = 0; j < 3; j++) cur[j] = tgt[j]; ms = 0; known = true; }
  float from[3] = {cur[0], cur[1], cur[2]};
  for (int t = 10; t <= ms; t += 10) {
    float u = (float)t / ms, e = u * u * (3 - 2 * u);
    for (int j = 0; j < 3; j++) writeAngle(chOf(j), from[j] + (tgt[j] - from[j]) * e);
    delay(10);
  }
  for (int j = 0; j < 3; j++) { cur[j] = tgt[j]; writeAngle(chOf(j), tgt[j]); }
}

bool legIK(Vec3 P, float out[3]) {
  float V = radians(LEG_ANGLE[leg]);
  Vec3 h = { R * cos(V), R * sin(V), 0 };
  float vx = P.x - h.x, vy = P.y - h.y, rh = sqrt(vx * vx + vy * vy);
  float yaw = degrees(atan2(vy, vx)) - LEG_ANGLE[leg];
  while (yaw > 180) yaw -= 360;
  while (yaw < -180) yaw += 360;
  float r = rh - COXA, y = P.z, d = sqrt(r * r + y * y);
  if (!(d >= fabs(L1 - L2) && d <= L1 + L2)) return false;
  float tK = acos(constrain((d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1.0, 1.0));
  float tT = atan2(y, r) + atan2(L2 * sin(tK), L1 + L2 * cos(tK));
  out[0] = HIP_OFF[leg] + HIP_SIGN[leg] * yaw * HIP_SCALE[leg];
  out[1] = JOINT_OFF[leg] + JOINT_SIGN * degrees(tT);
  out[2] = FOOT_OFF[leg] + FOOT_SIGN * degrees(tK);
  return true;
}

Vec3 standTarget(float lift) {
  float V = radians(LEG_ANGLE[leg]), a = radians(LEG_ANGLE[leg] + STAND_SWING[leg]);
  float out = COXA + STAND_R;
  return { R * cos(V) + out * cos(a), R * sin(V) + out * sin(a), -STAND_H + lift };
}

void report() {
  Serial.printf("b%d servos: hip %.0f  thigh %.0f  knee %.0f   | selected: %s (offset %.0f)\n",
                leg + 1, cur[0], cur[1], cur[2], JN[joint], *offOf(joint));
}

void goPose(Pose p) {
  float t[3];
  if (p == NINETY) { t[0] = t[1] = t[2] = 90; }
  else if (p == STRAIGHT) { t[0] = HIP_OFF[leg]; t[1] = JOINT_OFF[leg]; t[2] = FOOT_OFF[leg]; }
  else {
    if (!legIK(standTarget(p == LIFTED ? 60 : 0), t)) { Serial.println(F("Pose out of reach - check geometry in robot_config.h")); return; }
    for (int j = 0; j < 3; j++)
      if (t[j] < ANGLE_MIN || t[j] > ANGLE_MAX) Serial.printf("  warning: %s needs %.0f (limit %.0f-%.0f)\n", JN[j], t[j], ANGLE_MIN, ANGLE_MAX);
  }
  moveTo(t, 1200);
  pose = p;
  const char* names[] = {"", "ALL 90 (fit the horns in the standing shape)", "STRAIGHT OUT + FLAT (z)",
                         "STANDING", "FOOT LIFTED 60 mm (should go straight UP)"};
  Serial.println(names[p]);
  report();
}

void printOffsets() {
  Serial.printf("\nb%d: hip %.0f, thigh %.0f, knee %.0f\n", leg + 1, HIP_OFF[leg], JOINT_OFF[leg], FOOT_OFF[leg]);
  Serial.println(F("Paste into rocky/robot_config.h (then run sync_config.bat):"));
  Serial.printf("float HIP_OFF[4]   = {%.0f, %.0f, %.0f, %.0f};\n", HIP_OFF[0], HIP_OFF[1], HIP_OFF[2], HIP_OFF[3]);
  Serial.printf("float JOINT_OFF[4] = {%.0f, %.0f, %.0f, %.0f};\n", JOINT_OFF[0], JOINT_OFF[1], JOINT_OFF[2], JOINT_OFF[3]);
  Serial.printf("float FOOT_OFF[4]  = {%.0f, %.0f, %.0f, %.0f};\n", FOOT_OFF[0], FOOT_OFF[1], FOOT_OFF[2], FOOT_OFF[3]);
  Serial.println(F("(Offsets of legs you haven't calibrated in this session are the config's values.)\n"));
}

void help() {
  Serial.println(F("\nROCKY LEG CALIBRATION   1-4 leg | 9 all-90 | z straight | s stand | u lift foot | x relax"));
  Serial.println(F("                        h t k joint | + - nudge 1 | ] [ nudge 5 | d print offsets | ? help"));
  Serial.printf("Leg b%d (channels %d %d %d). %.0f Hz, %d-%d us = %.0f deg.\n",
                leg + 1, HIP_CH[leg], JOINT_CH[leg], FOOT_CH[leg], SERVO_FREQ, US_MIN, US_MAX, SERVO_RANGE_DEG);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire1.begin(PCA_SDA, PCA_SCL);
  pwm.begin();
  pwm.setOscillatorFrequency(OSC_FREQ);
  pwm.setPWMFreq(SERVO_FREQ);
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096); // starts limp
  help();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n' || c == '\r' || c == ' ') return;
  if (c >= '1' && c <= '4') {
    int n = c - '1';
    if (n != leg) { if (known) relax(); leg = n; }
    Serial.printf("Leg b%d selected (channels %d %d %d). Send 9, z or s to move it.\n", leg + 1, HIP_CH[leg], JOINT_CH[leg], FOOT_CH[leg]);
    return;
  }
  switch (c) {
    case '9': goPose(NINETY); break;
    case 'z': goPose(STRAIGHT); break;
    case 's': goPose(STAND); break;
    case 'u': goPose(LIFTED); break;
    case 'x': relax(); break;
    case 'd': printOffsets(); break;
    case 'h': joint = 0; report(); break;
    case 't': joint = 1; report(); break;
    case 'k': joint = 2; report(); break;
    case '+': case '=': case '-': case ']': case '[': {
      if (pose != STRAIGHT) { Serial.println(F("Nudge offsets in the straight pose: send z first.")); break; }
      float step = (c == ']' || c == '[') ? 5 : 1;
      if (c == '-' || c == '[') step = -step;
      float* o = offOf(joint);
      *o = constrain(*o + step, ANGLE_MIN, ANGLE_MAX);
      float t[3] = {HIP_OFF[leg], JOINT_OFF[leg], FOOT_OFF[leg]};
      moveTo(t, 150);
      report();
      break;
    }
    case '?': help(); break;
    default: Serial.println(F("? for help"));
  }
}
