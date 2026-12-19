// slowly moves all 12 servos from 45 to HIP_OFF / JOINT_OFF / FOOT_OFF
// serial monitor 115200, newline
// g go, b back to 45, x limp, [ slower, ] faster

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "robot_config.h"

const float START_DEG   = 45; // everything starts here
const int   WAKE_GAP_MS = 300; // ms between servos
const int   STEP_MS     = 20; // ms between updates
float GLIDE_DEG_S       = 15; // deg/s

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire1);

int   ch[12]; // PCA channels
float pose[12]; // standing angles
float cur[12]; // last angle
bool  on = false;

bool xPressed() { return Serial.available() && Serial.peek() == 'x'; }

void writeServo(int i, float a) {
  a = constrain(a, ANGLE_MIN, ANGLE_MAX);
  cur[i] = a;
  pwm.writeMicroseconds(ch[i], US_MIN + (int)(a / SERVO_RANGE_DEG * (US_MAX - US_MIN)));
}

void relax() {
  for (int c = 0; c < 16; c++) pwm.setPWM(c, 0, 4096);
  on = false;
  Serial.println("Limp. g to start again.");
}

// turn them on one at a time bc limp servos jump
bool wake() {
  Serial.println("Waking servos at 45, one at a time...");
  for (int i = 0; i < 12; i++) {
    writeServo(i, START_DEG);
    unsigned long t = millis();
    while (millis() - t < WAKE_GAP_MS) { if (xPressed()) return false; delay(5); }
  }
  on = true;
  return true;
}

// all of them finish at the same time
bool glide(const float target[12]) {
  float from[12], biggest = 0;
  for (int i = 0; i < 12; i++) {
    from[i] = cur[i];
    biggest = max(biggest, fabsf(constrain(target[i], ANGLE_MIN, ANGLE_MAX) - from[i]));
  }
  unsigned long ms = (unsigned long)(biggest / GLIDE_DEG_S * 1000);
  Serial.printf("Gliding: longest trip %.0f deg at %.0f deg/s = %.1f s\n",
                biggest, GLIDE_DEG_S, ms / 1000.0);
  unsigned long t0 = millis();
  while (true) {
    unsigned long el = millis() - t0;
    float f = (ms == 0 || el >= ms) ? 1.0 : (float)el / ms;
    for (int i = 0; i < 12; i++) writeServo(i, from[i] + (target[i] - from[i]) * f);
    if (f >= 1.0) return true;
    if (xPressed()) return false;
    delay(STEP_MS);
  }
}

void printPose() {
  Serial.print("Now: ");
  for (int i = 0; i < 12; i++) Serial.printf("ch%d=%.0f ", ch[i], cur[i]);
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  for (int L = 0; L < 4; L++) {
    ch[L * 3 + 0] = HIP_CH[L];   pose[L * 3 + 0] = HIP_OFF[L];
    ch[L * 3 + 1] = JOINT_CH[L]; pose[L * 3 + 1] = JOINT_OFF[L];
    ch[L * 3 + 2] = FOOT_CH[L];  pose[L * 3 + 2] = FOOT_OFF[L];
  }
  Wire1.begin(PCA_SDA, PCA_SCL);
  pwm.begin();
  pwm.setOscillatorFrequency(OSC_FREQ);
  pwm.setPWMFreq(SERVO_FREQ);
  relax();
  Serial.printf("rocky_slow_pose: g go | b back to 45 | x limp | [ slower ] faster  (%.0f deg/s)\n",
                GLIDE_DEG_S);
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'x') relax();
  else if (c == '[') { GLIDE_DEG_S = max(2.0f, GLIDE_DEG_S - 5);  Serial.printf("Speed %.0f deg/s\n", GLIDE_DEG_S); }
  else if (c == ']') { GLIDE_DEG_S = min(90.0f, GLIDE_DEG_S + 5); Serial.printf("Speed %.0f deg/s\n", GLIDE_DEG_S); }
  else if (c == 'g') {
    if (!on && !wake()) return;
    if (glide(pose)) { Serial.println("At standing pose."); printPose(); }
  }
  else if (c == 'b') {
    if (!on) { Serial.println("Servos are limp -- press g first."); return; }
    float home[12];
    for (int i = 0; i < 12; i++) home[i] = START_DEG;
    if (glide(home)) Serial.println("All at 45.");
  }
}
