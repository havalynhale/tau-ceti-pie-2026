// moves all 12 servos 15 deg at a time, 45 to 120
// serial monitor 115200, newline. + up, - down, x limp
// first + or - turns them on one by one at 45

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int PCA_SDA = 13, PCA_SCL = 14;
const float SERVO_FREQ = 300; // digital servos
const uint32_t OSC_FREQ = 26034545UL; // measured clock
const int US_MIN = 500, US_MAX = 2500; // 0 and 180 deg
const int CHANNELS[16] = {0,1, 2, 3, 4, 5, 6, 7,8, 9, 10, 11, 12, 13, 14, 15};

const float LOW_DEG = 45, HIGH_DEG = 120, STEP_DEG = 15;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire1);
float angle = LOW_DEG;
bool on = false;

void writeAll(float a) {
  int us = US_MIN + (int)(a / 180.0 * (US_MAX - US_MIN));
  for (int i = 0; i < 16; i++) pwm.writeMicroseconds(CHANNELS[i], us);
}

void relax() {
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096);
  on = false;
  Serial.println("Limp. + or - to start again (goes to 45).");
}

// turn them on one at a time bc limp servos jump
const int WAKE_GAP_MS = 300;

bool slowStart() {
  angle = LOW_DEG;
  int us = US_MIN + (int)(angle / 180.0 * (US_MAX - US_MIN));
  Serial.println("Slow start: servos on one at a time...");
  for (int i = 0; i < 16; i++) {
    pwm.writeMicroseconds(CHANNELS[i], us);
    Serial.printf("  ch %d on\n", CHANNELS[i]);
    unsigned long t = millis();
    while (millis() - t < WAKE_GAP_MS) {
      if (Serial.available() && Serial.peek() == 'x') return false; // x stops it
      delay(5);
    }
  }
  on = true;
  Serial.println("Servos on at 45 deg.");
  return true;
}

void glideTo(float target) {
  if (!on) { // first move so turn them on slowly
    if (!slowStart()) return;
    if (target == angle) return;
  }
  while (angle != target) {
    angle += (target > angle) ? 1 : -1;
    if (fabs(target - angle) < 1) angle = target;
    writeAll(angle);
    delay(10);
    if (Serial.available() && Serial.peek() == 'x') return; // x still works
  }
  Serial.printf("All servos at %.0f deg\n", angle);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire1.begin(PCA_SDA, PCA_SCL);
  pwm.begin();
  pwm.setOscillatorFrequency(OSC_FREQ);
  pwm.setPWMFreq(SERVO_FREQ);
  relax();
  Serial.println("rocky_servo_test: + up 15 | - down 15 | x limp   (range 45-120)");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == 'x') relax();
  else if (c == '+' || c == '=') glideTo(on ? min(angle + STEP_DEG, HIGH_DEG) : LOW_DEG);
  else if (c == '-') glideTo(on ? max(angle - STEP_DEG, LOW_DEG) : LOW_DEG);
}
