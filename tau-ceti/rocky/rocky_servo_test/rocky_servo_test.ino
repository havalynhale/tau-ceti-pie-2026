// rocky_servo_test.ino moves ALL 12 servos together at 15 degrees at a time
//
// Serial Monitor: 115200 baud, line ending "Newline". Type a key, press Enter.
//   +   up 15 deg     (45 -> 60 -> 75 -> 90 -> 105 -> 120, stops at 120)
//   -   down 15 deg   (stops at 45)
//   x   all servos limp
//
// Servos stay limp until the first + or -, which moves them to 45.
// Every move glides (about 1 deg every 10 ms) so the legs don't snap.

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int PCA_SDA = 13, PCA_SCL = 14;
const float SERVO_FREQ = 300;            // digital servos
const uint32_t OSC_FREQ = 26034545UL;    // Rocky's measured PCA clock
const int US_MIN = 500, US_MAX = 2500;   // pulse at 0 and 180 deg
const int CHANNELS[12] = {1, 2, 3, 4, 5, 6, 8, 9, 10, 12, 13, 14};

const float LOW_DEG = 45, HIGH_DEG = 120, STEP_DEG = 15;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire1);
float angle = LOW_DEG;
bool on = false;

void writeAll(float a) {
  int us = US_MIN + (int)(a / 180.0 * (US_MAX - US_MIN));
  for (int i = 0; i < 12; i++) pwm.writeMicroseconds(CHANNELS[i], us);
}

void relax() {
  for (int ch = 0; ch < 16; ch++) pwm.setPWM(ch, 0, 4096);
  on = false;
  Serial.println("Limp. + or - to start again (goes to 45).");
}

void glideTo(float target) {
  if (!on) {                         // first move: jump to 45, nothing to glide from
    angle = LOW_DEG; writeAll(angle); on = true;
    Serial.println("Servos on at 45 deg.");
    if (target == angle) return;
  }
  while (angle != target) {
    angle += (target > angle) ? 1 : -1;
    if (fabs(target - angle) < 1) angle = target;
    writeAll(angle);
    delay(10);
    if (Serial.available() && Serial.peek() == 'x') return;   // let x interrupt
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
