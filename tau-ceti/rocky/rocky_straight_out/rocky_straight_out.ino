// puts every leg straight out when it turns on, no serial needed

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include "robot_config.h"

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR, Wire1);

void writeServo(int ch, float a) {
  a = constrain(a, ANGLE_MIN, ANGLE_MAX);
  pwm.writeMicroseconds(ch, US_MIN + (int)(a / SERVO_RANGE_DEG * (US_MAX - US_MIN)));
}

void setup() {
  Wire1.begin(PCA_SDA, PCA_SCL);
  pwm.begin();
  pwm.setOscillatorFrequency(OSC_FREQ);
  pwm.setPWMFreq(SERVO_FREQ);

  for (int L = 0; L < 4; L++) {
    writeServo(HIP_CH[L],   HIP_OFF[L]);   delay(200);
    writeServo(JOINT_CH[L], JOINT_OFF[L]); delay(200);
    writeServo(FOOT_CH[L],  FOOT_OFF[L]);  delay(200);
  }
}

void loop() {}
