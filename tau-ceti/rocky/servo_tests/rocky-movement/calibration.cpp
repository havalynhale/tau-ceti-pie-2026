#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

#define SERVO_FREQ 300
#define SERVOMIN 500
#define SERVOMAX 2500
#define ANGLE_MIN 0
#define ANGLE_MAX 180
#define SERVO_RANGE_DEG 180.0

#define OSC_FREQ 27000000

uint16_t usToTicks(float us)
{
    int prescale = (int)(OSC_FREQ / (4096.0 * SERVO_FREQ) + 0.5 - 1);
    float period_us = 1e6 * 4096.0 * (prescale + 1) / OSC_FREQ;
    return us * 4096.0 / period_us;
}

uint16_t TICK_MIN = usToTicks(SERVOMIN);
uint16_t TICK_MAX = usToTicks(SERVOMAX);

const uint8_t Legs[4][3] = {{13, 12, 4}, {9, 11, 2}, {10, 6, 5}, {8, 7, 0}}; // hip, shoulder, knee

const uint8_t Shoulders[4] = {Legs[0][1], Legs[1][1], Legs[2][1], Legs[3][1]};
const uint8_t Hip[4] = {Legs[0][0], Legs[1][0], Legs[2][0], Legs[3][0]};
const uint8_t Knee[4] = {Legs[0][2], Legs[1][2], Legs[2][2], Legs[3][2]};

void writeAngle(int ch, float a)
{
    a = constrain(a, ANGLE_MIN, ANGLE_MAX);
    uint16_t t = TICK_MIN + (a / SERVO_RANGE_DEG) * (TICK_MAX - TICK_MIN);
    pwm.setPWM(ch, 0, t);
}

void setup()
{
    Serial.begin(115200);
    Wire.begin();
    pwm.begin();
    pwm.setOscillatorFrequency(OSC_FREQ);
    pwm.setPWMFreq(SERVO_FREQ);
    delay(10);
    pwm.setPWM(0, 0, 2048); // channel 0: high for 2048 of 4096 ticks = 50% duty
}

void loop()
{
}
