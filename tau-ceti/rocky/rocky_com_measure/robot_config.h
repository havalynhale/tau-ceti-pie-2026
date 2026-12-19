// all the numbers for the rocky sketches
// edit THIS one then run sync_config.bat, it copies it into every sketch folder
// leg 1 front left, 2 front right, 3 back left, 4 back right
// dont stand (g) until the offsets are set !!

#pragma once

const int PCA_SDA = 13, PCA_SCL = 14; // PCA
const int IMU_SDA = 21, IMU_SCL = 22; // imu
const uint8_t PCA_ADDR = 0x40;
const uint8_t IMU_ADDR = 0x68;

const int HIP_CH[4] = {13, 9, 10, 8};
const int JOINT_CH[4] = {1, 11, 6, 7};
const int FOOT_CH[4] = {4, 14, 5, 0};

// digital servos can do 300 Hz, analog ones have to stay at 50
const float SERVO_FREQ = 300;
// measured clock for rockys PCA, pebbles was 27488192
const uint32_t OSC_FREQ = 26034545UL;

const int US_MIN = 500; // pulse at 0 deg
const int US_MAX = 2500; // pulse at the max angle
const float SERVO_RANGE_DEG = 180.0; // deg between the two
// never goes past these (servo degrees)
const float ANGLE_MIN = 10.0;
const float ANGLE_MAX = 170.0;

// mm and degrees, from rockyCAD.step
const float FOOT_PAD = 0.0; // if we add grip pads
const float L1 = 211.0; // thigh
const float L2 = 231.2 + FOOT_PAD; // shin
const float R = 206.9; // body center to hip servo
const float COXA = 72.7; // hip servo to thigh servo
const float LEG_ANGLE[4] = {72, 288, 144, 216}; // where each hip points (0 = forward, 90 = left)

// standing pose
const float STAND_H = 330.0; // how tall it stands
const float STAND_R = 130.0; // how far out the feet go
const float STAND_SWING[4] = {-30, 30, -30, 30}; // swings each foot forward/back

// flip to -1 if its going the wrong way
const float HIP_SIGN[4] = {1, 1, 1, 1};
const float JOINT_SIGN = -1;
const float FOOT_SIGN = -1;
// servo angles for legs straight out
// put the horns on w every servo at 90 and the leg in its standing shape (send 9)
float HIP_OFF[4] = {90, 90, 90, 90};
float JOINT_OFF[4] = {60, 60, 60, 60};
float FOOT_OFF[4] = {163, 163, 163, 163};
// servo degrees per real degree
float HIP_SCALE[4] = {1.0, 1.0, 1.0, 1.0};

const float MAX_YAW = 60.0; // max hip twist
const float MIN_HIP_DIST = 5.0; // foot cant get closer to the hip than this

const float COM_X = 0.0; // mm forward of center
const float COM_Y = 0.0; // mm left of center
float stabilityMargin = 30.0; // mm, how far inside the 3 feet the CoM stays. starts safe

float STRIDE = 40.0; // mm per 4 steps, start small
const float STRIDE_MAX = 200.0; // max for u
const float BACK_STRIDE_MAX = 120.0; // max going backward
const float LIFT = 70.0; // mm, how high the feet lift
const float SAG_COMP = 10.0; // mm, the 2 legs next to it push down so it doesnt sag
const int ORDER[4] = {2, 0, 3, 1}; // goes 3 1 4 2
float qMs = 2400; // ms per step
float yawTrim = 0.0; // fixes it if it curves, - is right
float leftStrideK = 1.0; // left legs step this much x the right ones

// x forward, y left, z up
const int IMU_MAP[3] = {1, 0, 2}; // check w i
const float IMU_SIGN[3] = {1, -1, 1}; // check w i
