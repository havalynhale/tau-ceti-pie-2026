// all the numbers for rocky (servo/PWM stuff is in servos.cpp)
// leg 1 front left, 2 front right, 3 back left, 4 back right
#pragma once

#include <stdint.h>

const bool USE_IMU = true; // false = ignore the imu
const int IMU_SDA = 21, IMU_SCL = 22;
const uint8_t IMU_ADDR = 0x68;
// x forward, y left, z up
// imu is mounted upside down so x and z are flipped
const int IMU_MAP[3] = {0, 1, 2};
const float IMU_SIGN[3] = {-1, 1, -1};

// mm and degrees, from rockyCAD.step
const float FOOT_PAD = 0.0; // if we add grip pads
const float L1 = 211.0; // thigh
const float L2 = 231.2 + FOOT_PAD; // shin
const float R_BODY = 206.9; // body center to hip servo
const float COXA = 72.7; // hip servo to thigh servo
const float LEG_ANGLE[4] = {72, 288, 144, 216}; // where each hip points (0 = forward, 90 = left)

const float STAND_H = 365.0; // how tall it stands, 350 makes leg 1 hit the casing
const float STAND_R = 165.0; // how far out the feet go, 165 puts them under the knees so less load
const float STAND_SWING[4] = {-40, 40, -30, 30}; // front at 40 makes it sway less
// mm to raise each corner, + is higher
const float STAND_TRIM[4] = {0, 0, 0, 0};
// what the imu reads when its actually level, only used if k was never run
const float LEVEL_ROLL = -5.0;
const float LEVEL_PITCH = -1.0;
const float LEVEL_TOL = 0.5; // deg, close enough
const float LEVEL_GAIN = 0.8; // under 1 so it doesnt overshoot
const float LEVEL_MAX_TRIM = 60.0; // mm, max per corner
const int LEVEL_MAX_TRIES = 12;
const float LEVEL_MOVE_MS = 800; // ms per move

const float REST_DROP = 70.0; // how far it crouches, belly on the floor so the servos can chill
const float REST_MS = 2500; // ms, slow so it lands soft

// servo angles for legs straight out (z pose), leg 1 2 3 4
const float HIP_OFF[4] = {100.0, 80.0, 95.0, 90.0};
const float JOINT_OFF[4] = {104.8, 101.8, 99.8, 99.8};
const float FOOT_OFF[4] = {110.2, 114.2, 110.2, 110.2};

// which way each joint turns, flip the sign if its going the wrong way
const float HIP_SIGN[4] = {1, 1, 1, 1};
const float JOINT_SIGN = 1;
const float FOOT_SIGN = -1;
// servo degrees per real degree, 270 servos need 180/270
const float HIP_SCALE[4] = {1.0, 1.0, 1.0, 1.0}; // 40 kg, 180 deg
const float JOINT_SCALE = 1.0; // 80 kg, 180 deg
const float FOOT_SCALE = 180.0 / 270.0; // 25 kg, 270 deg

const float ANGLE_MIN = 10.0; // never goes past these (servo degrees)
const float ANGLE_MAX = 170.0;
const float SHOULDER_MAX[4] = {120, 120, 120, 120}; // so the thigh doesnt hit the casing
const float MAX_YAW = 60.0; // max hip twist
const float MIN_HIP_DIST = 5.0; // foot cant get closer to the hip than this
const float MAX_REACH = 410.0; // mm, fully straight is 442

const float COM_X = -10.0; // mm forward of center, this is a guess
const float COM_Y = -10.0; // mm left of center, also a guess (c measured -15.7, +8.2)
const float STABILITY_MARGIN = 35.0; // mm, how far inside the 3 feet the CoM stays
const float LEG_MARGIN[4] = {STABILITY_MARGIN, STABILITY_MARGIN, STABILITY_MARGIN, STABILITY_MARGIN}; // per leg, tried 60 on leg 3 and it still didnt lift

const float STRIDE = 40.0; // mm per 4 steps
const float STRIDE_MIN = 20.0, STRIDE_MAX = 100.0, STRIDE_INC = 10.0; // [ ] changes it
const float SIDE_STRIDE_MAX = 60.0; // cant reach past ~60 going sideways
const float LIFT = 90.0; // mm, how high the feet lift. 40 and 70 both dragged
const float SAG_COMP = 20.0; // mm, the 2 legs next to it push down so it doesnt sag
const int ORDER[4] = {2, 0, 3, 1}; // goes 3 1 4 2
const float STEP_MS_START = 3000; // ms per step, slower = less sway
const float STEP_MS_MIN = 1200, STEP_MS_MAX = 5000, STEP_MS_INC = 200;
const float TURN_DEG_PER_CYCLE = 10.0; // how much q / e turns per 4 steps
const float TURN_STRIDE = 60.0; // mm, 75 is too far
const float YAW_TRIM = 0.0; // fixes it if it curves, - is right
const float LEFT_STRIDE_K = 1.0; // left legs step this much x the right ones
const float WALK_STOP_DEG = 15.0; // stops walking if it tips this far (needs imu)
