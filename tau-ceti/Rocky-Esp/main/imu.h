// MPU-6500, everything still works without it
#pragma once

bool imu_init(); // true if it answered
bool imu_ok(); // still alive?
bool imu_accel(float r[3]); // in g, x forward y left z up
