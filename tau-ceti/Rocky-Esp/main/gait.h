#pragma once

void gait_init(); // call after servos_init()
void gait_update(); // call this every loop

void stand(); // g
void walk_start(char dir); // w b q e a d, keeps going until s
void walk_stop(); // s, finishes the step first
void gait_relax(); // x, everything goes limp
void gait_stride(bool longer); // [ ] changes by 10 mm
void fun_pose(int n); // 1 wiggle, 4 circle, 5 dance
void gait_speed(bool faster); // + - changes by 200 ms
void calibrate_level(); // k, saves rn as level
void auto_level(); // l, levels itself w the imu and prints STAND_TRIM
void rest_pose(); // r, crouch (g to get back up)
void com_measure(); // c, finds center of mass (~4 min)
void step(); // js one step forward, has to be standing

void turn(float deg); // TODO
void rocky_sleep(); // TODO

void z_pose(); // z, legs straight out
void start_pose(); // p, rest pose from limp
void gait_print_angles(); // v, prints all the angles
void gait_write(int ch, float deg); // writeAngle but it remembers the angle
