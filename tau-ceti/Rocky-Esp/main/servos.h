#pragma once

#include <stdint.h>

// PCA channels, hip shoulder knee
extern const uint8_t Legs[4][3];
extern const uint8_t Hip[4];
extern const uint8_t Shoulders[4];
extern const uint8_t Knee[4];

void servos_init(); // sets up the PCA
void writeAngle(int ch, float deg); // 0 to 180
void servos_set_ticks(int ch, uint16_t ticks); // raw ticks, 0 to 4096
void servos_relax(); // everything goes limp
void servos_debug_dump(); // prints PCA registers
void servos_turn_on();
