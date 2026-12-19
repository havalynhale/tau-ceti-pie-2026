// rocky makes its own wifi, go to http://192.168.4.1 for the buttons
#pragma once

#include <stdint.h>

void wifi_start(); // call once on boot
bool remote_read(uint8_t *c); // next button press if there is one
