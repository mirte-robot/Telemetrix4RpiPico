#pragma once
#include <cstdint>

// Small settings store in one flash sector, kept across reboots and firmware
// updates (the firmware image ends well before this sector).
//
// Layout of the first flash page in the sector:
//   byte 0: board id (GET_ID / SET_ID)
//   byte 1: oled flip bits, bit 0 = i2c0, bit 1 = i2c1.
//           0xFF (erased flash) is read as "no flip".
//
// Writes only touch flash when a value changes, and run through
// flash_safe_execute, so core 1 must call flash_safe_execute_core_init()
// before any write.

uint8_t settings_get_id();
// Returns false if the flash write could not be done.
bool settings_set_id(uint8_t id);

bool settings_get_oled_flip(uint8_t i2c_port);
bool settings_set_oled_flip(uint8_t i2c_port, bool flip);
