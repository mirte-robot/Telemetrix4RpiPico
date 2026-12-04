#include "persistent_settings.hpp"

#include <cstring>

#include "hardware/flash.h"
#include "pico/flash.h"

// Same location the board id has always used, so existing ids are kept.
#define SETTINGS_FLASH_OFFSET (256 * 1024)
static_assert(FLASH_PAGE_SIZE == 256);
static_assert(SETTINGS_FLASH_OFFSET % FLASH_SECTOR_SIZE == 0);

enum SettingsByte : uint8_t {
  ID = 0,
  OLED_FLIP = 1,
};

static const uint8_t *settings_flash =
    (const uint8_t *)(XIP_BASE + SETTINGS_FLASH_OFFSET);

static void write_settings_page(void *page) {
  // Runs with interrupts off and core 1 locked out.
  flash_range_erase(SETTINGS_FLASH_OFFSET, FLASH_SECTOR_SIZE);
  flash_range_program(SETTINGS_FLASH_OFFSET, (const uint8_t *)page,
                      FLASH_PAGE_SIZE);
}

static bool set_settings_byte(SettingsByte index, uint8_t value) {
  if (settings_flash[index] == value) {
    return true; // nothing changed, don't wear the flash
  }
  // Keep the other settings: copy the page, change one byte, write it back.
  uint8_t page[FLASH_PAGE_SIZE];
  memcpy(page, settings_flash, FLASH_PAGE_SIZE);
  page[index] = value;
  return flash_safe_execute(write_settings_page, page, 100) == PICO_OK;
}

uint8_t settings_get_id() { return settings_flash[SettingsByte::ID]; }

bool settings_set_id(uint8_t id) {
  return set_settings_byte(SettingsByte::ID, id);
}

static uint8_t get_oled_flip_bits() {
  uint8_t bits = settings_flash[SettingsByte::OLED_FLIP];
  return bits == 0xFF ? 0 : bits; // never written: no flip
}

bool settings_get_oled_flip(uint8_t i2c_port) {
  return (get_oled_flip_bits() >> (i2c_port & 1)) & 1;
}

bool settings_set_oled_flip(uint8_t i2c_port, bool flip) {
  uint8_t mask = 1 << (i2c_port & 1);
  uint8_t bits = get_oled_flip_bits();
  bits = flip ? (bits | mask) : (bits & ~mask);
  return set_settings_byte(SettingsByte::OLED_FLIP, bits);
}
