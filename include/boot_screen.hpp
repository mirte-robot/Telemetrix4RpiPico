#pragma once
// The boot screen on the OLED: the MIRTE logo with "Booting... (x s)" below
// it, counting up until the computer connects (the first telemetrix message).
//
// It is shown after a power-on, and after a reset when the computer asked for
// it (its last words, see last_words.hpp). After other resets (e.g. a restart
// of ROS) the display keeps showing what it showed.
#include <string>
#include <vector>

#include "ssd1306.h"

// The MIRTE logo with the name, in src/mirte_logo.cpp (made from
// images/mirte_logo_text.png). Rows are padded to whole bytes.
extern const uint8_t MIRTE_LOGO_WIDTH;
extern const uint8_t MIRTE_LOGO_HEIGHT;
extern const uint8_t mirte_logo[];

// Draw the logo centred at the top of the display buffer. Returns the y of the
// first text line below it.
int draw_mirte_logo(pico_ssd1306::SSD1306 *display);

// Draw lines of text (6x8 font, 21 characters per line), each line centred,
// starting at y.
void draw_centered_lines(pico_ssd1306::SSD1306 *display,
                         const std::vector<std::string> &lines, int y);

// Split text in lines of at most max_chars characters, breaking at spaces and
// newlines.
std::vector<std::string> wrap_text(const std::string &text, size_t max_chars);

// Show the boot screen if needed, at startup. mm_pcb: the Mirte Master PCB.
void boot_screen_show(bool mm_pcb);
// Update the counter. Call this often: it sends the screen in small parts, so
// incoming commands are not missed.
void boot_screen_update();
// Stop the counter and release the I2C pins, so the computer can use them.
void boot_screen_stop();
// The computer sent a message that does not use any pins (e.g. a feature
// question). The counter keeps running, so the screen does not look stuck
// while the computer sets up its connection, but stops at the latest
// BOOT_SCREEN_CONNECTED_SECONDS later.
void boot_screen_computer_seen();
const uint32_t BOOT_SCREEN_CONNECTED_SECONDS = 10;
// Show the logo with a message below it right away, e.g. "Updating MCU"
// before the MCU reboots into its bootloader.
void boot_screen_message(const std::string &text);
