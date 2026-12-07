#include "boot_screen.hpp"

#include <array>
#include <cstdio>
#include <memory>

#include "hardware/gpio.h"
#include "hardware/watchdog.h"
#include "pico/time.h"
#include "textRenderer/TextRenderer.h"

#include "i2c_helpers.hpp"
#include "last_words.hpp"
#include "mirte_master.hpp" // is_mm
#include "persistent_settings.hpp"

int draw_mirte_logo(pico_ssd1306::SSD1306 *display) {
  uint8_t padded_width = (MIRTE_LOGO_WIDTH + 7) / 8 * 8;
  display->addBitmapImage((128 - MIRTE_LOGO_WIDTH) / 2, 0, padded_width,
                          MIRTE_LOGO_HEIGHT, mirte_logo);
  return MIRTE_LOGO_HEIGHT + 2;
}

void draw_centered_lines(pico_ssd1306::SSD1306 *display,
                         const std::vector<std::string> &lines, int y) {
  for (auto &line : lines) {
    int x = (128 - (int)line.length() * 6) / 2;
    pico_ssd1306::drawText(display, font_6x8, line.c_str(), x < 0 ? 0 : x, y);
    y += 9; // 8 pixel font + 1 pixel spacing
  }
}

std::vector<std::string> wrap_text(const std::string &text, size_t max_chars) {
  std::vector<std::string> lines;
  std::string line;
  std::string word;
  auto add_word = [&]() {
    while (word.length() > max_chars) { // too long for one line
      if (!line.empty()) {
        lines.push_back(line);
        line.clear();
      }
      lines.push_back(word.substr(0, max_chars));
      word = word.substr(max_chars);
    }
    if (word.empty()) {
      return;
    }
    if (line.empty()) {
      line = word;
    } else if (line.length() + 1 + word.length() <= max_chars) {
      line += " " + word;
    } else {
      lines.push_back(line);
      line = word;
    }
    word.clear();
  };
  for (char c : text) {
    if (c == ' ') {
      add_word();
    } else if (c == '\n') {
      add_word();
      lines.push_back(line);
      line.clear();
    } else {
      word += c;
    }
  }
  add_word();
  if (!line.empty()) {
    lines.push_back(line);
  }
  return lines;
}

#if ENABLE_BOOT_SCREEN
namespace {

struct BootDisplay {
  pico_ssd1306::SSD1306 *display;
  uint sda;
  uint scl;
};
// Displays showing the counter, until the computer connects.
std::vector<BootDisplay> boot_displays;
uint32_t shown_seconds = 0;
// When the computer sent its first message, 0: not yet.
uint32_t computer_seen_us = 0;

// After this many seconds without a computer, show what to check.
const uint32_t BOOT_HINT_SECONDS = 60;

void draw_booting(pico_ssd1306::SSD1306 *display, uint32_t seconds) {
  char text[32];
  std::vector<std::string> lines;
  if (seconds < BOOT_HINT_SECONDS) {
    std::snprintf(text, sizeof(text), "Booting... (%lus)",
                  (unsigned long)seconds);
    lines = {text};
  } else {
    // Still nothing from the computer: show the most likely causes (at most
    // 21 characters per line).
    unsigned long minutes = seconds / 60;
    std::snprintf(text, sizeof(text),
                  minutes < 10 ? "Still booting? (%lu:%02lu)"
                               : "Still booting (%lu:%02lu)",
                  minutes, (unsigned long)(seconds % 60));
    lines = {text, "SD card OK?", "Computer <-> Pico OK?"};
  }
  display->clear();
  int y = draw_mirte_logo(display);
  draw_centered_lines(display, lines, y);
}

// i2c pins on mirte pioneer pcb
std::array<std::array<uint, 3>, 2> i2c_pcb_pins = {
    {{11, 10, 1}, {5, 4, 0}}}; // scl, sda, port

// Where the display can be: scl, sda, port
std::vector<std::array<uint, 3>> display_pins(bool mm_pcb) {
  if (mm_pcb) {
    return {{3, 2, 1}}; // Mirte master pcb
  }
  // normal pcb, try both i2c connectors.
  return {i2c_pcb_pins.begin(), i2c_pcb_pins.end()};
}

} // namespace

void boot_screen_show(bool mm_pcb) {
  // After a power-on: show the boot screen. After a reset by the watchdog
  // (RESET_BOARD, or no ping from the computer): only show what the computer
  // asked for, otherwise keep the display as it is.
  bool power_on = !watchdog_caused_reboot();
  if (!power_on && !last_words_set()) {
    return;
  }
  bool counter = power_on || last_words_only_logo();

  for (auto [scl, sda, port] : display_pins(mm_pcb)) {
    reset_i2c(scl, sda, port);
    if (check_addr(port, 0x3C)) {
      auto i2c = port == 0 ? i2c0 : i2c1;
      // Only clear the display after a power-on (then it shows random
      // pixels). After a reset it still shows the last image: drawing the
      // new screen over it avoids a black screen in between.
      auto display = new pico_ssd1306::SSD1306(
          i2c, 0x3C, pico_ssd1306::Size::W128xH64, power_on);
      display->setPostWrite(false);
      // Use the flip setting the oled module saved during the last ROS run,
      // as the config from ROS is not there yet at boot.
      display->setOrientation(settings_get_oled_flip(port) ? 1 : 0);
      if (counter) {
        draw_booting(display, time_us_32() / 1'000'000);
      } else {
        display->clear();
        last_words_draw(display);
      }
      display->sendBuffer();
      if (counter) {
        // From now on send the screen in small parts (see
        // boot_screen_update).
        display->setPostWrite(true);
        boot_displays.push_back({display, sda, scl});
        continue;
      }
      delete display;
    }
    // reset pins to default state, then config can set them later
    gpio_set_function(scl, GPIO_FUNC_NULL);
    gpio_set_function(sda, GPIO_FUNC_NULL);
  }
  // The last words are shown once: go to their final stage, or forget them.
  last_words_shown();
}

void boot_screen_computer_seen() {
  if (computer_seen_us == 0) {
    computer_seen_us = time_us_32() | 1; // never 0
  }
}

void boot_screen_update() {
  if (boot_displays.empty()) {
    return;
  }
  if (computer_seen_us != 0 && time_us_32() - computer_seen_us >
                                   BOOT_SCREEN_CONNECTED_SECONDS * 1'000'000) {
    boot_screen_stop(); // connected, but nothing set up the pins
    return;
  }
  uint32_t seconds = time_us_32() / 1'000'000;
  for (auto &boot : boot_displays) {
    if (boot.display->postWrite()) {
      return; // still sending the previous screen, one line per call
    }
  }
  if (seconds == shown_seconds) {
    return;
  }
  shown_seconds = seconds;
  for (auto &boot : boot_displays) {
    draw_booting(boot.display, seconds);
    boot.display->sendBuffer(); // only prepares, postWrite sends it
  }
}

void boot_screen_stop() {
  if (boot_displays.empty()) {
    return;
  }
  // The display keeps showing the last counter value. A screen that was
  // being sent is left half updated, which only affects the counter text.
  for (auto &boot : boot_displays) {
    delete boot.display;
    gpio_set_function(boot.scl, GPIO_FUNC_NULL);
    gpio_set_function(boot.sda, GPIO_FUNC_NULL);
  }
  boot_displays.clear();
}

void boot_screen_message(const std::string &text) {
  boot_screen_stop();
  for (auto [scl, sda, port] : display_pins(is_mm)) {
    reset_i2c(scl, sda, port);
    if (check_addr(port, 0x3C)) {
      // Don't clear first, to go straight to the message.
      // On the heap: the frame buffer is too big for the stack.
      auto display = std::make_unique<pico_ssd1306::SSD1306>(
          port == 0 ? i2c0 : i2c1, 0x3C, pico_ssd1306::Size::W128xH64, false);
      display->setPostWrite(false);
      display->setOrientation(settings_get_oled_flip(port) ? 1 : 0);
      display->clear();
      int y = draw_mirte_logo(display.get());
      auto lines = wrap_text(text, 128 / 6);
      if (lines.size() > 3) {
        lines.resize(3);
      }
      draw_centered_lines(display.get(), lines, y);
      display->sendBuffer();
    }
  }
}
#else
void boot_screen_show(bool mm_pcb) {}
void boot_screen_computer_seen() {}
void boot_screen_update() {}
void boot_screen_stop() {}
void boot_screen_message(const std::string &text) {}
#endif
