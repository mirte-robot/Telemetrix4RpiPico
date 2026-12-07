#include "last_words.hpp"

#include <cstring>
#include <vector>

#include "pico/platform.h"
#include "textRenderer/TextRenderer.h"

#include "boot_screen.hpp"

namespace {

const uint32_t LAST_WORDS_MAGIC = 0x4C415332; // "LAS2"
const size_t LAST_WORDS_MAX_TEXT = 150;

struct Stage {
  uint8_t logo;
  uint8_t length;
  char text[LAST_WORDS_MAX_TEXT + 1];
};

struct LastWords {
  uint32_t magic;
  uint8_t has_final; // there is a final stage
  uint8_t showing;   // 0: the "now" stage, 1: the final stage
  uint8_t adding;    // stage that new text is added to
  Stage stages[2];
  uint32_t check;
};

// Not cleared at startup, so it survives a watchdog reset. After a power-on it
// contains random data, the magic value and check sum filter that out.
LastWords __uninitialized_ram(last_words);

uint32_t check_sum() {
  uint32_t sum = LAST_WORDS_MAGIC ^ (last_words.has_final << 8) ^
                 (last_words.showing << 16) ^ (last_words.adding << 24);
  for (auto &stage : last_words.stages) {
    sum = sum * 31 + stage.logo;
    sum = sum * 31 + stage.length;
    for (size_t i = 0; i < stage.length && i < LAST_WORDS_MAX_TEXT; i++) {
      sum = sum * 31 + (uint8_t)stage.text[i];
    }
  }
  return sum;
}

void seal() {
  last_words.magic = LAST_WORDS_MAGIC;
  last_words.check = check_sum();
}

const Stage &shown_stage() { return last_words.stages[last_words.showing]; }

} // namespace

void last_words_clear() { last_words.magic = 0; }

void last_words_start(bool logo) {
  std::memset(&last_words, 0, sizeof(last_words));
  last_words.stages[0].logo = logo;
  seal();
}

void last_words_start_final(bool logo) {
  if (!last_words_set()) {
    last_words_start(false);
  }
  last_words.has_final = 1;
  last_words.adding = 1;
  last_words.stages[1].logo = logo;
  last_words.stages[1].length = 0;
  seal();
}

void last_words_add_text(const std::string &text) {
  if (!last_words_set()) {
    last_words_start(false);
  }
  auto &stage = last_words.stages[last_words.adding & 1];
  for (char c : text) {
    if (stage.length >= LAST_WORDS_MAX_TEXT) {
      break;
    }
    stage.text[stage.length++] = c;
  }
  seal();
}

bool last_words_set() {
  return last_words.magic == LAST_WORDS_MAGIC && last_words.showing <= 1 &&
         last_words.adding <= 1 &&
         last_words.stages[0].length <= LAST_WORDS_MAX_TEXT &&
         last_words.stages[1].length <= LAST_WORDS_MAX_TEXT &&
         last_words.check == check_sum();
}

bool last_words_only_logo() {
  return last_words_set() && shown_stage().logo && shown_stage().length == 0;
}

void last_words_draw(pico_ssd1306::SSD1306 *display) {
  if (!last_words_set()) {
    return;
  }
  auto &stage = shown_stage();
  std::string text(stage.text, stage.length);
  if (stage.logo) {
    // The logo at the top, the text centred below it (3 lines).
    int y = draw_mirte_logo(display);
    auto lines = wrap_text(text, 128 / 6);
    if (lines.size() > 3) {
      lines.resize(3);
    }
    draw_centered_lines(display, lines, y);
  } else {
    int y = 0;
    for (auto &line : wrap_text(text, 128 / 6)) {
      pico_ssd1306::drawText(display, font_6x8, line.c_str(), 0, y);
      y += 9; // 8 pixel font + 1 pixel spacing
    }
  }
}

void last_words_shown() {
  if (!last_words_set()) {
    return;
  }
  if (last_words.showing == 0 && last_words.has_final) {
    last_words.showing = 1; // wait for the final RESET_BOARD
    seal();
  } else {
    last_words_clear();
  }
}

void last_words_computer_connected() {
  if (last_words_set() && last_words.showing == 1) {
    last_words_clear();
  }
}
