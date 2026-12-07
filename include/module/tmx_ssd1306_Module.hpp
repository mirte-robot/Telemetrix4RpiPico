#pragma once

#include "ssd1306.h"
#include "textRenderer/TextRenderer.h"

#include "module.hpp"
#include <string>

class TmxSSD1306 : public Module {
public:
  void readModule();
  void writeModule(std::vector<uint8_t> &data);
  void core1_update() {};
  void resetModule();
  void updModule();
  enum MessageType : uint8_t {
    TEXT = 0,
    TEXT_DONE = 1,
    BINARY = 2,
    BINARY_DONE = 3,
    // What to show when the computer is gone, see last_words.hpp
    LAST_WORDS_START = 4, // byte1: 1 to show the logo
    LAST_WORDS_TEXT = 5,  // byte1: length, rest: text
    LAST_WORDS_FINAL = 6, // byte1: 1 to show the logo, text follows
    SHOW_LAST_WORDS = 7,  // show the last words now (e.g. shutdown started)
  };
  pico_ssd1306::SSD1306 *display;
  TmxSSD1306(std::vector<uint8_t> &data);
  FrameBuffer frameBuffer;
  std::string text_buff;
  ~TmxSSD1306() { delete display; }
  bool isWriting = false;
  MessageType currentMessage = TEXT;
  size_t currentLen = 0;

private:
  // Draw the last words and send them to the display right away.
  void draw_last_words();
};