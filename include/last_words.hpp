#pragma once
// "Last words": what the OLED shows once the computer is gone.
//
// Before the computer goes down (reboot or shutdown), the program that uses
// the MCU tells it what to show afterwards, in two stages:
//   1. "now": shown as soon as that program stops (RESET_BOARD, or no ping),
//      e.g. the logo with "Shutting down...".
//   2. "final" (optional): shown when the computer is completely down. At the
//      very end of a shutdown, the computer sends one more RESET_BOARD (from a
//      systemd system-shutdown script), e.g. the logo with "You can switch off
//      the robot now".
// Each stage can show the logo, a text, or both. Only the logo means: show
// the boot screen with the counter (see boot_screen.hpp), e.g. for a reboot.
//
// The last words are kept in RAM that is not cleared at startup, so they
// survive a watchdog reset, but not a power loss. When a computer connects
// again (it sends a ping) before the final stage, they are forgotten.
#include <string>

#include "ssd1306.h"

void last_words_clear();
// Start new last words, replacing the old ones. The text that follows is for
// the "now" stage.
void last_words_start(bool logo);
// Start the "final" stage. The text that follows is for this stage.
void last_words_start_final(bool logo);
// Add text to the current stage.
void last_words_add_text(const std::string &text);
// True if there are last words to show.
bool last_words_set();
// True if the stage to show is only the logo (no text): then the boot screen
// with the counter is shown.
bool last_words_only_logo();
// Draw the stage to show in the buffer of the display (does not send it).
void last_words_draw(pico_ssd1306::SSD1306 *display);
// Called after the boot screen showed the last words: go to the final stage,
// or forget them if there is none.
void last_words_shown();
// Called on a ping: a computer is connected, so forget words that are waiting
// for the final stage.
void last_words_computer_connected();
