#include "hardware/i2c.h"

#include "module/tmx_ssd1306_Module.hpp"
#include "persistent_settings.hpp"

void TmxSSD1306::readModule() {
  // This is a dummy function, as the SSD1306 does not have any data to read
}

void TmxSSD1306::updModule() {
  if (this->isWriting) {
    // update the oled a line every loop
    this->isWriting = this->display->postWrite();
    if (!this->isWriting) { // done writing
      this->publishData({this->currentMessage, (uint8_t)this->currentLen,
                         (uint8_t)this->display->x, this->display->enabled});
    }
  }
}

void TmxSSD1306::writeModule(std::vector<uint8_t> &data) {
  // byte0: 0: text, 1: text write, 2: binary data, 3: binary write
  if (data.size() == 0) {
    return;
  }
  if (this->display->enabled == false) {

    this->publishData({(uint8_t)data[0], (uint8_t)254});
    return;
  }
  if (data[0] == MessageType::TEXT) {
    // byte1: length
    // rest: text
    uint8_t length = data[1];
    std::string text(data.begin() + 2, data.begin() + 2 + length);
    this->text_buff.append(text);

  } else if (data[0] == MessageType::TEXT_DONE) {
    this->frameBuffer.clear();
    pico_ssd1306::drawText(display, font_6x8, this->text_buff.c_str(), 0, 0,
                           pico_ssd1306::WriteMode::ADD,
                           pico_ssd1306::Rotation::deg0, 1);
    display->sendBuffer(); // 'non'blocking, real data transfer in the postWrite
                           // call.
    auto len = this->text_buff.length();
    this->text_buff.clear();
    this->currentLen = len;
    this->currentMessage = MessageType::TEXT_DONE;
    this->isWriting = true;
  } else if (data[0] == MessageType::BINARY) {
    // byte1: index
    // 16 bytes with data
    uint8_t index = data[1];
    for (int i = 0; i < 16; i++) {
      this->frameBuffer.get()[index * 16 + i] = data[2 + i];
    }
  } else if (data[0] == MessageType::BINARY_DONE) {
    display->sendBuffer();
    this->isWriting = true;
    this->currentMessage = MessageType::BINARY_DONE;
    this->currentLen = 1;
  }
}

TmxSSD1306::TmxSSD1306(std::vector<uint8_t> &data) {
  if (data.size() == 0) {
    return;
  }
  auto i2c_port = data[0] ? i2c1 : i2c0;

  // Ensure this firmware is compatible with other tmx versions.
  auto address = (data.size() > 1) ? data[1] : 0x3C;
  // Optional third byte: rotate the display 180 degrees.
  // pico-ssd1306 setOrientation(0) is the normal (remapped) orientation,
  // setOrientation(1) turns the remap off, flipping the image.
  bool flip = (data.size() > 2) ? (data[2] != 0) : false;

  this->display = new pico_ssd1306::SSD1306(i2c_port, address,
                                            pico_ssd1306::Size::W128xH64);
  this->display->setPostWrite(true);
  this->display->setOrientation(flip ? 1 : 0);
  // Remember it, so the boot logo uses the same orientation next power-up.
  settings_set_oled_flip(data[0] ? 1 : 0, flip);

  this->display->setBuffer(this->frameBuffer.get());

  this->text_buff.reserve(150);
}

void TmxSSD1306::resetModule() {
  if (!this->display->enabled) {
    // return;
  }
  // just show nothing when ROS is stopped
  this->frameBuffer.clear();
  this->display->sendBuffer();
  // sendbuffer only prepares the data, postwrite will send it in chuncks.
  while (this->display->postWrite()) {
  }
}