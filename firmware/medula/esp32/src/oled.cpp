#include "oled.h"

#include <Wire.h>
#include <string.h>

namespace oled {

namespace {
constexpr uint8_t FAILS_TO_DROP = 3;   // writes in a row without an answer: the panel is gone (looked for again later)
constexpr uint8_t CMD_STREAM = 0x00, DATA_STREAM = 0x40, DISPLAY_ON = 0xAF;
}  // namespace

bool Panel::command(const uint8_t* c, int n) {
  Wire.beginTransmission(ADDR);
  Wire.write(CMD_STREAM);
  Wire.write(c, n);
  return Wire.endTransmission() == 0;
}

bool Panel::begin(const uint8_t* frame, bool flip) {
  frame_ = frame;
  flip_ = flip;
  ok_ = on_ = false;
  fails_ = 0;
  Wire.beginTransmission(ADDR);                 // an empty write: is anything there
  if (Wire.endTransmission() != 0) return false;
  // the 128x32 module with the SSD1306's own charge pump (Adafruit's sequence, which Waveshare's demo uses), in page
  // addressing mode, so that each piece is "page, column, 32 bytes"
  const uint8_t init[] = {
      0xAE,                                     // display off until the first whole frame is there
      0xD5, 0x80,                               // clock
      0xA8, 0x1F,                               // multiplex: 32 rows
      0xD3, 0x00, 0x40,                         // no offset, start line 0
      0x8D, 0x14,                               // charge pump on
      0x20, 0x02,                               // page addressing
      static_cast<uint8_t>(flip ? 0xA0 : 0xA1),  // column order
      static_cast<uint8_t>(flip ? 0xC0 : 0xC8),  // row order
      0xDA, 0x02,                               // COM pins for 32 rows
      0x81, 0x8F,                               // contrast
      0xD9, 0xF1,                               // pre-charge
      0xDB, 0x40,                               // VCOMH
      0xA4, 0xA6, 0x2E,                         // show the RAM, not inverted, no scrolling
  };
  if (!command(init, sizeof(init))) return false;
  stale_ = 0xFFFF;                              // what the panel's RAM holds is unknown: every piece goes
  next_ = 0;
  ok_ = true;
  return true;
}

int Panel::pending() const {
  if (frame_ == nullptr) return 0;
  int n = 0;
  for (int i = 0; i < PIECES; ++i)
    n += (stale_ >> i & 1) || memcmp(frame_ + i * PIECE, shown_ + i * PIECE, PIECE) != 0;
  return n;
}

bool Panel::step() {
  if (!ok_ || frame_ == nullptr) return false;
  for (int k = 0; k < PIECES; ++k) {           // round robin from where the last one stopped
    const int i = (next_ + k) % PIECES, off = i * PIECE;
    if (!(stale_ >> i & 1) && memcmp(frame_ + off, shown_ + off, PIECE) == 0) continue;
    const int page = off / 128, col = off % 128;
    const uint8_t at[3] = {static_cast<uint8_t>(0xB0 | page), static_cast<uint8_t>(col & 0x0F),
                           static_cast<uint8_t>(0x10 | col >> 4)};
    bool good = command(at, sizeof(at));
    if (good) {
      Wire.beginTransmission(ADDR);
      Wire.write(DATA_STREAM);
      Wire.write(frame_ + off, PIECE);
      good = Wire.endTransmission() == 0;
    }
    if (!good) {
      if (++fails_ >= FAILS_TO_DROP) ok_ = on_ = false;
      return false;
    }
    fails_ = 0;
    memcpy(shown_ + off, frame_ + off, PIECE);
    stale_ &= ~(1u << i);
    next_ = (i + 1) % PIECES;
    ++sent_count_;
    return true;
  }
  if (!on_) {                                   // the whole frame is there: light it
    const uint8_t c = DISPLAY_ON;
    on_ = command(&c, 1);
    if (!on_ && ++fails_ >= FAILS_TO_DROP) ok_ = false;
    return true;
  }
  return false;
}

void Panel::flush() {
  for (int i = 0; i <= PIECES && step(); ++i) {
  }
}

}  // namespace oled
