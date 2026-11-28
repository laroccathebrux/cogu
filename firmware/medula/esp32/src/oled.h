// The board's OLED (0.91" 128x32, SSD1306 at 0x3C on the I2C of the IMU) fed in small pieces, so that it never
// holds the bus or the CPU for long: the frame is 16 pieces of 32 bytes (a quarter of one of the 4 pages), `step`
// sends one piece that differs from what the panel shows (~1 ms at 400 kHz), and an unchanged screen costs no bus
// time at all. The control loop calls it last in the step, only when there is time to spare.
#pragma once

#include <Arduino.h>

namespace oled {

constexpr uint8_t ADDR = 0x3C;
constexpr int PIECE = 32, PIECES = 512 / PIECE;

class Panel {
 public:
  // looks for the panel and sets it up with the display off (~1 ms); the first full frame turns it on.
  // `flip`: rotated 180 degrees.
  bool begin(const uint8_t* frame, bool flip = false);
  // sends the next piece of `frame` that differs from the panel; false if there was nothing to send (or no panel)
  bool step();
  // sends everything that differs now, blocking (~12 ms for a whole frame): only before the control loop starts
  void flush();
  bool ok() const { return ok_; }
  bool lit() const { return on_; }
  int pending() const;              // pieces that still differ
  uint32_t pieces_sent() const { return sent_count_; }

 private:
  bool command(const uint8_t* c, int n);
  const uint8_t* frame_ = nullptr;
  uint8_t shown_[512] = {};
  uint16_t stale_ = 0;              // bit i: piece i on the panel is unknown (after begin)
  int next_ = 0;
  bool ok_ = false, on_ = false, flip_ = false;
  uint8_t fails_ = 0;
  uint32_t sent_count_ = 0;
};

}  // namespace oled
