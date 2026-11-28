// What the board's OLED shows (0.91", 128x32, SSD1306): the screens, drawn into a 512-byte frame with U8g2's fonts.
// No Arduino here and no I2C: oled.cpp sends the frame, a few bytes per control step, and a native build can render
// every screen as ASCII art (esp32/tools/screens.cpp).
//
// The screens, in priority order:
//   splash    "cogu." for the first second and a half
//   note      the result of a bench console command (busca, id, move, le, torque, t, imu, pes), for 4 s
//   alert     with the medula running: battery cutoff, servo fault, watchdog. Inverted (lit background); while it
//             lasts it alternates with the status screen (3 s alert, 2 s status)
//   status    the medula's state and the battery (big), BLE and IMU, which of the 10 servos answer, the feet
#pragma once

#include <stdint.h>

#include "clib/u8g2.h"

namespace screen {

constexpr int W = 128, H = 32, FRAME_BYTES = W * H / 8;

struct Status {
  uint32_t ms = 0;                  // millis(), for the blinking and the alert's alternation
  bool running = false;             // the medula drives the 10 servos (torque on)
  uint8_t state = 0;                // proto::State
  bool moving = false;              // walking with a non-zero command
  float volts = 0;                  // 0: no reading (no servo answers)
  bool low_battery = false, cutoff = false, watchdog = false, servo_fault = false;
  uint16_t present = 0;             // bit j: servo board::SERVO_ID[j] answers (j 0-4 left leg, 5-9 right)
  uint16_t servo_error = 0;         // bit j: that servo's status byte reports a fault
  bool ble_connected = false;
  bool imu_ok = false;
  bool foot[2] = {false, false};    // pressed (L, R)
  char fault[22] = "";              // the servo fault in a few words ("faltam: 2 13")
};

class Screen {
 public:
  void begin();                     // the frame buffer (no I/O)
  const uint8_t* frame() const;     // SSD1306 layout: 4 pages of 128 bytes, bit 0 = the top pixel of each page
  void splash();
  // the screen that applies now (the note, an alert or the status); call it a few times per second. Drawing takes
  // ~1.3 ms of CPU on the ESP32 (U8g2 decodes each glyph), so it only draws when what it would show has changed
  // (the text, a blink, the alert's turn): false when the frame stayed as it was.
  bool draw(const Status& s);
  // a console result, shown for `ms` (title up to 16 characters, then 21 and 25)
  void note(uint32_t now, const char* title, const char* line2 = "", const char* line3 = "", uint32_t ms = 4000);
  // one row of the frame as text ('#' lit, ' ' dark), for the console's 'tela'
  void ascii_row(int y, char out[W + 1]) const;

 private:
  void status(const Status& s);
  void alert(const char* title, const char* line2, const char* line3);
  void text_screen(const char* title, const char* line2, const char* line3);
  u8g2_t u8g2_{};
  char note_[3][26] = {};
  uint32_t note_until_ = 0, note_seq_ = 0;
  bool note_on_ = false;
  char drawn_[128] = "";            // what the frame shows, as text (see draw)
  uint8_t alert_ = 0;               // which alert is up (0 none), and since when
  uint32_t alert_since_ = 0;
};

}  // namespace screen
