#include "screen.h"

#include <stdio.h>
#include <string.h>

#include "protocol.h"

namespace screen {

namespace {
// t0_16b: bold, 8 px a character, capitals 10 px tall (~1.8 mm on this panel: legible from half a metre).
// 6x10 and 5x7 for the details (21 and 25 characters a line). fub20 only for the wordmark.
const uint8_t* const BIG = u8g2_font_t0_16b_tr;
const uint8_t* const MID = u8g2_font_6x10_tr;
const uint8_t* const SMALL = u8g2_font_5x7_tr;
const uint8_t* const LOGO = u8g2_font_fub20_tr;
constexpr int BASE1 = 11, BASE2 = 22, BASE3 = 31;   // the three lines' baselines
constexpr uint32_t ALERT_MS = 3000, ALERT_CYCLE_MS = 5000;

enum Alert : uint8_t { NONE, CUTOFF, SERVO_FAULT, WATCHDOG };

const char* state_name(const Status& s) {
  if (!s.running) return "PARADA";                      // the medula is off: no torque
  switch (s.state) {
    case cogu::proto::WALKING: return s.moving ? "ANDANDO" : "EM PE";
    case cogu::proto::SITTING_DOWN: return "SENTANDO";
    case cogu::proto::SITTING: return "SENTADO";
    case cogu::proto::LYING_DOWN: return "DEITANDO";
    case cogu::proto::LYING: return "DEITADO";
    case cogu::proto::STANDING_UP: return "LEVANTANDO";
    case cogu::proto::GETTING_UP: return "CAIU";          // getting up by itself after the fall
    default: return "?";
  }
}

void copy(char* dst, const char* src, size_t n) {
  strncpy(dst, src ? src : "", n - 1);
  dst[n - 1] = '\0';
}
}  // namespace

void Screen::begin() {
  u8g2_Setup_ssd1306_128x32_univision_f(&u8g2_, U8G2_R0, u8x8_byte_empty, u8x8_dummy_cb);
  u8g2_SetFontMode(&u8g2_, 1);                          // transparent: text over a lit box stays readable
  u8g2_ClearBuffer(&u8g2_);
}

const uint8_t* Screen::frame() const { return u8g2_GetBufferPtr(const_cast<u8g2_t*>(&u8g2_)); }

void Screen::splash() {
  u8g2_ClearBuffer(&u8g2_);
  u8g2_SetDrawColor(&u8g2_, 1);
  u8g2_SetFont(&u8g2_, LOGO);
  u8g2_DrawStr(&u8g2_, 6, 22, "cogu.");
  u8g2_SetFont(&u8g2_, SMALL);
  u8g2_DrawStr(&u8g2_, 128 - u8g2_GetStrWidth(&u8g2_, "medula"), 22, "medula");
}

void Screen::note(uint32_t now, const char* title, const char* line2, const char* line3, uint32_t ms) {
  copy(note_[0], title, 17);
  copy(note_[1], line2, 22);
  copy(note_[2], line3, 26);
  note_until_ = now + ms;
  note_on_ = true;
  ++note_seq_;
}

bool Screen::draw(const Status& s) {
  uint8_t a = NONE;
  if (s.running) a = s.cutoff ? CUTOFF : s.servo_fault ? SERVO_FAULT : s.watchdog ? WATCHDOG : NONE;
  if (a != alert_) {                                     // a new alert shows at once
    alert_ = a;
    alert_since_ = s.ms;
  }
  if (note_on_ && static_cast<int32_t>(s.ms - note_until_) >= 0) note_on_ = false;
  const bool alert_up = !note_on_ && a != NONE && (s.ms - alert_since_) % ALERT_CYCLE_MS < ALERT_MS;
  const bool blinks = !note_on_ && !alert_up && ((s.low_battery && s.volts > 0) || s.servo_error);
  // everything the picture depends on (the volts as shown, to a tenth), and nothing else: the same text, no drawing
  char key[sizeof(drawn_)];
  snprintf(key, sizeof(key), "%d%d%u%d|%.1f|%d%d%d%d|%x|%x|%d%d%d%d|%s|%d%d%u|%u", s.running, s.state, s.moving,
           s.present != 0, static_cast<double>(s.volts), s.low_battery, s.cutoff, s.watchdog, s.servo_fault, s.present,
           s.servo_error, s.ble_connected, s.imu_ok, s.foot[0], s.foot[1], s.fault, note_on_, alert_up,
           note_on_ ? note_seq_ : a, blinks ? (s.ms / 500) % 2 : 2);
  if (strcmp(key, drawn_) == 0) return false;
  memcpy(drawn_, key, sizeof(drawn_));
  if (note_on_) {
    text_screen(note_[0], note_[1], note_[2]);
    return true;
  }
  if (alert_up) {
    char l2[22];
    switch (a) {
      case CUTOFF:
        snprintf(l2, sizeof(l2), "%.1fV: corte em 6.8V", static_cast<double>(s.volts));
        alert("BATERIA!", l2, "senta e nao levanta");
        break;
      case SERVO_FAULT: alert("FALHA SERVO", s.fault, "o celular e avisado"); break;
      default: alert("SEM COMANDO", "celular mudo > 0.3 s", "parada no lugar"); break;
    }
    return true;
  }
  status(s);
  return true;
}

void Screen::status(const Status& s) {
  u8g2_t* u = &u8g2_;
  const bool blink = (s.ms / 500) % 2 == 0;
  u8g2_ClearBuffer(u);
  u8g2_SetDrawColor(u, 1);
  // line 1: the state, and the battery on the right (inverted and blinking when low)
  u8g2_SetFont(u, BIG);
  u8g2_DrawStr(u, 0, BASE1, state_name(s));
  char v[8];
  if (s.volts > 0 && s.present) snprintf(v, sizeof(v), "%.1fV", static_cast<double>(s.volts));
  else snprintf(v, sizeof(v), "--V");
  const int w = u8g2_GetStrWidth(u, v), x = W - w - 1;
  if (s.low_battery && s.volts > 0 && blink) {
    u8g2_DrawBox(u, x - 2, 0, w + 3, BASE1 + 2);
    u8g2_SetDrawColor(u, 0);
  }
  u8g2_DrawStr(u, x, BASE1, v);
  u8g2_SetDrawColor(u, 1);
  // line 2: the phone's link and the IMU
  u8g2_SetFont(u, MID);
  u8g2_DrawStr(u, 0, BASE2, s.ble_connected ? "BLE conectado" : "BLE anunciando");
  const char* imu = s.imu_ok ? "IMU ok" : "IMU --";
  u8g2_DrawStr(u, W - u8g2_GetStrWidth(u, imu), BASE2, imu);
  // line 3: the 10 servos, a box each in the chain's order (E: left leg IDs 1-5, D: right leg 11-15): lit = answers,
  // hollow = missing, blinking = answers with a fault in its status byte. Then how many, and the two feet.
  u8g2_SetFont(u, SMALL);
  int n = 0;
  for (int j = 0; j < 10; ++j) {
    const int leg = j / 5, k = j % 5, bx = leg * 40 + 7 + k * 6, by = 26;
    if (k == 0) u8g2_DrawStr(u, leg * 40, BASE3, leg == 0 ? "E" : "D");
    const bool here = s.present >> j & 1, bad = s.servo_error >> j & 1;
    n += here;
    if (here && !(bad && blink)) u8g2_DrawBox(u, bx, by, 5, 5);
    else u8g2_DrawFrame(u, bx, by, 5, 5);
  }
  char count[8];
  snprintf(count, sizeof(count), "%d/10", n);
  u8g2_DrawStr(u, 81, BASE3, count);
  u8g2_DrawStr(u, 107, BASE3, "pe");
  for (int i = 0; i < 2; ++i) {
    if (s.foot[i]) u8g2_DrawBox(u, 117 + i * 6, 26, 5, 5);
    else u8g2_DrawFrame(u, 117 + i * 6, 26, 5, 5);
  }
}

void Screen::text_screen(const char* title, const char* line2, const char* line3) {
  u8g2_t* u = &u8g2_;
  u8g2_ClearBuffer(u);
  u8g2_SetDrawColor(u, 1);
  u8g2_SetFont(u, BIG);
  u8g2_DrawStr(u, 1, BASE1, title);
  u8g2_SetFont(u, MID);
  u8g2_DrawStr(u, 1, BASE2, line2);
  u8g2_SetFont(u, SMALL);
  u8g2_DrawStr(u, 1, BASE3, line3);
}

void Screen::alert(const char* title, const char* line2, const char* line3) {
  text_screen(title, line2, line3);
  uint8_t* b = u8g2_GetBufferPtr(&u8g2_);                // lit background, dark text: an alert reads from afar
  for (int i = 0; i < FRAME_BYTES; ++i) b[i] = static_cast<uint8_t>(~b[i]);
}

void Screen::ascii_row(int y, char out[W + 1]) const {
  const uint8_t* b = frame();
  for (int x = 0; x < W; ++x) out[x] = (b[(y / 8) * W + x] >> (y % 8) & 1) ? '#' : ' ';
  out[W] = '\0';
}

}  // namespace screen
