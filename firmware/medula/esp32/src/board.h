// The Waveshare Servo Driver with ESP32 and the Cogu's wiring. The pins below are from Waveshare's schematic
// (Servo_Driver_with_ESP32.pdf); the calibration and the IMU's orientation are still to be measured on the bench.
//
// What the board uses: IO18/IO19 the servo bus (UART1, half duplex through two 74LVC1G buffers), IO21/IO22 the I2C
// of the OLED (4.7 kΩ pull-ups on the board), IO23 the two WS2812 LEDs, IO0/EN the buttons and the auto-program
// circuit, IO1/IO3 the USB serial. No other GPIO reaches a connector: the IMU and the foot switches are soldered
// to the ESP32 module's pads (or, for the I2C, to the OLED's pull-ups R16/R17).
#pragma once

#include <stdint.h>

namespace board {

// the servo bus (STS3215): U1RXD = IO18, U1TXD = IO19 on the schematic
constexpr int SERVO_RX = 18, SERVO_TX = 19;
constexpr uint32_t SERVO_BAUD = 1000000;

// I2C: SDA IO21, SCL IO22, shared with the OLED (SSD1306 at 0x3C). The IMU answers at 0x68 or 0x69.
constexpr int I2C_SDA = 21, I2C_SCL = 22;

// The OLED: 0.91", 128x32, SSD1306 (the schematic's 14-pin M96-16-SSD1306). true turns the picture 180 degrees, if
// it reads upside down where the board is mounted.
constexpr bool OLED_FLIP = false;

// The foot switches, the two of each foot in parallel, to GND; the pin has the ESP32's internal pull-up (pressed =
// LOW). IO32 and IO33: no boot role (not strapping pins, not flash or PSRAM), internal pull-up, not used by the board;
// module pins 8 and 9, side by side. IO16/IO17 (module pins 27 and 28) are the spare pair if those are awkward to
// reach. Information only: the trained gait does not use foot contact.
constexpr int FOOT_L = 32, FOOT_R = 33;

// The servo IDs in the MJCF's joint order (L yaw roll pitch knee ankle, then R), one chain per leg.
constexpr uint8_t SERVO_ID[10] = {1, 2, 3, 4, 5, 11, 12, 13, 14, 15};

// Calibration, per joint: the servo position (0..4095) at the joint's zero in the MJCF, and the direction (+1 / -1).
// The defaults are placeholders: measure each joint on the bench (console command 'p' prints the raw positions).
constexpr int16_t SERVO_ZERO[10] = {2048, 2048, 2048, 2048, 2048, 2048, 2048, 2048, 2048, 2048};
constexpr int8_t SERVO_DIR[10] = {1, 1, 1, 1, 1, 1, 1, 1, 1, 1};

// The IMU's axes in the pelvis frame of the MJCF (x forward, y left, z up): pelvis = R * imu. Identity until the
// IMU is mounted.
constexpr float IMU_TO_PELVIS[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

}  // namespace board
