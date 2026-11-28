#include "imu6.h"

#include <Wire.h>

#include "bmi270_config.h"

namespace imu6 {

namespace {
constexpr float GYRO_SCALE = (1000.0f / 32768.0f) * (3.14159265f / 180.0f);   // ±1000 °/s, both chips
constexpr float ACCEL_SCALE = (4.0f * 9.81f) / 32768.0f;                       // ±4 g, both chips

bool put(uint8_t addr, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(v);
  return Wire.endTransmission() == 0;
}

// something acknowledges the address (an empty write: no error log from Wire when nothing is there)
bool there(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

bool get(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) out[i] = Wire.read();
  return true;
}

namespace mpu {
constexpr uint8_t PWR_MGMT_1 = 0x6B, CONFIG = 0x1A, GYRO_CONFIG = 0x1B, ACCEL_CONFIG = 0x1C, ACCEL_XOUT_H = 0x3B,
                  WHO_AM_I = 0x75;
// MPU-6050, MPU-6500, MPU-9250, MPU-9255
bool known(uint8_t who) { return who == 0x68 || who == 0x70 || who == 0x71 || who == 0x73; }
}  // namespace mpu

namespace bmi {
constexpr uint8_t CHIP_ID = 0x00, DATA_8 = 0x0C, INTERNAL_STATUS = 0x21, ACC_CONF = 0x40, ACC_RANGE = 0x41,
                  GYR_CONF = 0x42, GYR_RANGE = 0x43, INIT_CTRL = 0x59, INIT_ADDR_0 = 0x5B, INIT_DATA = 0x5E,
                  PWR_CONF = 0x7C, PWR_CTRL = 0x7D, CMD = 0x7E;
constexpr uint8_t ID = 0x24, SOFT_RESET = 0xB6;
constexpr int CHUNK = 64;   // bytes per burst (the ESP32's Wire buffer is 128)
}  // namespace bmi
}  // namespace

int i2c_scan(uint8_t* found, int max_found) {
  int n = 0;
  for (uint8_t a = 0x08; a <= 0x77 && n < max_found; ++a)
    if (there(a)) found[n++] = a;
  return n;
}

bool Mpu6050::begin(uint8_t addr) {
  addr_ = addr;
  if (!put(addr_, mpu::PWR_MGMT_1, 0x01)) return false;   // wake up, clock from the gyro's PLL
  delay(50);
  put(addr_, mpu::CONFIG, 0x03);                          // digital low-pass ~44 Hz (the loop is 50 Hz)
  put(addr_, mpu::GYRO_CONFIG, 0x10);                     // ±1000 °/s
  put(addr_, mpu::ACCEL_CONFIG, 0x08);                    // ±4 g
  uint8_t who;
  return get(addr_, mpu::WHO_AM_I, &who, 1);
}

bool Mpu6050::read(float gyro[3], float accel[3]) {
  uint8_t b[14];
  if (!get(addr_, mpu::ACCEL_XOUT_H, b, 14)) return false;
  int16_t raw[7];
  for (int i = 0; i < 7; ++i) raw[i] = static_cast<int16_t>((b[2 * i] << 8) | b[2 * i + 1]);
  for (int i = 0; i < 3; ++i) {
    accel[i] = raw[i] * ACCEL_SCALE;                      // raw[3] is the temperature
    gyro[i] = raw[4 + i] * GYRO_SCALE;
  }
  return true;
}

// Bosch's sequence (BMI270 datasheet 4.3 and the Sensor API's bmi270_init): soft reset, advanced power save off,
// INIT_CTRL 0, the config file in bursts (each one after its word address in INIT_ADDR_0/1), INIT_CTRL 1, and
// INTERNAL_STATUS says 1 ("init ok") within ~20 ms.
bool Bmi270::begin(uint8_t addr) {
  addr_ = addr;
  status_ = 0;
  uint8_t id = 0;
  if (!get(addr_, bmi::CHIP_ID, &id, 1) || id != bmi::ID) return false;
  put(addr_, bmi::CMD, bmi::SOFT_RESET);
  delay(5);
  if (!put(addr_, bmi::PWR_CONF, 0x00)) return false;     // advanced power save off: writes go through right away
  delayMicroseconds(500);
  put(addr_, bmi::INIT_CTRL, 0x00);
  for (int i = 0; i < BMI270_CONFIG_SIZE; i += bmi::CHUNK) {
    const uint16_t word = i / 2;
    Wire.beginTransmission(addr_);
    Wire.write(bmi::INIT_ADDR_0);
    Wire.write(static_cast<uint8_t>(word & 0x0F));
    Wire.write(static_cast<uint8_t>(word >> 4));
    if (Wire.endTransmission() != 0) return false;
    Wire.beginTransmission(addr_);
    Wire.write(bmi::INIT_DATA);
    Wire.write(BMI270_CONFIG + i, bmi::CHUNK);
    if (Wire.endTransmission() != 0) return false;
  }
  put(addr_, bmi::INIT_CTRL, 0x01);
  for (int t = 0; t < 150; ++t) {                         // the datasheet says 20 ms; Bosch's API waits longer
    delay(1);
    if (get(addr_, bmi::INTERNAL_STATUS, &status_, 1) && (status_ & 0x0F) == 0x01) break;
  }
  if ((status_ & 0x0F) != 0x01) return false;
  put(addr_, bmi::PWR_CTRL, 0x0E);                        // accelerometer, gyroscope and temperature on
  put(addr_, bmi::ACC_CONF, 0xA8);                        // 100 Hz, normal filter, performance mode
  put(addr_, bmi::ACC_RANGE, 0x01);                       // ±4 g
  put(addr_, bmi::GYR_CONF, 0xA8);                        // 100 Hz, normal filter, performance mode
  put(addr_, bmi::GYR_RANGE, 0x01);                       // ±1000 °/s
  put(addr_, bmi::PWR_CONF, 0x02);                        // FIFO self wake-up, advanced power save stays off
  delay(50);                                              // the gyro's start-up
  return true;
}

bool Bmi270::read(float gyro[3], float accel[3]) {
  uint8_t b[12];                                          // ACC x y z, GYR x y z, little endian
  if (!get(addr_, bmi::DATA_8, b, 12)) return false;
  for (int i = 0; i < 3; ++i) {
    accel[i] = static_cast<int16_t>(b[2 * i] | b[2 * i + 1] << 8) * ACCEL_SCALE;
    gyro[i] = static_cast<int16_t>(b[6 + 2 * i] | b[7 + 2 * i] << 8) * GYRO_SCALE;
  }
  return true;
}

Chip Imu::begin() {
  chip_ = Chip::NONE;
  addr_ = 0;
  snprintf(problem_, sizeof(problem_), "nada respondeu em 0x68 nem 0x69");
  for (uint8_t a : {static_cast<uint8_t>(0x68), static_cast<uint8_t>(0x69)}) {
    uint8_t id = 0, who = 0;
    if (!there(a) || !get(a, bmi::CHIP_ID, &id, 1)) continue;   // nothing at this address
    if (id == bmi::ID) {
      if (bmi_.begin(a)) {
        chip_ = Chip::BMI270;
        addr_ = a;
        return chip_;
      }
      snprintf(problem_, sizeof(problem_), "BMI270 em 0x%02X nao aceitou a configuracao (status 0x%02X)", a,
               bmi_.status());
      continue;
    }
    if (get(a, mpu::WHO_AM_I, &who, 1) && mpu::known(who) && mpu_.begin(a)) {
      chip_ = Chip::MPU6050;
      addr_ = a;
      return chip_;
    }
    snprintf(problem_, sizeof(problem_), "chip desconhecido em 0x%02X (reg 0x00 = 0x%02X, 0x75 = 0x%02X)", a, id, who);
  }
  return chip_;
}

bool Imu::read(float gyro[3], float accel[3]) {
  bool ok = false;
  if (chip_ == Chip::BMI270) ok = bmi_.read(gyro, accel);
  else if (chip_ == Chip::MPU6050) ok = mpu_.read(gyro, accel);
  if (ok)
    for (int i = 0; i < 3; ++i) gyro[i] -= bias_[i];
  return ok;
}

const char* Imu::name() const {
  switch (chip_) {
    case Chip::BMI270: return "BMI270";
    case Chip::MPU6050: return "MPU-6050";
    default: return "ausente";
  }
}

}  // namespace imu6
