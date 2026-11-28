// The 6-axis IMU on I2C (SDA 21, SCL 22, the bus of the board's OLED). The robot's is a BMI270 breakout; the
// MPU-6050 (also the MPU-6500 / 9250 register map) stays as a fallback. `Imu` finds whichever answers at 0x68 or
// 0x69, and the rest of the firmware only sees gyro (rad/s) and accelerometer (m/s²) in the chip's axes.
#pragma once

#include <Arduino.h>

namespace imu6 {

class Mpu6050 {
 public:
  bool begin(uint8_t addr = 0x68);
  // gyro rad/s and accelerometer m/s² in the chip's axes; false if the chip did not answer
  bool read(float gyro[3], float accel[3]);

 private:
  uint8_t addr_ = 0x68;
};

class Bmi270 {
 public:
  // soft reset, upload of Bosch's config file (8 kB, ~0.2 s at 400 kHz), then accelerometer ±4 g and gyroscope
  // ±1000 °/s, both 100 Hz with the normal filter (~40 Hz). False if the chip did not take the config file.
  bool begin(uint8_t addr = 0x68);
  bool read(float gyro[3], float accel[3]);
  uint8_t status() const { return status_; }   // INTERNAL_STATUS after the upload (1 = ok)

 private:
  uint8_t addr_ = 0x68, status_ = 0;
};

// every 7-bit address from 0x08 to 0x77 that acknowledges, into `found`; how many (the OLED is 0x3C)
int i2c_scan(uint8_t* found, int max_found);

enum class Chip : uint8_t { NONE, BMI270, MPU6050 };

class Imu {
 public:
  // looks at 0x68 and 0x69: a BMI270 (chip id 0x24) or an MPU-60x0/65x0/92x0 (WHO_AM_I); NONE if nothing answers
  Chip begin();
  bool read(float gyro[3], float accel[3]);
  Chip chip() const { return chip_; }
  uint8_t addr() const { return addr_; }
  const char* name() const;
  // why begin() found nothing, for the console ("IMU ausente ...")
  const char* problem() const { return problem_; }
  void set_gyro_bias(const float b[3]) { for (int i = 0; i < 3; ++i) bias_[i] = b[i]; }

 private:
  Mpu6050 mpu_;
  Bmi270 bmi_;
  Chip chip_ = Chip::NONE;
  uint8_t addr_ = 0;
  char problem_[64] = "";
  float bias_[3] = {0, 0, 0};
};

}  // namespace imu6
