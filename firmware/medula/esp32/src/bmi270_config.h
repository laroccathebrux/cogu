// The BMI270's configuration file (Bosch Sensortec, BSD-3-Clause: see bmi270_config.cpp).
#pragma once

#include <stdint.h>

namespace imu6 {

constexpr int BMI270_CONFIG_SIZE = 8192;
extern const uint8_t BMI270_CONFIG[BMI270_CONFIG_SIZE];

}  // namespace imu6
