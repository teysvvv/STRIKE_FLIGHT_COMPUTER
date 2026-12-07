#pragma once
#include <Arduino.h>

#define SIM_MODE
#define SD_CS_PIN    5
#define SD_MOSI_PIN  23
#define SD_SCK_PIN   18
#define SD_MISO_PIN  19
constexpr int I2C_PIN_SDA = 33;
constexpr int I2C_PIN_SCL = 32;
constexpr uint32_t I2C_CLOCK_HZ = 400000;