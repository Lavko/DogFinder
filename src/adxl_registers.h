// adxl_registers.h
#pragma once
#include <cstdint>

namespace ADXL {
constexpr uint8_t DEVID = 0x00;
constexpr uint8_t THRESH_ACT = 0x24;
constexpr uint8_t ACT_INACT_CTL = 0x27;
constexpr uint8_t BW_RATE = 0x2C;
constexpr uint8_t POWER_CTL = 0x2D;
constexpr uint8_t INT_ENABLE = 0x2E;
constexpr uint8_t INT_MAP = 0x2F;
constexpr uint8_t INT_SOURCE = 0x30;
constexpr uint8_t DATA_FORMAT = 0x31;

constexpr uint8_t DEVICE_ID = 0xE5;
constexpr uint8_t INTERRUPTS_DISABLED = 0x00;
constexpr uint8_t STANDBY = 0x00;
constexpr uint8_t FULL_RESOLUTION_2G = 0x08;
constexpr uint8_t OUTPUT_RATE_50_HZ = 0x09;
constexpr uint8_t ACTIVITY_THRESHOLD = 12;
constexpr uint8_t ACTIVITY_AC_COUPLED_XYZ = 0xF0;
constexpr uint8_t ALL_INTERRUPTS_TO_INT1 = 0x00;
constexpr uint8_t MEASUREMENT = 0x08;
constexpr uint8_t ACTIVITY_INTERRUPT_ENABLED = 0x10;
}