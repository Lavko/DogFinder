#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include <cstdint>

class Adxl345 {
public:
    explicit Adxl345(gpio_num_t motion_pin) : motionPin(motion_pin) {}

    void init();
    void configure_behaviour();
    bool is_ready();
    void disable_interrupts();
    bool detect_motion();

private:
    void write_i2c_reg(uint8_t reg, uint8_t value);
    uint8_t read_i2c_reg(uint8_t reg);
    void wait_ms(uint32_t ms);

    uint8_t sensor = 0x53;
    i2c_master_dev_handle_t accelerometer;
    const gpio_num_t motionPin;
    uint32_t motionWindowMs = 1000;
};
