#include "adxl345.h"
#include "adxl_registers.h"
#include "driver/rtc_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void Adxl345::init() {
    i2c_master_bus_config_t busConfig{};
    busConfig.i2c_port = I2C_NUM_0;
    busConfig.sda_io_num = GPIO_NUM_21;
    busConfig.scl_io_num = GPIO_NUM_22;
    busConfig.clk_source = I2C_CLK_SRC_DEFAULT;
    busConfig.glitch_ignore_cnt = 7;
    busConfig.flags.enable_internal_pullup = true;
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&busConfig, &bus));
    i2c_device_config_t device{};
    device.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device.device_address = sensor;
    device.scl_speed_hz = 100000;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device, &accelerometer));
    ESP_ERROR_CHECK(rtc_gpio_deinit(motionPin));
    ESP_ERROR_CHECK(gpio_set_direction(motionPin, GPIO_MODE_INPUT));
}

void Adxl345::configure_behaviour() {
    write_i2c_reg(ADXL::INT_ENABLE, ADXL::INTERRUPTS_DISABLED);
    write_i2c_reg(ADXL::POWER_CTL, ADXL::STANDBY);
    write_i2c_reg(ADXL::DATA_FORMAT, ADXL::FULL_RESOLUTION_2G);
    write_i2c_reg(ADXL::BW_RATE, ADXL::OUTPUT_RATE_50_HZ);
    write_i2c_reg(ADXL::THRESH_ACT, ADXL::ACTIVITY_THRESHOLD);
    write_i2c_reg(ADXL::ACT_INACT_CTL, ADXL::ACTIVITY_AC_COUPLED_XYZ);
    write_i2c_reg(ADXL::INT_MAP, ADXL::ALL_INTERRUPTS_TO_INT1);
    write_i2c_reg(ADXL::POWER_CTL, ADXL::MEASUREMENT);
    wait_ms(100);
    read_i2c_reg(ADXL::INT_SOURCE);
    write_i2c_reg(ADXL::INT_ENABLE, ADXL::ACTIVITY_INTERRUPT_ENABLED);
}

bool Adxl345::is_ready() {
    uint8_t device_id{};
    return i2c_master_transmit_receive(accelerometer, &ADXL::DEVID, 1, &device_id, 1, 100) == ESP_OK &&
           device_id == ADXL::DEVICE_ID;
}

void Adxl345::disable_interrupts() {
    write_i2c_reg(ADXL::INT_ENABLE, ADXL::INTERRUPTS_DISABLED);
    write_i2c_reg(ADXL::POWER_CTL, ADXL::STANDBY);
}

bool Adxl345::detect_motion() {
    read_i2c_reg(ADXL::INT_SOURCE);
    wait_ms(motionWindowMs);
    return (read_i2c_reg(ADXL::INT_SOURCE) & ADXL::ACTIVITY_INTERRUPT_ENABLED) != 0;
}

void Adxl345::write_i2c_reg(uint8_t reg, uint8_t value) {
    uint8_t frame[] = {reg, value};
    ESP_ERROR_CHECK(i2c_master_transmit(accelerometer, frame, sizeof(frame), 100));
}

uint8_t Adxl345::read_i2c_reg(uint8_t reg) {
    uint8_t value;
    ESP_ERROR_CHECK(i2c_master_transmit_receive(accelerometer, &reg, 1, &value, 1, 100));
    return value;
}

void Adxl345::wait_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}
