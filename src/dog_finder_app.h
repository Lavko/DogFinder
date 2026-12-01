#pragma once

#include "adxl345.h"
#include "modem.h"
#include "esp_event.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

class DogFinderApp {
public:
    void run();

private:
    bool report_position();
    void setShortSleep();
    void setLongSleep();
    bool near_home(const Position& position);
    bool send_home_over_wifi(const Position& gps_position);
    bool post_wifi_position(const Position& position);
    static void on_wifi_ip(void* arg, esp_event_base_t, int32_t, void*);

    static constexpr gpio_num_t motionPin = GPIO_NUM_32;
    Adxl345 accelerometr{motionPin};
    Modem modem{};
    uint32_t fixTimeoutMs = 180000;
    uint32_t retryFixTimeoutMs = 15000;
    uint64_t shortSleepUs = 60ULL * 1000000;
    uint64_t longSleepUs = 30 * shortSleepUs;
    double homeLatitude = 51.30721247422633;
    double homeLongitude = 17.311945053147586;
    uint32_t wifiConnectTimeoutMs = 5000;
    static constexpr EventBits_t WifiHasIp = BIT0;
};
