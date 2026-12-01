#include "dog_finder_app.h"
#include "payload_helper.h"
#include "esp_netif.h"
#include "esp_sleep.h"
#include "supabase_ca.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "telemetry_config.h"
#if __has_include("wifi_config.h")
#include "wifi_config.h"
#else
#include "wifi_config.example.h"
#endif

void DogFinderApp::run() {
    accelerometr.init();
    modem.init();

    if (!accelerometr.is_ready()) {
        puts("ADXL345 did not respond with the expected device ID at I2C address 0x53.");
        modem.turnOff();
        ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(longSleepUs));
        puts("Entering deep sleep. Retrying in 30 minutes.");
        fflush(stdout);
        esp_deep_sleep_start();
        return;
    }

    accelerometr.configure_behaviour();

    const auto wakeup = esp_sleep_get_wakeup_cause();
    const bool reporting = wakeup == ESP_SLEEP_WAKEUP_EXT0 || wakeup == ESP_SLEEP_WAKEUP_TIMER;

    if (reporting) {
        puts("Searching for a GPS fix.");
        if (!report_position()) puts("Position report failed.");
    } else {
        puts("Tracker started.");
    }

    modem.turnOff();

    if (reporting && accelerometr.detect_motion()) {
        setShortSleep();
    } else {
        setLongSleep();
    }

    fflush(stdout);
    esp_deep_sleep_start();
}

void DogFinderApp::setShortSleep() {
    accelerometr.disable_interrupts();
    ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(shortSleepUs));
    puts("Motion detected. Entering deep sleep for one minute.");
}

void DogFinderApp::setLongSleep() {
    ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(motionPin, 1));
    ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(longSleepUs));
    puts("Entering deep sleep. Wake on motion or after 30 minutes.");
}

bool DogFinderApp::report_position() {
    Position position{};
    const bool has_fix = modem.get_gps_position(position, fixTimeoutMs);
    modem.send_command("AT+CGNSSPWR=0", 3000);

    if (!has_fix) {
        puts("No GPS fix. Skipping the position report.");
        return false;
    }

    if (wifi_settings::ssid[0] && near_home(position)) {
        if (send_home_over_wifi(position)) return true;
        puts("Wi-Fi report failed. Retrying GPS before sending over LTE.");
        Position fresh_position{};
        if (modem.get_gps_position(fresh_position, retryFixTimeoutMs)) {
            position = fresh_position;
        } else {
            puts("Using the earlier GPS fix for the LTE report.");
        }
        modem.send_command("AT+CGNSSPWR=0", 3000);
    }
    return modem.send_position_lte(position);
}

bool DogFinderApp::near_home(const Position& position) {
    constexpr double metersPerDegree = 111195.0;
    constexpr double radiansPerDegree = 0.017453292519943295;
    const double north = (position.latitude - homeLatitude) * metersPerDegree;
    const double east = (position.longitude - homeLongitude) * metersPerDegree *
                        std::cos(homeLatitude * radiansPerDegree);
    return std::hypot(north, east) <= wifi_settings::home_radius_m;
}

bool DogFinderApp::send_home_over_wifi(const Position& gps_position) {
    wifi_config_t station{};
    static_assert(sizeof(wifi_settings::ssid) - 1 <= sizeof(station.sta.ssid), "SSID too long");
    static_assert(sizeof(wifi_settings::password) - 1 <= sizeof(station.sta.password), "Wi-Fi password too long");
    std::memcpy(station.sta.ssid, wifi_settings::ssid, sizeof(wifi_settings::ssid) - 1);
    std::memcpy(station.sta.password, wifi_settings::password, sizeof(wifi_settings::password) - 1);
    station.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    if (esp_netif_init() != ESP_OK || esp_event_loop_create_default() != ESP_OK) {
        puts("Wi-Fi network initialization failed.");
        return false;
    }
    auto* netif = esp_netif_create_default_wifi_sta();
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    init.nvs_enable = false;
    const bool initialized = esp_wifi_init(&init) == ESP_OK;
    const auto events = xEventGroupCreate();
    esp_event_handler_instance_t ip_handler{};
    const bool registered = initialized && events &&
        esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                            on_wifi_ip, events, &ip_handler) == ESP_OK;
    const bool started = registered &&
        esp_wifi_set_mode(WIFI_MODE_STA) == ESP_OK &&
        esp_wifi_set_config(WIFI_IF_STA, &station) == ESP_OK &&
        esp_wifi_start() == ESP_OK;

    bool sent = false;
    if (!started) {
        puts("Wi-Fi station setup failed.");
    } else if (esp_wifi_connect() != ESP_OK) {
        puts("Could not start the Wi-Fi connection.");
    } else if (!(xEventGroupWaitBits(events, WifiHasIp, pdFALSE, pdTRUE,
                                   pdMS_TO_TICKS(wifiConnectTimeoutMs)) & WifiHasIp)) {
        puts("Wi-Fi connection timed out while waiting for an IP address.");
    } else {
        Position home = gps_position;
        home.latitude = homeLatitude;
        home.longitude = homeLongitude;
        sent = post_wifi_position(home);
    }

    if (started) esp_wifi_stop();
    if (registered) esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, ip_handler);
    if (initialized) esp_wifi_deinit();
    esp_netif_destroy_default_wifi(netif);
    esp_event_loop_delete_default();
    if (events) vEventGroupDelete(events);
    return sent;
}

void DogFinderApp::on_wifi_ip(void* arg, esp_event_base_t, int32_t, void*) {
    xEventGroupSetBits(static_cast<EventGroupHandle_t>(arg), WifiHasIp);
}

bool DogFinderApp::post_wifi_position(const Position& position) {
    const auto json = PayloadHelper::position_to_json(position, true);
    if (json.empty()) return false;

    esp_http_client_config_t config{};
    config.url = telemetry::coordinates_url;
    config.cert_pem = supabase_ca_pem;
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 5000;
    config.disable_auto_redirect = true;
    const auto client = esp_http_client_init(&config);
    if (!client) return false;

    const bool configured =
        esp_http_client_set_header(client, "Content-Type", "application/json") == ESP_OK &&
        esp_http_client_set_header(client, "apikey", telemetry::supabase_publishable_key) == ESP_OK &&
        esp_http_client_set_post_field(client, json.data(), json.size()) == ESP_OK;
    const esp_err_t result = configured ? esp_http_client_perform(client) : ESP_FAIL;
    const int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (result != ESP_OK) {
        printf("Supabase POST over Wi-Fi failed (%s).\n",
               configured ? esp_err_to_name(result) : "HTTP client setup failed");
        return false;
    }
    printf("Supabase POST over Wi-Fi returned HTTP %d.\n", status);
    return status >= 200 && status < 300;
}
