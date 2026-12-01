#include <payload_helper.h>
#include <position.h>
#include "esp_mac.h"

std::string PayloadHelper::position_to_json(const Position& position, bool is_wifi) {
    uint8_t mac[6];
    if (esp_efuse_mac_get_default(mac) != ESP_OK) return {};
    char json[160];
    const int length = snprintf(
        json, sizeof(json),
        "{\"device_id\":\"esp32-%02x%02x%02x%02x%02x%02x\","
        "\"latitude\":%.14f,\"longitude\":%.14f,\"speed\":%.2f,\"isWifi\":%s}",
        unsigned(mac[0]), unsigned(mac[1]), unsigned(mac[2]),
        unsigned(mac[3]), unsigned(mac[4]), unsigned(mac[5]),
        position.latitude, position.longitude, position.speed_kmh, is_wifi ? "true" : "false");
    if (length <= 0 || length >= static_cast<int>(sizeof(json))) return {};
    return std::string(json, length);
}