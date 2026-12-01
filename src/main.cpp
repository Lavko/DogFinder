#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_sleep.h"
#include "esp_wifi.h"
#include "telemetry_config.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "supabase_ca.h"
#if __has_include("wifi_config.h")
#include "wifi_config.h"
#else
#include "wifi_config.example.h"
#endif
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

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

constexpr uint8_t sensor = 0x53;
constexpr gpio_num_t motionPin = GPIO_NUM_32;
constexpr uint32_t fixTimeoutMs = 180000;
constexpr uint32_t retryFixTimeoutMs = 15000;
constexpr uint32_t wifiConnectTimeoutMs = 5000;
constexpr double homeLatitude = 51.30721247422633;
constexpr double homeLongitude = 17.311945053147586;
constexpr char coordinatesUrl[] = "https://welgknrnhjruvfftkvfg.supabase.co/rest/v1/Coordinates";
constexpr uint64_t shortSleepUs = 60ULL * 1000000;
constexpr uint64_t longSleepUs = 30 * shortSleepUs;
constexpr uint32_t motionWindowMs = 1000;
constexpr uart_port_t modem = UART_NUM_1;
i2c_master_dev_handle_t accelerometer;

void wait_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

void write_i2c_reg(uint8_t reg, uint8_t value) {
    uint8_t frame[] = {reg, value};
    ESP_ERROR_CHECK(i2c_master_transmit(accelerometer, frame, sizeof(frame), 100));
}

uint8_t read_i2c_reg(uint8_t reg) {
    uint8_t value;
    ESP_ERROR_CHECK(i2c_master_transmit_receive(accelerometer, &reg, 1, &value, 1, 100));
    return value;
}

// Read a final response, or wait for a modem prompt or asynchronous result.
bool wait_modem_response(uint32_t timeout, const char* expected,
                         std::string* data = nullptr, const char* prefix = "",
                         std::string* error = nullptr) {
    const int64_t deadline = esp_timer_get_time() + timeout * 1000LL;
    std::string line;
    while (esp_timer_get_time() < deadline) {
        char c;
        if (uart_read_bytes(modem, &c, 1, pdMS_TO_TICKS(30)) != 1) continue;
        if (c == '\r') continue;
        if (c == '>' && line.empty() && strcmp(expected, ">") == 0) return true;
        if (c != '\n') {
            if (line.length() < 250) line += c;
            continue;
        }
        if (line == "ERROR" || line.compare(0, 11, "+CME ERROR:") == 0 ||
            line.compare(0, 11, "+CMS ERROR:") == 0) {
            if (error) *error = line;
            return false;
        }
        if (data && !line.empty() && line != expected && line.compare(0, strlen(prefix), prefix) == 0) {
            *data = line.substr(strlen(prefix));
            if (strcmp(expected, prefix) == 0) return true;
        }
        if (line == expected) return true;
        line.clear();
    }
    if (error) *error = "timeout";
    return false;
}

void write_modem_command(const char* command) {
    uart_flush_input(modem);
    uart_write_bytes(modem, command, strlen(command));
    uart_write_bytes(modem, "\r", 1);
}

bool send_modem_command(const char* command, uint32_t timeout,
                            std::string* data = nullptr, const char* prefix = "") {
    write_modem_command(command);
    return wait_modem_response(timeout, "OK", data, prefix);
}

bool start_gps_modem() {
    for (int i = 0; i < 3; ++i)
        if (send_modem_command("AT", 700)) return true;
    ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_4, GPIO_MODE_OUTPUT));
    gpio_set_level(GPIO_NUM_4, 0);
    wait_ms(100);
    gpio_set_level(GPIO_NUM_4, 1);
    wait_ms(1000);
    gpio_set_level(GPIO_NUM_4, 0);
    for (int i = 0; i < 20; ++i)
        if (send_modem_command("AT", 800)) return true;
    return false;
}

bool coordinate(const std::string& field, const std::string& hemi, bool latitude, double& result) {
    if (field.empty() || (latitude ? (hemi != "N" && hemi != "S")
                                     : (hemi != "E" && hemi != "W"))) return false;
    char* end;
    double raw = strtod(field.c_str(), &end);
    if (*end || !std::isfinite(raw) || raw < 0 || raw > 18000) return false;
    int deg = int(raw / 100);
    double minutes = raw - deg * 100;
    result = deg + minutes / 60;
    if (minutes >= 60 || result > (latitude ? 90 : 180)) return false;
    if (hemi == "S" || hemi == "W") result = -result;
    return true;
}

struct Position {
    double latitude;
    double longitude;
    double speed_kmh;
    std::string utc_date;
    std::string utc_time;
};

bool parse_position(std::string data, Position& position) {
    data.erase(0, data.find_first_not_of(' '));
    std::string fields[8];
    size_t start = 0;
    for (size_t i = 0; i < 8; ++i) {
        const size_t comma = data.find(',', start);
        fields[i] = data.substr(start, comma - start);
        if (i == 7) break;
        if (comma == std::string::npos) return false;
        start = comma + 1;
    }

    if (!coordinate(fields[0], fields[1], true, position.latitude) ||
        !coordinate(fields[2], fields[3], false, position.longitude)) return false;

    const char* speed = fields[7].c_str();
    char* end;
    const double knots = strtod(speed, &end);
    position.speed_kmh = knots * 1.852;
    position.utc_date = fields[4];
    position.utc_time = fields[5];
    return end != speed && *end == '\0' && knots >= 0 && std::isfinite(position.speed_kmh);
}

bool get_gps_position(Position& position, uint32_t timeout_ms = fixTimeoutMs) {
    if (!start_gps_modem()) { puts("Brak odpowiedzi modemu na AT."); return false; }
    std::string state;
    send_modem_command("AT+CGNSSPWR?", 1500, &state, "+CGNSSPWR:");
    state.erase(0, state.find_first_not_of(" "));
    if (state.compare(0, 1, "1") != 0 && !send_modem_command("AT+CGNSSPWR=1", 10000)) {
        puts("Blad wlaczania GNSS.");
        return false;
    }
    puts("Ruch. Szukam pozycji GPS...");
    const int64_t deadline = esp_timer_get_time() + timeout_ms * 1000LL;
    while (true) {
        const int64_t remaining_ms = (deadline - esp_timer_get_time()) / 1000;
        if (remaining_ms <= 0) break;
        std::string data;
        if (send_modem_command("AT+CGPSINFO", std::min<int64_t>(2500, remaining_ms),
                               &data, "+CGPSINFO:") &&
            parse_position(data, position)) {
            printf("Pozycja: %.6f, %.6f (%.2f km/h)\n",
                   position.latitude, position.longitude, position.speed_kmh);
            return true;
        }
        const int64_t pause_ms = (deadline - esp_timer_get_time()) / 1000;
        if (pause_ms > 0) wait_ms(std::min<int64_t>(2000, pause_ms));
    }
    printf("Brak pozycji GPS po %lu s.\n", static_cast<unsigned long>(timeout_ms / 1000));
    return false;
}

bool wait_for_lte() {
    const int64_t deadline = esp_timer_get_time() + 30000000LL;
    while (esp_timer_get_time() < deadline) {
        std::string registration;
        int mode, status;
        if (send_modem_command("AT+CEREG?", 1500, &registration, "+CEREG:") &&
            sscanf(registration.c_str(), "%d,%d", &mode, &status) == 2 &&
            (status == 1 || status == 5)) return true;
        wait_ms(1000);
    }
    return false;
}

bool post_position_json(const char* json, size_t length) {
    const std::string api_header = std::string("AT+HTTPPARA=\"USERDATA\",\"apikey: ") +
                                   telemetry::supabase_publishable_key + "\"";
    const std::string url = std::string("AT+HTTPPARA=\"URL\",\"") + coordinatesUrl + "\"";
    if (!send_modem_command(url.c_str(), 3000) ||
        !send_modem_command("AT+HTTPPARA=\"CONTENT\",\"application/json\"", 3000) ||
        !send_modem_command("AT+HTTPPARA=\"SSLCFG\",0", 3000) ||
        !send_modem_command(api_header.c_str(), 3000)) {
        puts("Blad ustawien HTTP modemu.");
        return false;
    }

    char command[40];
    snprintf(command, sizeof(command), "AT+HTTPDATA=%u,10000", static_cast<unsigned>(length));
    write_modem_command(command);
    if (!wait_modem_response(3000, "DOWNLOAD") ||
        uart_write_bytes(modem, json, length) != static_cast<int>(length) ||
        !wait_modem_response(12000, "OK")) {
        puts("Modem nie przyjal danych JSON.");
        return false;
    }

    write_modem_command("AT+HTTPACTION=1");
    std::string response;
    int method, status, response_length;
    if (!wait_modem_response(90000, "+HTTPACTION:", &response, "+HTTPACTION:") ||
        sscanf(response.c_str(), "%d,%d,%d", &method, &status, &response_length) != 3 ||
        method != 1) {
        puts("Brak wyniku POST z modemu.");
        return false;
    }
    if (status == 715) {
        puts("TLS: modem nie zestawil sesji (715).");
        std::string version;
        if (send_modem_command("AT+CGMR", 2000, &version, "") && !version.empty()) {
            printf("TLS: firmware modemu: %s\n", version.c_str());
        }
        return false;
    }
    printf("Supabase POST: %d\n", status);
    return status >= 200 && status < 300;
}

bool ensure_modem_ca() {
    std::string certificate;
    const std::string name = std::string("\"") + telemetry::modem_ca_file + "\"";
    const std::string entry = "+CCERTLIST: " + name.substr(0, name.size() - 1);
    if (!send_modem_command("AT+CCERTLIST", 5000, &certificate, entry.c_str())) {
        puts("TLS: nie udalo sie sprawdzic certyfikatow (AT+CCERTLIST).");
        return false;
    }
    if (certificate == "\"") return true;

    const size_t length = strlen(supabase_ca_pem);
    const std::string download = "AT+CCERTDOWN=" + name + "," + std::to_string(length);
    write_modem_command(download.c_str());
    std::string error;
    if (!wait_modem_response(5000, ">", nullptr, "", &error)) {
        printf("TLS: AT+CCERTDOWN: %s\n", error.c_str());
        return false;
    }
    if (uart_write_bytes(modem, supabase_ca_pem, length) != static_cast<int>(length)) {
        puts("TLS: blad wysylania certyfikatu przez UART.");
        return false;
    }
    if (!wait_modem_response(10000, "OK", nullptr, "", &error)) {
        printf("TLS: modem nie zapisal certyfikatu: %s\n", error.c_str());
        return false;
    }
    printf("TLS: zapisano %s w modemie.\n", telemetry::modem_ca_file);
    return true;
}

bool sync_modem_clock(const Position& position) {
    const std::string date = position.utc_date;
    const std::string time = position.utc_time.substr(0, 6);
    if (date.size() != 6 || time.size() != 6 ||
        date.find_first_not_of("0123456789") != std::string::npos ||
        time.find_first_not_of("0123456789") != std::string::npos) {
        puts("TLS: brak poprawnego czasu UTC z GPS.");
        return false;
    }

    const std::string utc = date.substr(4, 2) + "/" + date.substr(2, 2) + "/" +
                            date.substr(0, 2) + "," + time.substr(0, 2) + ":" +
                            time.substr(2, 2) + ":" + time.substr(4, 2) + "+00";
    const std::string command = "AT+CCLK=\"" + utc + "\"";
    if (!send_modem_command(command.c_str(), 3000)) {
        puts("TLS: modem odrzucil ustawienie zegara UTC (AT+CCLK).");
        return false;
    }
    printf("TLS: zegar modemu ustawiony z GPS: %s\n", utc.c_str());
    return true;
}

bool configure_modem_tls() {
    if (!ensure_modem_ca()) return false;

    const std::string ca = std::string("AT+CSSLCFG=\"cacert\",0,\"") + telemetry::modem_ca_file + "\"";
    const char* commands[] = {
        "AT+CSSLCFG=\"sslversion\",0,3",
        "AT+CSSLCFG=\"authmode\",0,1",
        "AT+CSSLCFG=\"enableSNI\",0,1",
        "AT+CSSLCFG=\"ignorelocaltime\",0,0",
        "AT+CSSLCFG=\"negotiatetime\",0,30",
        ca.c_str(),
    };
    for (const char* command : commands) {
        write_modem_command(command);
        std::string error;
        if (!wait_modem_response(3000, "OK", nullptr, "", &error)) {
            printf("TLS: %s: %s\n", command, error.c_str());
            return false;
        }
    }
    return true;
}

std::string position_json(const Position& position, bool is_wifi) {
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

bool send_position_lte(const Position& position) {
    const auto json = position_json(position, false);
    if (json.empty()) return false;

    if (*telemetry::sim_apn) {
        const std::string apn = std::string("AT+CGDCONT=1,\"IP\",\"") + telemetry::sim_apn + "\"";
        if (!send_modem_command(apn.c_str(), 3000)) {
            puts("Modem odrzucil konfiguracje APN.");
            return false;
        }
    }

    if (!wait_for_lte()) {
        puts("Brak rejestracji w LTE.");
        return false;
    }

    if (!sync_modem_clock(position) || !configure_modem_tls()) return false;

    if (!send_modem_command("AT+HTTPINIT", 120000)) {
        puts("Blad uruchamiania HTTP. Sprawdz transmisje danych i APN.");
        return false;
    }
    const bool sent = post_position_json(json.data(), json.size());
    send_modem_command("AT+HTTPTERM", 3000);
    return sent;
}

bool near_home(const Position& position) {
    constexpr double metersPerDegree = 111195.0;
    constexpr double radiansPerDegree = 0.017453292519943295;
    const double north = (position.latitude - homeLatitude) * metersPerDegree;
    const double east = (position.longitude - homeLongitude) * metersPerDegree *
                        std::cos(homeLatitude * radiansPerDegree);
    return std::hypot(north, east) <= wifi_settings::home_radius_m;
}

bool post_wifi_position(const Position& position) {
    const auto json = position_json(position, true);
    if (json.empty()) return false;

    esp_http_client_config_t config{};
    config.url = coordinatesUrl;
    config.cert_pem = supabase_ca_pem;
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 5000;
    config.disable_auto_redirect = true;
    const auto client = esp_http_client_init(&config);
    if (!client) return false;

    const bool success =
        esp_http_client_set_header(client, "Content-Type", "application/json") == ESP_OK &&
        esp_http_client_set_header(client, "apikey", telemetry::supabase_publishable_key) == ESP_OK &&
        esp_http_client_set_post_field(client, json.data(), json.size()) == ESP_OK &&
        esp_http_client_perform(client) == ESP_OK;
    const int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    printf("Supabase POST przez Wi-Fi: %d\n", status);
    return success && status >= 200 && status < 300;
}

constexpr EventBits_t WifiHasIp = BIT0;

void on_wifi_ip(void* arg, esp_event_base_t, int32_t, void*) {
    xEventGroupSetBits(static_cast<EventGroupHandle_t>(arg), WifiHasIp);
}

bool send_home_over_wifi(const Position& gps_position) {
    wifi_config_t station{};
    static_assert(sizeof(wifi_settings::ssid) - 1 <= sizeof(station.sta.ssid), "SSID too long");
    static_assert(sizeof(wifi_settings::password) - 1 <= sizeof(station.sta.password), "Wi-Fi password too long");
    memcpy(station.sta.ssid, wifi_settings::ssid, sizeof(wifi_settings::ssid) - 1);
    memcpy(station.sta.password, wifi_settings::password, sizeof(wifi_settings::password) - 1);
    station.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    if (esp_netif_init() != ESP_OK || esp_event_loop_create_default() != ESP_OK) return false;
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
    if (started && esp_wifi_connect() == ESP_OK &&
        (xEventGroupWaitBits(events, WifiHasIp, pdFALSE, pdTRUE,
                             pdMS_TO_TICKS(wifiConnectTimeoutMs)) & WifiHasIp)) {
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

bool report_position() {
    Position position{};
    const bool has_fix = get_gps_position(position);
    send_modem_command("AT+CGNSSPWR=0", 3000);
    if (!has_fix) return false;

    if (wifi_settings::ssid[0] && near_home(position)) {
        if (send_home_over_wifi(position)) return true;
        puts("Wi-Fi nie dostarczylo pozycji. Ponawiam GPS przed LTE.");
        Position fresh_position{};
        if (get_gps_position(fresh_position, retryFixTimeoutMs)) position = fresh_position;
        send_modem_command("AT+CGNSSPWR=0", 3000);
    }
    return send_position_lte(position);
}

void init_accelerometer() {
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

void init_gps_modem() {
    uart_config_t uart{};
    uart.baud_rate = 115200;
    uart.data_bits = UART_DATA_8_BITS;
    uart.parity = UART_PARITY_DISABLE;
    uart.stop_bits = UART_STOP_BITS_1;
    uart.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uart.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(modem, &uart));
    ESP_ERROR_CHECK(uart_set_pin(modem, 26, 25, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(modem, 1024, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_14, GPIO_MODE_OUTPUT));
    gpio_set_level(GPIO_NUM_14, 0);
}

void configure_adxl_activity() {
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

bool detect_motion() {
    read_i2c_reg(ADXL::INT_SOURCE);
    wait_ms(motionWindowMs);
    return (read_i2c_reg(ADXL::INT_SOURCE) & ADXL::ACTIVITY_INTERRUPT_ENABLED) != 0;
}

extern "C" void app_main() {
    init_accelerometer();
    init_gps_modem();
    
    if (read_i2c_reg(ADXL::DEVID) != ADXL::DEVICE_ID) {
        puts("Brak ADXL345 pod 0x53. Sprawdz podlaczenie i nacisnij RST.");
        return;
    }

    configure_adxl_activity();
    const auto wakeup = esp_sleep_get_wakeup_cause();
    const bool reporting = wakeup == ESP_SLEEP_WAKEUP_EXT0 || wakeup == ESP_SLEEP_WAKEUP_TIMER;
    if (reporting) {
        if (!report_position()) puts("Nie wyslano pozycji.");
    } else {
        puts("Start. Przygotowuje czuwanie.");
    }

    if (send_modem_command("AT", 800)) {
        if (!send_modem_command("AT+CPOF", 3000)) puts("Brak potwierdzenia wylaczenia modemu.");
        wait_ms(3000);
    }

    if (reporting && detect_motion()) {
        write_i2c_reg(ADXL::INT_ENABLE, ADXL::INTERRUPTS_DISABLED);
        write_i2c_reg(ADXL::POWER_CTL, ADXL::STANDBY);
        ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(shortSleepUs));
        puts("Ruch. Uspienie na minute.");
    } else {
        ESP_ERROR_CHECK(esp_sleep_enable_ext0_wakeup(motionPin, 1));
        ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(longSleepUs));
        puts("Czuwanie. Wybudzenie przez ruch lub po 30 minutach.");
    }
    fflush(stdout);
    esp_deep_sleep_start();
}
