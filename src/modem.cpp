#include "modem.h"
#include "payload_helper.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>
#include "telemetry_config.h"
#include "supabase_ca.h"

namespace {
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

    Position fix{};
    if (!coordinate(fields[0], fields[1], true, fix.latitude) ||
        !coordinate(fields[2], fields[3], false, fix.longitude)) return false;

    const char* speed = fields[7].c_str();
    char* end;
    const double knots = strtod(speed, &end);
    fix.speed_kmh = knots * 1.852;
    if (end == speed || *end != '\0' || knots < 0 || !std::isfinite(fix.speed_kmh)) return false;
    fix.utc_date = std::move(fields[4]);
    fix.utc_time = std::move(fields[5]);
    position = std::move(fix);
    return true;
}
}  // namespace

void Modem::init() {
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

void Modem::wait_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

bool Modem::wait_modem_response(uint32_t timeout, const char* expected,
                         std::string* data, const char* prefix, std::string* error) {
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

void Modem::turnOff() {
    if (send_command("AT", 800)) {
        if (!send_command("AT+CPOF", 3000)) puts("The modem did not acknowledge the shutdown command.");
        wait_ms(3000);
    }
}

void Modem::write_modem_command(const char* command) {
    uart_flush_input(modem);
    uart_write_bytes(modem, command, strlen(command));
    uart_write_bytes(modem, "\r", 1);
}

int Modem::write_data(const char* data, std::size_t length) {
    return uart_write_bytes(modem, data, length);
}

bool Modem::send_command(const char* command, uint32_t timeout,
                            std::string* data, const char* prefix) {
    write_modem_command(command);
    return wait_modem_response(timeout, "OK", data, prefix);
}

bool Modem::start_gps_modem() {
    for (int i = 0; i < 3; ++i)
        if (send_command("AT", 700)) return true;
    ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_4, GPIO_MODE_OUTPUT));
    gpio_set_level(GPIO_NUM_4, 0);
    wait_ms(100);
    gpio_set_level(GPIO_NUM_4, 1);
    wait_ms(1000);
    gpio_set_level(GPIO_NUM_4, 0);
    for (int i = 0; i < 20; ++i)
        if (send_command("AT", 800)) return true;
    return false;
}

bool Modem::get_gps_position(Position& position, uint32_t timeout_ms) {
    if (!start_gps_modem()) { puts("The modem did not respond to AT commands."); return false; }
    std::string state;
    send_command("AT+CGNSSPWR?", 1500, &state, "+CGNSSPWR:");
    state.erase(0, state.find_first_not_of(" "));
    if (state.compare(0, 1, "1") != 0 && !send_command("AT+CGNSSPWR=1", 10000)) {
        puts("Could not enable GNSS.");
        return false;
    }
    const int64_t deadline = esp_timer_get_time() + timeout_ms * 1000LL;
    while (true) {
        const int64_t remaining_ms = (deadline - esp_timer_get_time()) / 1000;
        if (remaining_ms <= 0) break;
        std::string data;
        if (send_command("AT+CGPSINFO", std::min<int64_t>(2500, remaining_ms),
                         &data, "+CGPSINFO:") && parse_position(std::move(data), position)) {
            printf("Position: %.6f, %.6f (%.2f km/h)\n",
                   position.latitude, position.longitude, position.speed_kmh);
            return true;
        }
        const int64_t pause_ms = (deadline - esp_timer_get_time()) / 1000;
        if (pause_ms > 0) wait_ms(std::min<int64_t>(2000, pause_ms));
    }
    printf("No GPS fix after %lu seconds.\n", static_cast<unsigned long>(timeout_ms / 1000));
    return false;
}

bool Modem::send_position_lte(const Position& position) {
    const auto json = PayloadHelper::position_to_json(position, false);
    if (json.empty()) return false;

    if (*telemetry::sim_apn) {
        const std::string apn = std::string("AT+CGDCONT=1,\"IP\",\"") + telemetry::sim_apn + "\"";
        if (!send_command(apn.c_str(), 3000)) {
            puts("Modem rejected APN configuration.");
            return false;
        }
    }

    if (!wait_for_lte()) {
        puts("The modem did not register on the LTE network.");
        return false;
    }

    if (!sync_modem_clock(position) || !configure_modem_tls()) return false;

    if (!send_command("AT+HTTPINIT", 120000)) {
        puts("Could not start the modem HTTP session (AT+HTTPINIT).");
        return false;
    }
    const bool sent = post_position_json(json.data(), json.size());
    send_command("AT+HTTPTERM", 3000);
    return sent;
}

bool Modem::wait_for_lte() {
    const int64_t deadline = esp_timer_get_time() + 30000000LL;
    while (esp_timer_get_time() < deadline) {
        std::string registration;
        int mode, status;
        if (send_command("AT+CEREG?", 1500, &registration, "+CEREG:") &&
            sscanf(registration.c_str(), "%d,%d", &mode, &status) == 2 &&
            (status == 1 || status == 5)) return true;
        wait_ms(1000);
    }
    return false;
}

bool Modem::sync_modem_clock(const Position& position) {
    const std::string date = position.utc_date;
    const std::string time = position.utc_time.substr(0, 6);
    if (date.size() != 6 || time.size() != 6 ||
        date.find_first_not_of("0123456789") != std::string::npos ||
        time.find_first_not_of("0123456789") != std::string::npos) {
        puts("TLS: The GPS fix did not include a valid UTC date and time.");
        return false;
    }

    const std::string utc = date.substr(4, 2) + "/" + date.substr(2, 2) + "/" +
                            date.substr(0, 2) + "," + time.substr(0, 2) + ":" +
                            time.substr(2, 2) + ":" + time.substr(4, 2) + "+00";
    const std::string command = "AT+CCLK=\"" + utc + "\"";
    if (!send_command(command.c_str(), 3000)) {
        puts("TLS: modem rejected UTC time configuration (AT+CCLK).");
        return false;
    }
    printf("TLS: time set from GPS: %s\n", utc.c_str());
    return true;
}

bool Modem::configure_modem_tls() {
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

bool Modem::ensure_modem_ca() {
    std::string certificate;
    const std::string name = std::string("\"") + telemetry::modem_ca_file + "\"";
    const std::string entry = "+CCERTLIST: " + name.substr(0, name.size() - 1);
    if (!send_command("AT+CCERTLIST", 5000, &certificate, entry.c_str())) {
        puts("TLS: Could not list certificates on the modem (AT+CCERTLIST).");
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
    if (write_data(supabase_ca_pem, length) != static_cast<int>(length)) {
        puts("TLS: Could not send the CA certificate to the modem over UART.");
        return false;
    }
    if (!wait_modem_response(10000, "OK", nullptr, "", &error)) {
        printf("TLS: The modem could not save the CA certificate (%s).\n", error.c_str());
        return false;
    }
    printf("TLS: Saved CA certificate %s on the modem.\n", telemetry::modem_ca_file);
    return true;
}

bool Modem::post_position_json(const char* json, size_t length) {
    const std::string api_header = std::string("AT+HTTPPARA=\"USERDATA\",\"apikey: ") +
                                   telemetry::supabase_publishable_key + "\"";
    const std::string url = std::string("AT+HTTPPARA=\"URL\",\"") + telemetry::coordinates_url + "\"";
    if (!send_command(url.c_str(), 3000) ||
        !send_command("AT+HTTPPARA=\"CONTENT\",\"application/json\"", 3000) ||
        !send_command("AT+HTTPPARA=\"SSLCFG\",0", 3000) ||
        !send_command(api_header.c_str(), 3000)) {
        puts("Could not configure the modem HTTP request.");
        return false;
    }

    char command[40];
    snprintf(command, sizeof(command), "AT+HTTPDATA=%u,10000", static_cast<unsigned>(length));
    write_modem_command(command);
    if (!wait_modem_response(3000, "DOWNLOAD") ||
        write_data(json, length) != static_cast<int>(length) ||
        !wait_modem_response(12000, "OK")) {
        puts("The modem did not accept the JSON payload.");
        return false;
    }

    write_modem_command("AT+HTTPACTION=1");
    std::string response;
    int method, status, response_length;
    if (!wait_modem_response(90000, "+HTTPACTION:", &response, "+HTTPACTION:") ||
        sscanf(response.c_str(), "%d,%d,%d", &method, &status, &response_length) != 3 ||
        method != 1) {
        puts("The modem did not return a valid result for the LTE POST.");
        return false;
    }
    if (status == 715) {
        puts("TLS: The modem could not establish a session (715).");
        std::string version;
        if (send_command("AT+CGMR", 2000, &version, "") && !version.empty()) {
            printf("TLS: Modem firmware: %s\n", version.c_str());
        }
        return false;
    }
    printf("Supabase POST over LTE returned status %d.\n", status);
    return status >= 200 && status < 300;
}
