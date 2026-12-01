#pragma once

#include "driver/uart.h"
#include "position.h"
#include <cstddef>
#include <cstdint>
#include <string>

class Modem {

public:
    void init();
    bool get_gps_position(Position& position, uint32_t timeout_ms);
    void turnOff();
    void write_modem_command(const char* command);
    int write_data(const char* data, std::size_t length);
    bool wait_modem_response(uint32_t timeout, const char* expected,
        std::string* data = nullptr, const char* prefix = "",
        std::string* error = nullptr);
    bool send_command(const char* command, uint32_t timeout,
        std::string* data = nullptr, const char* prefix = "");
    bool send_position_lte(const Position& position);

private:
    void wait_ms(uint32_t ms);
    bool start_gps_modem();
    bool wait_for_lte();
    bool sync_modem_clock(const Position& position);
    bool configure_modem_tls();
    bool ensure_modem_ca();
    bool post_position_json(const char* json, size_t length);

    uart_port_t modem = UART_NUM_1;
};
