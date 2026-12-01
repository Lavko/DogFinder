#pragma once

#include <string>

class Position {
public:
    double latitude{};
    double longitude{};
    double speed_kmh{};
    std::string utc_date;
    std::string utc_time;
};
