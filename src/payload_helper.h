#pragma once

#include <position.h>

class PayloadHelper {
public:
    static std::string position_to_json(const Position& position, bool is_wifi);
};