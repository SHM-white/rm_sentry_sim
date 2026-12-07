#pragma once
#include <cstdint>

struct can_frame {
    std::uint32_t id = 0;
    std::uint8_t dlc = 0;
    std::uint8_t flags = 0;
    std::uint8_t data[8]{};
};
