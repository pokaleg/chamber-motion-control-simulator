#pragma once

#include <array>
#include <cstdint>
#include <cstring>

struct CanFrame {
    uint32_t arbitration_id{0};
    uint8_t dlc{0};
    std::array<uint8_t, 8> data{};
