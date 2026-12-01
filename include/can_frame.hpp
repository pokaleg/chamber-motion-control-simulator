#pragma once

#include <array>
#include <cstdint>
#include <cstring>

struct CanFrame {
    uint32_t arbitration_id{0};
    uint8_t dlc{0};
    std::array<uint8_t, 8> data{};
};

inline CanFrame encodePressureTelemetry(uint32_t can_id, double pressure_mtorr) {
    CanFrame frame{};
    frame.arbitration_id = can_id;
    frame.dlc = sizeof(double);
    std::memcpy(frame.data.data(), &pressure_mtorr, sizeof(double));
    return frame;
}

inline double decodePressureTelemetry(const CanFrame& frame) {
    double pressure_mtorr = 0.0;
    if (frame.dlc >= sizeof(double)) {
        std::memcpy(&pressure_mtorr, frame.data.data(), sizeof(double));
    }
    return pressure_mtorr;
}