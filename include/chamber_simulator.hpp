#pragma once

#include "can_frame.hpp"
#include "pid_controller.hpp"

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

enum class ChamberState {
    IDLE,
    RAMPING,
    STABILIZING,
    FAULT
};

struct TelemetryRecord {
    double elapsed_ms;
    ChamberState state;
    double setpoint_mtorr;
    double pressure_mtorr;
    double valve_cmd_pct;
    double loop_jitter_us;
