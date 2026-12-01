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
};

class ChamberSimulator {
public:
    ChamberSimulator(double max_safe_pressure_mtorr = 850000.0,
                     double min_safe_pressure_mtorr = 0.1);
    ~ChamberSimulator();

    void start();
    void stop();

    bool commandTargetPressure(double target_mtorr);
    void injectFaultPressure(double fault_pressure_mtorr);
    bool clearFault();

    ChamberState getState() const;
    double getPressure() const;
    std::vector<TelemetryRecord> getTelemetrySnapshot() const;
    bool exportCsv(const std::string& file_path) const;

    static const char* stateToString(ChamberState state);
