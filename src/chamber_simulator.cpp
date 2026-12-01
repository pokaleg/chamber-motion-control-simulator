// src/chamber_simulator.cpp
#include "chamber_simulator.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>

ChamberSimulator::ChamberSimulator(double max_safe_pressure_mtorr,
                                   double min_safe_pressure_mtorr)
    : max_safe_pressure_mtorr_(max_safe_pressure_mtorr),
      min_safe_pressure_mtorr_(min_safe_pressure_mtorr),
      pid_(0.0025, 0.0004, 0.0001, -100.0, 100.0, 50000.0) {}

ChamberSimulator::~ChamberSimulator() {
    stop();
}

void ChamberSimulator::start() {
    if (running_.exchange(true)) {
        return;
    }
    start_time_ = std::chrono::steady_clock::now();
    control_thread_ = std::thread(&ChamberSimulator::controlLoop, this);
}

void ChamberSimulator::stop() {
    if (!running_.exchange(false)) {
        return;
    }
    if (control_thread_.joinable()) {
        control_thread_.join();
    }
}

bool ChamberSimulator::commandTargetPressure(double target_mtorr) {
    std::lock_guard<std::mutex> lock(mtx_);
    if (state_ == ChamberState::FAULT) {
        return false;
    }
    if (target_mtorr < min_safe_pressure_mtorr_ || target_mtorr > max_safe_pressure_mtorr_) {
        state_ = ChamberState::FAULT;
        return false;
    }
    setpoint_mtorr_ = target_mtorr;
    pid_.reset();
    state_ = ChamberState::RAMPING;
    return true;
}

void ChamberSimulator::injectFaultPressure(double fault_pressure_mtorr) {
    std::lock_guard<std::mutex> lock(mtx_);
    pressure_mtorr_ = fault_pressure_mtorr;
    if (pressure_mtorr_ > max_safe_pressure_mtorr_ || pressure_mtorr_ < min_safe_pressure_mtorr_) {
        state_ = ChamberState::FAULT;
        valve_cmd_pct_ = 0.0;
    }
}

bool ChamberSimulator::clearFault() {
    std::lock_guard<std::mutex> lock(mtx_);
    if (state_ != ChamberState::FAULT) {
        return false;
    }
    if (pressure_mtorr_ > max_safe_pressure_mtorr_ || pressure_mtorr_ < min_safe_pressure_mtorr_) {
        return false;
    }
    pid_.reset();
    state_ = ChamberState::IDLE;
    return true;
}

ChamberState ChamberSimulator::getState() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return state_;
}

double ChamberSimulator::getPressure() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return pressure_mtorr_;
}

std::vector<TelemetryRecord> ChamberSimulator::getTelemetrySnapshot() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return history_;
}

bool ChamberSimulator::exportCsv(const std::string& file_path) const {
    auto snap = getTelemetrySnapshot();
    std::ofstream out(file_path);
    if (!out.is_open()) {
        return false;
    }

    out << "elapsed_ms,state,setpoint_mtorr,pressure_mtorr,valve_cmd_pct,loop_jitter_us\n";
    for (const auto& row : snap) {
        out << std::fixed << std::setprecision(3)
            << row.elapsed_ms << ","
            << stateToString(row.state) << ","
            << row.setpoint_mtorr << ","
            << row.pressure_mtorr << ","
            << row.valve_cmd_pct << ","
            << row.loop_jitter_us << "\n";
    }
    return true;
}

const char* ChamberSimulator::stateToString(ChamberState state) {
    switch (state) {
        case ChamberState::IDLE: return "IDLE";
        case ChamberState::RAMPING: return "RAMPING";
        case ChamberState::STABILIZING: return "STABILIZING";
        case ChamberState::FAULT: return "FAULT";
    }
    return "UNKNOWN";
}

void ChamberSimulator::controlLoop() {
    constexpr auto kPeriod = std::chrono::milliseconds(10);
    constexpr double kDtSec = 0.01;
    auto next_wakeup = std::chrono::steady_clock::now() + kPeriod;

    while (running_) {
        const auto tick_start = std::chrono::steady_clock::now();
        const double jitter_us = std::abs(
            std::chrono::duration<double, std::micro>(tick_start - (next_wakeup - kPeriod)).count());

        {
            std::lock_guard<std::mutex> lock(mtx_);

            if (pressure_mtorr_ > max_safe_pressure_mtorr_ || pressure_mtorr_ < min_safe_pressure_mtorr_) {
                state_ = ChamberState::FAULT;
                valve_cmd_pct_ = 0.0;
            } else if (state_ == ChamberState::RAMPING || state_ == ChamberState::STABILIZING) {
                const double cmd = pid_.compute(setpoint_mtorr_, pressure_mtorr_, kDtSec);
                valve_cmd_pct_ = cmd;

                const double pump_rate = 0.08;
                pressure_mtorr_ += (setpoint_mtorr_ - pressure_mtorr_) * pump_rate + (cmd * 12.0);
                if (pressure_mtorr_ < min_safe_pressure_mtorr_) {
                    pressure_mtorr_ = min_safe_pressure_mtorr_;
                }

                const double rel_error = std::abs(pressure_mtorr_ - setpoint_mtorr_) /
                                         std::max(1.0, setpoint_mtorr_);
                if (rel_error < 0.02) {
                    state_ = ChamberState::STABILIZING;
                } else {
                    state_ = ChamberState::RAMPING;
                }
            }

            const double elapsed_ms =
                std::chrono::duration<double, std::milli>(tick_start - start_time_).count();

            const CanFrame tx_frame = encodePressureTelemetry(0x210, pressure_mtorr_);
            const double decoded_pressure = decodePressureTelemetry(tx_frame);

            history_.push_back(TelemetryRecord{
                elapsed_ms,
                state_,
                setpoint_mtorr_,
                decoded_pressure,
                valve_cmd_pct_,
                jitter_us
            });
        }

        std::this_thread::sleep_until(next_wakeup);
        next_wakeup += kPeriod;
    }
}