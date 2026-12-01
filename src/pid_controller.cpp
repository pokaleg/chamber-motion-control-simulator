// src/pid_controller.cpp
#include "pid_controller.hpp"

#include <algorithm>

PIDController::PIDController(double kp, double ki, double kd,
                           double out_min, double out_max, double integral_limit)
    : kp_(kp),
      ki_(ki),
      kd_(kd),
      out_min_(out_min),
      out_max_(out_max),
      integral_limit_(integral_limit) {}

double PIDController::compute(double setpoint, double measured, double dt_seconds) {
    if (dt_seconds <= 0.0) {
        return 0.0;
    }

    const double error = setpoint - measured;

    integral_ += error * dt_seconds;
    integral_ = std::clamp(integral_, -integral_limit_, integral_limit_);

    double derivative = 0.0;
    if (has_prev_) {
        derivative = (error - prev_error_) / dt_seconds;
    } else {
        has_prev_ = true;
    }
    prev_error_ = error;

    const double raw_output = (kp_ * error) + (ki_ * integral_) + (kd_ * derivative);
    return std::clamp(raw_output, out_min_, out_max_);
}

void PIDController::reset() {
    prev_error_ = 0.0;
    integral_ = 0.0;
    has_prev_ = false;
}