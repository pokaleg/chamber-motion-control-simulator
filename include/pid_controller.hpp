// include/pid_controller.hpp
#pragma once

class PIDController {
public:
    PIDController(double kp, double ki, double kd,
                  double out_min, double out_max, double integral_limit);

    double compute(double setpoint, double measured, double dt_seconds);
    void reset();
