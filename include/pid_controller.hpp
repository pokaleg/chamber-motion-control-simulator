// include/pid_controller.hpp
#pragma once

class PIDController {
public:
    PIDController(double kp, double ki, double kd,
                  double out_min, double out_max, double integral_limit);

    double compute(double setpoint, double measured, double dt_seconds);
    void reset();

private:
    double kp_;
    double ki_;
    double kd_;
    double out_min_;
    double out_max_;
    double integral_limit_;
    double prev_error_{0.0};
    double integral_{0.0};
    bool has_prev_{false};
};