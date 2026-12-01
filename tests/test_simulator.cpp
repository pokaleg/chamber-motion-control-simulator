#include "chamber_simulator.hpp"
#include "pid_controller.hpp"

#include <cassert>
#include <chrono>
#include <iostream>
#include <thread>

static void testPidOutputClamping() {
    PIDController pid(2.0, 0.5, 0.1, -50.0, 50.0, 100.0);
    const double out = pid.compute(1000.0, 0.0, 0.1);
    assert(out <= 50.0 && out >= -50.0);
