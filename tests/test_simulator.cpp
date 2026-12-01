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
}

static void testStateTransitionsAndInterlock() {
    ChamberSimulator sim;
    sim.start();

    assert(sim.getState() == ChamberState::IDLE);
    assert(sim.commandTargetPressure(250.0));
    assert(sim.getState() == ChamberState::RAMPING);

    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    assert(sim.getPressure() < 760000.0);

    sim.injectFaultPressure(950000.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    assert(sim.getState() == ChamberState::FAULT);
    assert(!sim.commandTargetPressure(100.0));
    assert(!sim.clearFault());

    sim.injectFaultPressure(500.0);
    assert(sim.clearFault());
    assert(sim.getState() == ChamberState::IDLE);

    sim.stop();
}

int main() {
    testPidOutputClamping();
    testStateTransitionsAndInterlock();
    std::cout << "All chamber simulator tests passed.\n";
    return 0;
}