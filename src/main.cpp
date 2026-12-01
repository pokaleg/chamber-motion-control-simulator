// src/main.cpp
#include "chamber_simulator.hpp"

#include <chrono>
#include <iostream>
#include <thread>

int main() {
    ChamberSimulator sim;
    sim.start();

    std::cout << "[SIM] Initial state: " << ChamberSimulator::stateToString(sim.getState())
              << ", Pressure: " << sim.getPressure() << " mTorr\n";

    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    sim.commandTargetPressure(500.0);
    std::cout << "[SIM] Commanded setpoint: 500.0 mTorr\n";

    std::this_thread::sleep_for(std::chrono::milliseconds(900));
    std::cout << "[SIM] Mid-run state: " << ChamberSimulator::stateToString(sim.getState())
              << ", Pressure: " << sim.getPressure() << " mTorr\n";

    sim.injectFaultPressure(900000.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::cout << "[SIM] After over-pressure event, state: "
              << ChamberSimulator::stateToString(sim.getState()) << "\n";

    sim.injectFaultPressure(760000.0);
    if (sim.clearFault()) {
        std::cout << "[SIM] Fault cleared, returned to: "
                  << ChamberSimulator::stateToString(sim.getState()) << "\n";
    }

    sim.stop();

    if (sim.exportCsv("telemetry_log.csv")) {
        std::cout << "[SIM] Exported telemetry_log.csv ("
                  << sim.getTelemetrySnapshot().size() << " samples)\n";
    }

    return 0;
}