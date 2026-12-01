
# Chamber Motion Control Simulator

![Language](https://img.shields.io/badge/Language-C%2B%2B17-blue)
![Build](https://img.shields.io/badge/Build-CMake-green)
![Tests](https://img.shields.io/badge/CTest-Passing-brightgreen)
![Platform](https://img.shields.io/badge/Platform-Cross--Platform-lightgrey)

A C++17 vacuum chamber control simulator inspired by semiconductor equipment control systems. The project demonstrates PID-based pressure regulation, multithreaded control loops, safety interlocks, simulated CAN communication, and telemetry monitoring.

## Features

- Discrete PID controller with integral and output clamping
- Periodic 100 Hz multithreaded control loop
- Thread-safe state management using mutexes and atomic variables
- Explicit chamber state machine
- Pressure safety interlocks and fault recovery
- Simulated CAN frame encoding and decoding
- Control loop timing jitter measurement
- CSV telemetry logging
- Automated testing using CTest

## System Architecture

```mermaid
flowchart TD
    A[Target Pressure Command] --> B[Chamber State Machine]
    B --> C[PID Controller]
    C --> D[Simulated Valve Actuator]
    D --> E[Vacuum Chamber Model]
    E --> F[Pressure Feedback]
    F --> C
    F --> G[Safety Interlocks]
    G --> B
    F --> H[Simulated CAN Telemetry]
    H --> I[CSV Logger]
```

## Chamber State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> RAMPING: Valid target command
    RAMPING --> STABILIZING: Within 2% of target
    STABILIZING --> RAMPING: Pressure deviation
    IDLE --> FAULT: Unsafe pressure
    RAMPING --> FAULT: Safety violation
    STABILIZING --> FAULT: Safety violation
    FAULT --> IDLE: Safe pressure and fault reset
```

## Technology Stack

| Component | Technology |
|---|---|
| Programming Language | C++17 |
| Build System | CMake |
| Concurrency | std::thread, std::mutex, std::atomic |
| Control Algorithm | Discrete PID |
| Communication | Simulated CAN frames |
| Timing | std::chrono |
| Testing | CTest, C++ assertions |
| Telemetry | CSV |
| Version Control | Git and GitHub |

## Project Structure

```text
chamber-motion-control-simulator/
├── include/
│   ├── can_frame.hpp
│   ├── chamber_simulator.hpp
│   └── pid_controller.hpp
├── src/
│   ├── chamber_simulator.cpp
│   ├── main.cpp
│   └── pid_controller.cpp
├── tests/
│   └── test_simulator.cpp
├── CMakeLists.txt
├── .gitignore
└── README.md
```

## Prerequisites

- C++17-compatible compiler
- CMake 3.16 or later
- Visual Studio Build Tools for Windows, or GCC/Clang for Linux and macOS

## Build and Run

### Windows

```cmd
cmake -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
build\Debug\chamber_sim.exe
```

### Linux / macOS

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
./build/chamber_sim
```

## Telemetry

The simulator generates `telemetry_log.csv` with the following fields:

| Field | Description |
|---|---|
| elapsed_ms | Elapsed simulation time |
| state | Current chamber state |
| setpoint_mtorr | Target pressure |
| pressure_mtorr | Measured pressure |
| valve_cmd_pct | Simulated actuator command |
| loop_jitter_us | Control loop timing deviation |

## Testing

The automated test suite validates:

- PID output clamping
- Chamber state transitions
- Pressure reduction
- Overpressure fault detection
- Command rejection during fault conditions
- Safe fault recovery

### Verified Test Results

```text
Test: SimulatorTests
Result: Passed
Tests passed: 1/1
Pass rate: 100%
```

Verified using Microsoft Visual Studio 2022 Build Tools on Windows.

## Engineering Concepts Demonstrated

- Object-oriented C++ design
- Feedback control systems
- Concurrent programming and synchronization
- State machine implementation
- Safety interlock logic
- Binary telemetry serialization
- Periodic task scheduling
- Automated software testing

## Limitations

- Sensors, actuators, and CAN communication are simulated without physical hardware.
- The control loop uses best-effort user-space scheduling rather than hard real-time guarantees.
- CAN serialization uses native byte order.
- PID tuning requires further improvement to reduce pressure undershoot and achieve reliable setpoint convergence.
- This project is not a production safety-critical controller.

## Future Enhancements

- PID gain tuning and convergence testing
- Pressure and timing jitter visualization
- Additional sensor and actuator fault scenarios
- Hardware-in-the-loop integration
- Continuous integration using GitHub Actions
