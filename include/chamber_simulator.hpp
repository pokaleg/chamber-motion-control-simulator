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
