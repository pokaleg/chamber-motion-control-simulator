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
