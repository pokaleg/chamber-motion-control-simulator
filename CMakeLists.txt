cmake_minimum_required(VERSION 3.16)
project(chamber_motion_control_simulator LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(chamber_core
    src/pid_controller.cpp
    src/chamber_simulator.cpp
)
target_include_directories(chamber_core PUBLIC include)

find_package(Threads REQUIRED)
target_link_libraries(chamber_core PUBLIC Threads::Threads)

add_executable(chamber_sim src/main.cpp)
target_link_libraries(chamber_sim PRIVATE chamber_core)

enable_testing()
add_executable(chamber_tests tests/test_simulator.cpp)
target_link_libraries(chamber_tests PRIVATE chamber_core)
add_test(NAME SimulatorTests COMMAND chamber_tests)