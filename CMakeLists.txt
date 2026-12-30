cmake_minimum_required(VERSION 3.20)
project(BriansBonerCores LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(bbc_sim
    sim/CoreSim.cpp
    sched/CoreScheduler.cpp
    sim/main.cpp
)
target_include_directories(bbc_sim PRIVATE sim sched)

add_executable(factor_semiprime
    sim/CoreSim.cpp
    sched/CoreScheduler.cpp
    examples/factor_semiprime.cpp
)
target_include_directories(factor_semiprime PRIVATE sim sched)

add_executable(tb_driver sim/CoreSim.cpp tests/tb_driver.cpp)
target_include_directories(tb_driver PRIVATE include sim)
