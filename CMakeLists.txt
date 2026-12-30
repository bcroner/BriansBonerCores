cmake_minimum_required(VERSION 3.20)
project(BriansBonerCores VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall -Wextra")

include_directories(sim sched)

add_executable(bbc_sim
    sim/main.cpp
    sim/CoreSim.cpp
    sched/CoreScheduler.cpp
)
