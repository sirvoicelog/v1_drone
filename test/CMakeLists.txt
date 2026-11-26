cmake_minimum_required(VERSION 3.16)
project(host_tests CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(host_tests host_tests.cpp)
target_include_directories(host_tests PRIVATE
    ../components/protocol/include
    ../components/control/include
    ../components/sensors/include
    ../components/sensors
    ../components/telem
    ../components/send_queue/include)
target_compile_options(host_tests PRIVATE -Wall -Wextra -Wswitch-enum)
