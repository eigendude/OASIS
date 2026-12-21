# Native host build, separate from the Arduino cross toolchain
cmake_minimum_required(VERSION 3.18)
project(uno_tests LANGUAGES CXX)

set(FIRMWARE_BUILD "" CACHE PATH "Compiled Uno build directory")
load_cache("${FIRMWARE_BUILD}" READ_WITH_PREFIX firmware_ OASIS_MCU_PROFILE ARDUINO_BOARD OASIS_RAIL_BURST)
if(NOT firmware_OASIS_MCU_PROFILE MATCHES "^(conductor|engineer)$" OR
   NOT firmware_ARDUINO_BOARD STREQUAL "Arduino Uno [avr.uno]" OR
   NOT EXISTS "${FIRMWARE_BUILD}/telemetrix_node.hex")
  message(FATAL_ERROR "Build telemetrix_node for the conductor or engineer profile on the Uno first")
endif()

find_path(SIMAVR_INCLUDE_DIR sim_avr.h PATH_SUFFIXES simavr REQUIRED)
find_library(SIMAVR_LIBRARY simavr REQUIRED)
add_executable(conductor_sim conductor_sim.cpp)
target_compile_features(conductor_sim PRIVATE cxx_std_17)
target_include_directories(conductor_sim SYSTEM PRIVATE "${SIMAVR_INCLUDE_DIR}")
target_link_libraries(conductor_sim PRIVATE "${SIMAVR_LIBRARY}")

if(firmware_OASIS_RAIL_BURST)
  target_compile_definitions(conductor_sim PRIVATE ENABLE_RAIL_BURST)
endif()

enable_testing()
add_test(NAME ${firmware_OASIS_MCU_PROFILE}_sim
  COMMAND conductor_sim "${FIRMWARE_BUILD}/telemetrix_node.hex" "${firmware_OASIS_MCU_PROFILE}")
