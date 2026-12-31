# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.18)
project(station_travel LANGUAGES CXX)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d video)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(contact "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../oasis_control/oasis_control/train/contact.json" CACHE FILEPATH "Station T0 registration")
add_custom_command(OUTPUT calibration.inc COMMAND "${Python3_EXECUTABLE}"
  "${CMAKE_CURRENT_SOURCE_DIR}/../calibration.py" "${contact}" calibration.inc
  DEPENDS ../calibration.py "${contact}" VERBATIM)
add_library(station_travel STATIC travel.cpp calibration.inc)
target_compile_features(station_travel PUBLIC cxx_std_17)
target_compile_options(station_travel PRIVATE -Wall -Wextra -Werror)
target_link_libraries(station_travel PRIVATE ${OpenCV_LIBS})
target_include_directories(station_travel PUBLIC "${CMAKE_CURRENT_BINARY_DIR}")
enable_testing()
add_executable(travel-test test.cpp)
target_link_libraries(travel-test PRIVATE station_travel)
add_test(NAME station-travel COMMAND travel-test)
