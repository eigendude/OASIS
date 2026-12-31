# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.18)
project(station_travel_review LANGUAGES CXX)

# Deliberately separate from the installed native reader and control build
enable_testing()
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d video)
add_subdirectory(.. travel)
add_library(travel_review STATIC evidence.cpp)
target_link_libraries(travel_review PUBLIC station_travel PRIVATE nlohmann_json::nlohmann_json)
target_compile_options(travel_review PRIVATE -Wall -Wextra -Werror)
add_executable(evidence-test test.cpp)
target_link_libraries(evidence-test PRIVATE travel_review nlohmann_json::nlohmann_json)
add_test(NAME paired-evidence COMMAND evidence-test)
add_executable(travel-archive archive.cpp ../../panel.cpp)
target_link_libraries(travel-archive PRIVATE travel_review ${OpenCV_LIBS})
