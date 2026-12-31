# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.18)
project(station_pipeline LANGUAGES CXX)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d video)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)
enable_testing()
add_subdirectory(.. travel)
add_library(station_replay SHARED replay.cpp pipeline.cpp ../../panel.cpp)
target_link_libraries(station_replay PRIVATE station_travel nlohmann_json::nlohmann_json
                      Threads::Threads ${OpenCV_LIBS})
target_compile_options(station_replay PRIVATE -Wall -Wextra -Werror)
add_executable(runtime-test test.cpp pipeline.cpp)
target_link_libraries(runtime-test PRIVATE station_travel Threads::Threads)
add_test(NAME native-pipeline COMMAND runtime-test)
