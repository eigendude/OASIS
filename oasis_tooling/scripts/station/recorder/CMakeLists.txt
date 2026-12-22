# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20)
project(station_record LANGUAGES CXX)
find_package(rclcpp REQUIRED)
add_executable(record_native record.cpp)
target_compile_features(record_native PRIVATE cxx_std_17)
target_link_libraries(record_native PRIVATE rclcpp::rclcpp)
