# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.18)
project(station_railway LANGUAGES CXX)
find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc video calib3d)
add_library(station_railway SHARED section.cpp attachment.cpp measure.cpp fit.cpp ../worker/mailbox.cpp ../worker/heads.cpp)
target_compile_features(station_railway PUBLIC cxx_std_17)
target_compile_options(station_railway PRIVATE -Wall -Wextra -Werror -ffp-contract=off -fno-math-errno)
target_link_libraries(station_railway PRIVATE Threads::Threads ${OpenCV_LIBS})
enable_testing()
add_executable(railway-test test.cpp)
target_link_libraries(railway-test PRIVATE station_railway)
add_test(NAME railway COMMAND railway-test)
