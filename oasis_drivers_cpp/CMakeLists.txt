################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

cmake_minimum_required(VERSION 3.16)
project(oasis_drivers_cpp)

if(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
  enable_language(OBJCXX)
endif()

################################################################################
# Build configuration
################################################################################

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# TODO: -Wpedantic causes warnings due to libcec
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src)

################################################################################
# Dependencies
################################################################################

list(APPEND CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(oasis_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcutils REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  find_package(CEC REQUIRED)
  find_package(i2cdevlib REQUIRED)
  find_package(UDEV)
else()
  message(STATUS "Building portable driver cores and AHRS/ZUPT nodes; Linux I2C, GPIO and udev nodes are unavailable")
endif()

# NV12 processing and the ROS publication boundary are hardware-independent
if(CMAKE_SYSTEM_NAME STREQUAL "Darwin" OR BUILD_TESTING)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(SWSCALE REQUIRED IMPORTED_TARGET libswscale)
  find_package(camera_info_manager REQUIRED)
  find_package(rcl_interfaces REQUIRED)
  find_package(image_transport REQUIRED)
  find_package(pluginlib REQUIRED)

  add_library(camera_nv12 STATIC src/camera/Nv12.cpp)
  target_link_libraries(camera_nv12 PUBLIC PkgConfig::SWSCALE)

  add_library(camera_publication STATIC src/camera/ros/CameraPublisher.cpp)
  target_link_libraries(camera_publication PUBLIC camera_nv12
    camera_info_manager::camera_info_manager image_transport::image_transport pluginlib::pluginlib
    ${oasis_msgs_TARGETS} ${rcl_interfaces_TARGETS} ${sensor_msgs_TARGETS} rclcpp::rclcpp)
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Darwin")
  find_package(ffmpeg_image_transport_msgs REQUIRED)
  target_sources(camera_publication PRIVATE src/camera/avfoundation/Hevc.mm)
  set_target_properties(camera_publication PROPERTIES
    OBJCXX_STANDARD ${CMAKE_CXX_STANDARD} OBJCXX_STANDARD_REQUIRED YES)
  target_compile_options(camera_publication PRIVATE $<$<COMPILE_LANGUAGE:OBJCXX>:-fobjc-arc>)
  target_link_libraries(camera_publication PUBLIC ${ffmpeg_image_transport_msgs_TARGETS}
    "-framework VideoToolbox" "-framework Foundation" "-framework CoreMedia" "-framework CoreVideo")

  # Built-in camera selection uses the macOS 13 Continuity Camera flag
  include(CheckSourceCompiles)
  check_source_compiles(OBJCXX [[
    #include <Availability.h>
    #if __MAC_OS_X_VERSION_MAX_ALLOWED < 130000
    #error AVFoundation capture requires the macOS 13 SDK
    #endif
    int main() { return 0; }
  ]] HAVE_AVFOUNDATION_CAPTURE_SDK)
  if(NOT HAVE_AVFOUNDATION_CAPTURE_SDK)
    message(STATUS "Skipping AVFoundation capture (requires macOS 13 SDK or newer)")
  endif()
endif()

if(HAVE_AVFOUNDATION_CAPTURE_SDK)
  add_library(avfoundation_capture STATIC
    src/camera/avfoundation/Capture.mm
    src/camera/avfoundation/Trace.cpp
    src/camera/avfoundation/Sample.mm)
  set_target_properties(avfoundation_capture PROPERTIES
    OBJCXX_STANDARD ${CMAKE_CXX_STANDARD} OBJCXX_STANDARD_REQUIRED YES)
  target_compile_options(avfoundation_capture PRIVATE -fobjc-arc)
  target_link_libraries(avfoundation_capture PUBLIC camera_nv12
    "-framework AVFoundation" "-framework CoreMedia" "-framework CoreVideo"
    "-framework AppKit" "-framework Foundation" "-framework IOSurface")

  set(camera_plist "${CMAKE_CURRENT_SOURCE_DIR}/src/camera/avfoundation/Info.plist")
  # Compile the same ROS-free survey, panel detector and registration guard
  # as the central tracker without linking the rendering or fusion stack
  find_package(OpenCV REQUIRED COMPONENTS core imgproc video)
  set(vision_root "${CMAKE_CURRENT_SOURCE_DIR}/../oasis_visualization/src")
  add_library(desk_measurement STATIC
    src/camera/desk/Measurement.cpp
    "${vision_root}/train/scene.cpp"
    "${vision_root}/train/vision.cpp"
    "${vision_root}/train/camera_epoch.cpp"
    "${vision_root}/train/mount.cpp")
  target_include_directories(desk_measurement PUBLIC "${vision_root}")
  target_link_libraries(desk_measurement PUBLIC camera_nv12 ${OpenCV_LIBRARIES})
  add_library(avfoundation_node SHARED src/nodes/AvFoundationCameraNode.cpp
    src/camera/ros/DeskPublisher.cpp)
  target_link_libraries(avfoundation_node PRIVATE desk_measurement ${std_msgs_TARGETS})
  target_link_libraries(avfoundation_node PUBLIC camera_publication avfoundation_capture)
  add_library(avfoundation_camera_component SHARED src/nodes/AvFoundationCameraComponent.cpp)
  target_link_libraries(avfoundation_camera_component PRIVATE
    avfoundation_node rclcpp_components::component)
  rclcpp_components_register_nodes(avfoundation_camera_component
    "OASIS::ROS::AvFoundationCameraComponent")
  install(TARGETS avfoundation_node avfoundation_camera_component LIBRARY DESTINATION lib)

  add_executable(avfoundation_camera src/cli/avfoundation_camera.cpp)
  target_link_libraries(avfoundation_camera PRIVATE
    avfoundation_node rclcpp_components::component_manager)
  target_link_options(avfoundation_camera PRIVATE
    "LINKER:-sectcreate,__TEXT,__info_plist,${camera_plist}")
  set_property(TARGET avfoundation_camera APPEND PROPERTY LINK_DEPENDS "${camera_plist}")
  install(TARGETS avfoundation_camera DESTINATION lib/${PROJECT_NAME})
endif()

################################################################################
# C++ nodes
#
# Note: Sort alphabetically by node
################################################################################

#
# acs37800_power_meter_node
#

add_library(power_meter_core
  src/power_meter/Acs37800Device.cpp
  src/power_meter/CurrentCalibration.cpp
  src/power_meter/I2cMuxResolver.cpp
  src/power_meter/PowerMeterCore.cpp
  src/power_meter/RaspberryPiI2cConfig.cpp
)
target_include_directories(power_meter_core
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

install(TARGETS power_meter_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_sources(power_meter_core PRIVATE
    src/power_meter/LinuxI2cDeviceProbe.cpp
    src/power_meter/LinuxI2cRegisterDevice.cpp
  )

  add_library(acs37800_power_meter_component SHARED
    src/power_meter/SignedStream.cpp
    src/nodes/Acs37800PowerMeterNode.cpp
  )
  target_link_libraries(acs37800_power_meter_component PUBLIC
    power_meter_core
    ${oasis_msgs_TARGETS}
    rclcpp_components::component
    rclcpp::rclcpp
  )

  rclcpp_components_register_nodes(
    acs37800_power_meter_component
    "OASIS::ROS::Acs37800PowerMeterNode"
  )

  add_executable(acs37800_power_meter_node
    src/cli/acs37800_power_meter_node.cpp
  )
  target_link_libraries(acs37800_power_meter_node
    acs37800_power_meter_component
    rclcpp::rclcpp
  )

  install(
    TARGETS
      acs37800_power_meter_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )

  install(
    TARGETS
      acs37800_power_meter_node
    DESTINATION
      lib/${PROJECT_NAME}
  )
endif()

#
# ahrs
#

add_library(ahrs_core
  src/ahrs/AhrsMath.cpp
)
target_link_libraries(ahrs_core PUBLIC
  Eigen3::Eigen
)

add_library(ahrs_component SHARED
  src/nodes/AhrsNode.cpp
)
target_link_libraries(ahrs_component PUBLIC
  ahrs_core
  Eigen3::Eigen
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${oasis_msgs_TARGETS}
  rclcpp_components::component
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  tf2_ros::tf2_ros
)

rclcpp_components_register_node(
  ahrs_component
  PLUGIN "OASIS::ROS::AhrsNode"
  EXECUTABLE ahrs_component_node
)

install(
  TARGETS
    ahrs_core
    ahrs_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

#
# bno086_imu_driver
#

add_library(bno086_drain_policy
  src/imu/bno086/core/Bno086DrainPolicy.cpp
)

add_library(bno086_gravity_utils
  src/imu/bno086/core/Bno086GravityUtils.cpp
)

add_library(bno086_imu_gravity_accel_history
  src/imu/bno086/core/Bno086ImuGravityAccelHistory.cpp
)

add_library(bno086_orientation_covariance_policy
  src/imu/bno086/core/Bno086OrientationCovariancePolicy.cpp
)

add_library(bno086_sample_coherence
  src/imu/bno086/core/Bno086SampleCoherence.cpp
)

add_library(bno086_sh2_timestamp
  src/imu/bno086/core/Bno086Sh2Timestamp.cpp
)

add_library(bno086_utils
  src/imu/bno086/utils/Bno086CovarianceUtils.cpp
  src/imu/bno086/utils/Bno086FeatureSummary.cpp
  src/imu/bno086/utils/Bno086MathUtils.cpp
  src/imu/bno086/utils/Bno086ReportUtils.cpp
  src/imu/bno086/utils/Bno086TimingUtils.cpp
)

add_library(bno086_rotation_vector_decoder
  src/imu/bno086/core/Bno086RotationVectorDecoder.cpp
)
target_link_libraries(bno086_rotation_vector_decoder
  bno086_utils
)

add_library(bno086_diagnostics
  src/imu/bno086/diagnostics/Bno086DrainHealth.cpp
  src/imu/bno086/diagnostics/Bno086RateHealth.cpp
)
target_link_libraries(bno086_diagnostics
  bno086_drain_policy
  bno086_utils
)

add_library(bno086_ros_helpers
  src/imu/bno086/ros/Bno086MessageBuilder.cpp
  src/imu/bno086/ros/Bno086NodeParams.cpp
  src/imu/bno086/ros/Bno086Qos.cpp
)
target_link_libraries(bno086_ros_helpers
  bno086_gravity_utils
  bno086_utils
  ${geometry_msgs_TARGETS}
  ${oasis_msgs_TARGETS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

add_library(bno086_shtp
  src/imu/bno086/shtp/Bno086ShtpHeader.cpp
  src/imu/bno086/shtp/Bno086Transport.cpp
)

add_library(bno086_sh2
  src/imu/bno086/sh2/Bno086Shtp.cpp
)
target_link_libraries(bno086_sh2
  bno086_shtp
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_library(bno086_imu_driver_component SHARED
    src/imu/bno086/gpio/Bno086Gpio.cpp
    src/nodes/Bno086ImuNode.cpp
  )

  target_link_libraries(bno086_imu_driver_component PUBLIC
    bno086_diagnostics
    bno086_drain_policy
    bno086_gravity_utils
    bno086_orientation_covariance_policy
    bno086_rotation_vector_decoder
    bno086_ros_helpers
    bno086_sample_coherence
    bno086_sh2_timestamp
    bno086_sh2
    bno086_shtp
    bno086_utils
    ${geometry_msgs_TARGETS}
    ${oasis_msgs_TARGETS}
    rclcpp_components::component
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
  )

  rclcpp_components_register_node(
    bno086_imu_driver_component
    PLUGIN "OASIS::ROS::Bno086ImuNode"
    EXECUTABLE bno086_imu_driver_component_node
  )

  add_executable(bno086_imu_driver
    src/cli/bno086_imu_driver.cpp
  )

  target_link_libraries(bno086_imu_driver
    bno086_imu_driver_component
  )

  install(TARGETS bno086_imu_driver_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(TARGETS bno086_imu_driver DESTINATION lib/${PROJECT_NAME})
endif()

install(
  TARGETS
    bno086_diagnostics
    bno086_drain_policy
    bno086_gravity_utils
    bno086_imu_gravity_accel_history
    bno086_orientation_covariance_policy
    bno086_rotation_vector_decoder
    bno086_ros_helpers
    bno086_sample_coherence
    bno086_sh2
    bno086_sh2_timestamp
    bno086_shtp
    bno086_utils
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

#
# cec_server
#

if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND UDEV_FOUND)
  add_executable(cec_server
    src/cec/CecAdapter.cpp
    src/cec/CecServer.cpp
    src/cec/CecTranslator.cpp
    src/cec/CecUtils.cpp
    src/cli/cec_server.cpp
    src/nodes/CecServerNode.cpp
    src/udev/UdevScanner.cpp
    src/udev/UdevTranslator.cpp
    src/udev/UdevUtils.cpp
    src/utils/LogUtils.cpp
    src/utils/StringUtils.cpp
  )

  target_compile_definitions(cec_server PUBLIC
    ${CEC_DEFINITIONS}
    ${UDEV_DEFINITIONS}
  )

  target_include_directories(cec_server PUBLIC
    ${CEC_INCLUDE_DIRS}
    ${UDEV_INCLUDE_DIRS}
  )

  target_link_libraries(cec_server
    ${CEC_LIBRARIES}
    ${UDEV_LIBRARIES}
    ${oasis_msgs_TARGETS}
    rclcpp::rclcpp
    rcutils::rcutils
    ${std_msgs_TARGETS}
  )

  install(
    TARGETS
      cec_server
    DESTINATION
      lib/${PROJECT_NAME}
  )
endif()

#
# mmc5983ma_magnetometer_driver
#

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_executable(mmc5983ma_magnetometer_driver
    src/cli/mmc5983ma_magnetometer_driver.cpp
    src/magnetometer/CovarianceEstimator3D.cpp
    src/magnetometer/Mmc5983maDevice.cpp
    src/magnetometer/IMagnetometerPairSampler.h
    src/magnetometer/MagnetometerPairProcessor.cpp
    src/magnetometer/MagnetometerPairProcessor.h
    src/magnetometer/Mmc5983maPairSampler.cpp
    src/magnetometer/Mmc5983maPairSampler.h
    src/magnetometer/io/MagnetometerCalibrationFile.cpp
    src/nodes/Mmc5983maMagnetometerNode.cpp
  )

  target_link_libraries(mmc5983ma_magnetometer_driver
    i2cdevlib::i2cdevlib
    Eigen3::Eigen
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    yaml-cpp
  )

  install(
    TARGETS
      mmc5983ma_magnetometer_driver
    DESTINATION
      lib/${PROJECT_NAME}
  )

  #
  # mpu6050_imu_driver
  #

  add_executable(mpu6050_imu_driver
    src/cli/mpu6050_imu_driver.cpp
    src/imu/mpu6050/cal/AccelCalibrationSolver.cpp
    src/imu/mpu6050/cal/GyroBiasEstimator.cpp
    src/imu/mpu6050/io/ImuCalibrationFile.cpp
    src/imu/mpu6050/Mpu6050ImuProcessor.cpp
    src/imu/mpu6050/Mpu6050ImuTemperature.cpp
    src/imu/mpu6050/Mpu6050ImuUtils.cpp
    src/imu/mpu6050/StationaryDetector.cpp
    src/nodes/Mpu6050Node.cpp
  )

  target_link_libraries(mpu6050_imu_driver
    i2cdevlib::i2cdevlib
    Eigen3::Eigen
    ${geometry_msgs_TARGETS}
    ${oasis_msgs_TARGETS}
    rclcpp::rclcpp
    rcutils::rcutils
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    yaml-cpp
  )

  install(
    TARGETS
      mpu6050_imu_driver
    DESTINATION
      lib/${PROJECT_NAME}
  )
endif()

#
# ssd1305_display
#

add_library(ssd1305_display_core
  src/display/ssd1305/Ssd1305Device.cpp
  src/display/ssd1305/Ssd1305Framebuffer.cpp
)
target_include_directories(ssd1305_display_core
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

install(TARGETS ssd1305_display_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  target_sources(ssd1305_display_core PRIVATE
    src/display/ssd1305/Ssd1305Transport.cpp
  )

  add_library(ssd1305_display_component SHARED
    src/nodes/Ssd1305DisplayNode.cpp
  )
  target_link_libraries(ssd1305_display_component PUBLIC
    ssd1305_display_core
    ${oasis_msgs_TARGETS}
    rclcpp_components::component
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${std_srvs_TARGETS}
  )

  rclcpp_components_register_node(
    ssd1305_display_component
    PLUGIN "OASIS::ROS::Ssd1305DisplayNode"
    EXECUTABLE ssd1305_display_component_node
  )

  add_executable(ssd1305_display_node
    src/cli/ssd1305_display_node.cpp
  )
  target_link_libraries(ssd1305_display_node
    ssd1305_display_component
    rclcpp::rclcpp
  )

  install(
    TARGETS
      ssd1305_display_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )

  install(
    TARGETS
      ssd1305_display_node
    DESTINATION
      lib/${PROJECT_NAME}
  )
endif()

# Bounded local capture has no ROS graph or train dependency
add_library(spu_reader STATIC src/imu/spu/Reader.cpp src/imu/spu/Decode.cpp)
if(APPLE)
  target_sources(spu_reader PRIVATE src/imu/spu/Lease.cpp)
  target_link_libraries(spu_reader PUBLIC "-framework IOKit" "-framework CoreFoundation")
endif()
option(OASIS_MAC_SPU_EXPERIMENT "Build the standalone Mac14,9 interval experiment" OFF)
if(APPLE AND OASIS_MAC_SPU_EXPERIMENT)
  add_executable(spu_experiment src/nodes/SpuExperiment.cpp)
  target_link_libraries(spu_experiment PRIVATE spu_reader)
endif()
add_executable(spu_record src/nodes/SpuRecord.cpp)
target_link_libraries(spu_record PRIVATE spu_reader)
install(TARGETS spu_record DESTINATION lib/${PROJECT_NAME})

#
# zupt_detector
#

add_library(zupt_detector_core
  src/localization/ZuptDetector.cpp
)

add_library(laptop_core STATIC src/localization/Laptop.cpp src/localization/LaptopWindow.cpp)
target_link_libraries(laptop_core PUBLIC Eigen3::Eigen zupt_detector_core)
add_executable(mac_sensors src/nodes/MacSensors.cpp)
target_link_libraries(mac_sensors PRIVATE spu_reader laptop_core
  ${oasis_msgs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS} rclcpp::rclcpp)
if(HAVE_AVFOUNDATION_CAPTURE_SDK)
  find_package(apriltag REQUIRED)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc video calib3d)
  target_compile_definitions(mac_sensors PRIVATE OASIS_LAPTOP_VISION)
  target_sources(mac_sensors PRIVATE
    src/camera/desk/LaptopVision.cpp
    "${vision_root}/localization/camera.cpp"
    "${vision_root}/localization/tilt.cpp"
    "${vision_root}/localization/tag_fit.cpp"
    "${vision_root}/localization/mount.cpp"
    "${vision_root}/localization/region.cpp")
  target_link_libraries(mac_sensors PRIVATE desk_measurement apriltag::apriltag ${OpenCV_LIBRARIES})
endif()
install(FILES config/macbook_motion.yaml DESTINATION share/${PROJECT_NAME}/config)
add_executable(laptop_replay src/nodes/LaptopReplay.cpp)
target_link_libraries(laptop_replay PRIVATE laptop_core spu_reader)
install(TARGETS mac_sensors laptop_replay DESTINATION lib/${PROJECT_NAME})

add_library(zupt_detector_component SHARED
  src/nodes/ZuptDetectorNode.cpp
)
target_link_libraries(zupt_detector_component PUBLIC
  zupt_detector_core
  ${geometry_msgs_TARGETS}
  rclcpp_components::component
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

rclcpp_components_register_node(
  zupt_detector_component
  PLUGIN "OASIS::ROS::ZuptDetectorNode"
  EXECUTABLE zupt_detector_component_node
)

install(
  TARGETS
    zupt_detector_core
    zupt_detector_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

################################################################################
# Configuration files
################################################################################

install(
  DIRECTORY
    config/imu_info
  DESTINATION
    share/${PROJECT_NAME}/imu_info
)

install(
  DIRECTORY
    config/magnetometer_info
  DESTINATION
    share/${PROJECT_NAME}/magnetometer_info
)

################################################################################
# Testing
################################################################################

if(BUILD_TESTING)
  find_package(tf2_msgs REQUIRED)

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_cppcheck REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  ament_add_gtest(test_camera_nv12 test/camera/test_Nv12.cpp)
  target_link_libraries(test_camera_nv12 camera_nv12)
  ament_add_gtest(test_camera_publication test/camera/test_CameraPublication.cpp)
  target_link_libraries(test_camera_publication camera_publication)
  if(TARGET avfoundation_node)
    ament_add_gtest(test_desk_measurement test/camera/test_DeskMeasurement.cpp)
    target_link_libraries(test_desk_measurement desk_measurement)
    target_compile_definitions(test_desk_measurement PRIVATE
      DESK_TEST_SURVEY="${vision_root}/../config/train.yml.gz")
    ament_add_gtest(test_desk_publisher test/camera/test_DeskPublisher.cpp)
    target_link_libraries(test_desk_publisher avfoundation_node desk_measurement)
    target_compile_definitions(test_desk_publisher PRIVATE
      DESK_TEST_SURVEY="${vision_root}/../config/train.yml.gz")
    ament_add_gtest(test_avfoundation test/camera/test_AvFoundation.cpp)
    target_link_libraries(test_avfoundation avfoundation_node)
  endif()

  ament_add_gtest(test_i2c_mux_resolver
    test/power_meter/test_I2cMuxResolver.cpp
  )
  target_link_libraries(test_i2c_mux_resolver
    power_meter_core
  )

  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    ament_add_gtest(test_linux_i2c_device_probe
      test/power_meter/test_LinuxI2cDeviceProbe.cpp
    )
    target_link_libraries(test_linux_i2c_device_probe
      power_meter_core
    )
  endif()

  ament_add_gtest(test_acs37800_device
    test/power_meter/test_Acs37800Device.cpp
  )
  target_link_libraries(test_acs37800_device
    power_meter_core
  )

  ament_add_gtest(test_power_meter_core
    test/power_meter/test_PowerMeterCore.cpp
  )

  ament_add_gtest(test_sample_moving_average
    test/power_meter/test_SampleMovingAverage.cpp
  )
  target_link_libraries(test_sample_moving_average
    power_meter_core
  )
  target_link_libraries(test_power_meter_core
    power_meter_core
  )

  if(APPLE)
    # Exercise the ROS adapter on the Mac with injected transport only
    ament_add_gtest(test_acs37800_power_meter_node
      test/power_meter/test_Acs37800PowerMeterNode.cpp
      src/nodes/Acs37800PowerMeterNode.cpp
      src/power_meter/SignedStream.cpp
    )
    target_link_libraries(test_acs37800_power_meter_node
      power_meter_core
      ${oasis_msgs_TARGETS}
      rclcpp::rclcpp
      rclcpp_components::component
    )
  elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    ament_add_gtest(test_acs37800_power_meter_node
      test/power_meter/test_Acs37800PowerMeterNode.cpp
      test/power_meter/test_SignedStream.cpp
    )
    target_link_libraries(test_acs37800_power_meter_node
      acs37800_power_meter_component
      ${oasis_msgs_TARGETS}
      rclcpp::rclcpp
    )
  endif()

  ament_add_gtest(test_bno086_gravity_utils
    test/imu/bno086/test_Bno086GravityUtils.cpp
  )
  target_link_libraries(test_bno086_gravity_utils
    bno086_gravity_utils
  )

  ament_add_gtest(test_ahrs_math
    test/ahrs/test_AhrsMath.cpp
  )
  target_link_libraries(test_ahrs_math
    ahrs_core
    Eigen3::Eigen
  )

  ament_add_gtest(test_ahrs_node
    test/ahrs/test_AhrsNode.cpp
  )
  target_link_libraries(test_ahrs_node
    ahrs_component
    ahrs_core
    Eigen3::Eigen
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
  )

  ament_add_gtest(test_laptop test/localization/test_Laptop.cpp)
  target_link_libraries(test_laptop laptop_core spu_reader)
  ament_add_gtest(test_zupt_detector
    test/localization/test_ZuptDetector.cpp
  )
  target_link_libraries(test_zupt_detector
    zupt_detector_core
  )

  ament_add_gtest(test_zupt_detector_node
    test/localization/test_ZuptDetectorNode.cpp
  )
  target_link_libraries(test_zupt_detector_node
    zupt_detector_component
    ${geometry_msgs_TARGETS}
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
  )

  ament_add_gtest(test_bno086_orientation_covariance_policy
    test/imu/bno086/test_Bno086OrientationCovariancePolicy.cpp
  )
  target_link_libraries(test_bno086_orientation_covariance_policy
    bno086_orientation_covariance_policy
  )

  ament_add_gtest(test_bno086_drain_policy
    test/imu/bno086/test_Bno086DrainPolicy.cpp
  )
  target_link_libraries(test_bno086_drain_policy
    bno086_drain_policy
    bno086_sh2
    bno086_shtp
  )

  ament_add_gtest(test_bno086_drain_health
    test/imu/bno086/test_Bno086DrainHealth.cpp
  )
  target_link_libraries(test_bno086_drain_health
    bno086_diagnostics
    bno086_drain_policy
  )

  ament_add_gtest(test_bno086_imu_gravity_accel_history
    test/imu/bno086/test_Bno086ImuGravityAccelHistory.cpp
  )
  target_link_libraries(test_bno086_imu_gravity_accel_history
    bno086_imu_gravity_accel_history
  )

  ament_add_gtest(test_bno086_rate_health
    test/imu/bno086/test_Bno086RateHealth.cpp
  )
  target_link_libraries(test_bno086_rate_health
    bno086_diagnostics
    bno086_utils
  )

  ament_add_gtest(test_bno086_message_builder
    test/imu/bno086/test_Bno086MessageBuilder.cpp
  )

  ament_add_gtest(test_bno086_quaternion_path
    test/imu/bno086/test_Bno086QuaternionPath.cpp
  )
  target_link_libraries(test_bno086_quaternion_path
    bno086_rotation_vector_decoder
    bno086_ros_helpers
    bno086_sh2
    bno086_shtp
    Eigen3::Eigen
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
  )
  target_link_libraries(test_bno086_message_builder
    bno086_ros_helpers
    Eigen3::Eigen
    ${geometry_msgs_TARGETS}
    ${oasis_msgs_TARGETS}
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
  )

  ament_add_gtest(test_bno086_node_params
    test/imu/bno086/test_Bno086NodeParams.cpp
  )
  target_link_libraries(test_bno086_node_params
    bno086_ros_helpers
    rclcpp::rclcpp
  )

  ament_add_gtest(test_bno086_shtp
    test/imu/bno086/test_Bno086Shtp.cpp
  )
  target_link_libraries(test_bno086_shtp
    bno086_sh2
    bno086_shtp
  )

  ament_add_gtest(test_bno086_transport
    test/imu/bno086/test_Bno086Transport.cpp
  )
  target_link_libraries(test_bno086_transport
    bno086_shtp
  )

  ament_add_gtest(test_bno086_sample_coherence
    test/imu/bno086/test_Bno086SampleCoherence.cpp
  )
  target_link_libraries(test_bno086_sample_coherence
    bno086_sample_coherence
    bno086_sh2_timestamp
  )

  ament_add_gtest(test_bno086_sh2_timestamp
    test/imu/bno086/test_Bno086Sh2Timestamp.cpp
  )
  target_link_libraries(test_bno086_sh2_timestamp
    bno086_sh2_timestamp
  )

  ament_add_gtest(test_bno086_utils
    test/imu/bno086/test_Bno086Utils.cpp
  )
  target_link_libraries(test_bno086_utils
    bno086_utils
  )

  ament_add_gtest(test_ssd1305_framebuffer
    test/display/ssd1305/test_Ssd1305Framebuffer.cpp
  )
  target_link_libraries(test_ssd1305_framebuffer
    ssd1305_display_core
  )

  ament_add_gtest(test_ssd1305_device
    test/display/ssd1305/test_Ssd1305Device.cpp
  )
  target_link_libraries(test_ssd1305_device
    ssd1305_display_core
  )

  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    ament_add_gtest(test_ssd1305_display_node
      test/display/ssd1305/test_Ssd1305DisplayNode.cpp
    )
    target_link_libraries(test_ssd1305_display_node
      ssd1305_display_component
    )
  endif()

  # Match the repository C++ style and the perception package's lint suite
  ament_clang_format(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-format")
  ament_cppcheck(LANGUAGE c++ LIBRARIES googletest)
  ament_lint_cmake()
  ament_xmllint()
endif()

################################################################################
# Declare an ament Package
################################################################################

ament_package()
