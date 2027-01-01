################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

cmake_minimum_required(VERSION 3.10)
project(oasis_visualization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# CMP0074 NEW makes find_package honor <PackageName>_ROOT variables; OASIS's
# env_cv.sh sets OpenCV_ROOT to select the repository-managed OpenCV build
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

#
# Dependencies
#

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ffmpeg_image_transport_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(VIDEO REQUIRED IMPORTED_TARGET libavcodec libavutil)
find_package(tf2_msgs REQUIRED)
find_package(apriltag REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(oasis_msgs REQUIRED)
find_package(oasis_room_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Threads REQUIRED)

# One surveyed coordinate system for asynchronous tracking and projection
add_library(train_scene STATIC src/train/hallway_view.cpp src/train/tv.cpp src/train/scene.cpp src/train/messages.cpp src/train/tracker.cpp src/train/vision.cpp src/train/metric.cpp src/train/mount.cpp src/train/camera_epoch.cpp src/train/optical.cpp src/train/native_history.cpp src/train/smoother.cpp src/train/registration.cpp
  src/train/rail_geometry.cpp src/train/station_rails.cpp src/localization/station.cpp
  src/localization/camera.cpp src/localization/tilt.cpp src/localization/tag_fit.cpp
  src/localization/mount.cpp src/localization/region.cpp)
set_target_properties(train_scene PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(train_scene PUBLIC cxx_std_20)
target_include_directories(train_scene PUBLIC src)
target_link_libraries(train_scene PUBLIC
  ament_index_cpp::ament_index_cpp
  ${geometry_msgs_TARGETS}
  ${oasis_msgs_TARGETS}
  ${oasis_room_msgs_TARGETS}
  ${OpenCV_LIBRARIES}
  rclcpp::rclcpp
)
install(FILES config/motor01.json config/registered.yml.gz config/end.pgm config/side.pgm config/train.yml.gz DESTINATION share/${PROJECT_NAME}/config)
install(FILES models/Satellite-MacBookPro14-1.glb
  models/Desk-Mac14-9.glb models/Station-CM2.glb models/Falcon-CM3-Wide.glb
  models/Vizio-M501d-A2R.glb models/fredrik_desk.obj DESTINATION share/${PROJECT_NAME}/models)
install(FILES models/falcon/falcon.yml.gz models/falcon/Credits.txt
  models/falcon/CAreadme.txt models/falcon/CAlicense.txt models/falcon/CAlicense4.txt
  DESTINATION share/${PROJECT_NAME}/models/falcon)

find_package(assimp REQUIRED)
option(BUILD_FALCON_CONVERTER "Build the offline Falcon GLB converter" OFF)
if(BUILD_FALCON_CONVERTER)
  add_executable(convert_falcon src/train/convert_falcon.cpp)
  target_compile_features(convert_falcon PRIVATE cxx_std_20)
  target_link_libraries(convert_falcon PRIVATE assimp::assimp ${OpenCV_LIBRARIES})
endif()

add_executable(tv_location src/nodes/tv_location.cpp)
target_link_libraries(tv_location PRIVATE train_scene ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS})
install(TARGETS tv_location DESTINATION lib/${PROJECT_NAME})

# Numerical replay uses the serving solver and the same map covariance
add_library(oasis_tag_pose SHARED src/localization/tag_replay.cpp)
target_link_libraries(oasis_tag_pose PRIVATE train_scene)
install(TARGETS oasis_tag_pose LIBRARY DESTINATION lib)

find_package(ZLIB REQUIRED)
pkg_check_modules(ZSTD REQUIRED IMPORTED_TARGET libzstd)
add_library(metric_depth STATIC src/depth/metric.cpp)
set_target_properties(metric_depth PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(metric_depth PUBLIC cxx_std_20)
target_include_directories(metric_depth PUBLIC src)
target_link_libraries(metric_depth PUBLIC ZLIB::ZLIB PkgConfig::ZSTD)

# The native Kinect workers can be loaded and withdrawn independently
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(nlohmann_json REQUIRED)
target_sources(train_scene PRIVATE src/train/native_wire.cpp src/train/station_shadow.cpp
  src/train/station_diagnosis.cpp src/train/station_search.cpp src/train/station_track.cpp)
target_link_libraries(train_scene PRIVATE nlohmann_json::nlohmann_json OpenSSL::Crypto)
add_executable(station_localization src/nodes/station_localization.cpp)
target_link_libraries(station_localization PRIVATE train_scene nlohmann_json::nlohmann_json ${std_msgs_TARGETS})
install(TARGETS station_localization DESTINATION lib/${PROJECT_NAME})

add_library(hallway_measurement STATIC src/train/hallway_measurement.cpp src/train/hallway_wire.cpp)
set_target_properties(hallway_measurement PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(hallway_measurement PUBLIC train_scene nlohmann_json::nlohmann_json OpenSSL::Crypto)
add_library(hallway_native_component SHARED src/nodes/hallway_native.cpp)
target_link_libraries(hallway_native_component PRIVATE hallway_measurement
  rclcpp_components::component ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} Threads::Threads)
rclcpp_components_register_nodes(hallway_native_component "oasis_visualization::HallwayNative")
install(TARGETS hallway_native_component LIBRARY DESTINATION lib)

add_library(metric_publisher_component SHARED src/nodes/metric_publisher.cpp)
target_link_libraries(metric_publisher_component PRIVATE metric_depth
  rclcpp::rclcpp rclcpp_components::component ${sensor_msgs_TARGETS})
rclcpp_components_register_nodes(metric_publisher_component "oasis_visualization::MetricPublisher")
install(TARGETS metric_publisher_component LIBRARY DESTINATION lib)

add_library(satellite_measurement STATIC src/train/satellite.cpp src/train/boxcar_flow.cpp)
set_target_properties(satellite_measurement PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(satellite_measurement PUBLIC hallway_measurement)
add_executable(satellite_optical src/nodes/satellite_optical.cpp)
target_link_libraries(satellite_optical PRIVATE satellite_measurement
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})
add_executable(boxcar_flow src/nodes/boxcar_flow.cpp)
target_link_libraries(boxcar_flow PRIVATE satellite_measurement
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})
install(TARGETS satellite_optical boxcar_flow DESTINATION lib/${PROJECT_NAME})

add_library(train_tracker_component SHARED src/nodes/train_tracker.cpp
  src/nodes/optical_input.cpp src/nodes/native_feed.cpp src/train/decoder.cpp)
# A tracker-only retrofit can use the producer wire directly on hosts
# which still have the earlier oasis_msgs ABI loaded in the container.
option(OASIS_BOUNDED_SHADOW "Build the optional bounded ROS comparison input" ON)
if(OASIS_BOUNDED_SHADOW)
  target_sources(train_tracker_component PRIVATE src/nodes/native_shadow.cpp)
  target_compile_definitions(train_tracker_component PRIVATE OASIS_BOUNDED_SHADOW=1)
endif()
target_link_libraries(train_tracker_component PRIVATE
  satellite_measurement metric_depth rclcpp_components::component ${sensor_msgs_TARGETS} ${tf2_msgs_TARGETS}
  ${ffmpeg_image_transport_msgs_TARGETS} ${std_msgs_TARGETS} Threads::Threads PkgConfig::VIDEO)
rclcpp_components_register_node(train_tracker_component
  PLUGIN "oasis_visualization::TrainTracker" EXECUTABLE train_optical)
install(TARGETS train_tracker_component LIBRARY DESTINATION lib)

add_library(world_camera_component SHARED
  src/nodes/landmark_map.cpp
  src/nodes/tag_join.cpp
  src/nodes/world_camera.cpp
)
target_link_libraries(world_camera_component PRIVATE
  train_scene rclcpp_components::component ${apriltag_msgs_TARGETS} message_filters::message_filters
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS}
)
rclcpp_components_register_nodes(world_camera_component
  "oasis_visualization::LandmarkMap"
  "oasis_visualization::TagJoin"
  "oasis_visualization::WorldCamera"
)
install(TARGETS world_camera_component LIBRARY DESTINATION lib)

# Camera joins and T0 geometry shared by optical and neural maps
add_library(cone_inputs STATIC src/nodes/cone_camera.cpp src/cones/map.cpp)
set_target_properties(cone_inputs PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(cone_inputs PUBLIC train_scene ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} Threads::Threads)
add_library(cone_network STATIC src/nodes/neural_pipeline.cpp src/cones/neural.cpp src/cones/association.cpp
  src/cones/world.cpp src/world/packing.cpp)
set_target_properties(cone_network PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(cone_network PUBLIC cone_inputs)
add_executable(neural_cones src/nodes/neural_cones.cpp)
target_link_libraries(neural_cones PRIVATE cone_network)
install(TARGETS neural_cones DESTINATION lib/${PROJECT_NAME})
install(FILES models/cones/cones.txt models/cones/match.txt DESTINATION share/${PROJECT_NAME}/models/cones)

# Image-driven overlays for registered camera images
add_library(depth_pose_visualizer_component SHARED
  src/apriltag/tag_overlay.cpp
  src/nodes/depth_pose_renderer.cpp
  src/nodes/cone_pipeline.cpp
  src/cones/detector.cpp
  src/cones/render.cpp
  src/nodes/hallway_registration.cpp
  src/pose/pose_overlay.cpp
  src/train/bridge_model.cpp
  src/train/bridges.cpp
  src/train/camera_guide.cpp
  src/train/depth_mesh.cpp
  src/train/camera_model.cpp
  src/train/camera_layer.cpp
  src/train/desk_camera.cpp
  src/train/laptop.cpp
  src/train/guide_shadows.cpp
  src/train/hallway_gpu.cpp
  src/train/hallway_orbit.cpp
  src/train/tv_cabinet.cpp
  src/train/orbit_playback.cpp
  src/train/kinect.cpp
  src/train/hallway_tags.cpp
  src/train/tabletop.cpp
  src/train/overlay.cpp
  src/train/rails.cpp
)
# Optional on hosts with a GPU OpenCL runtime and C++ bindings
find_package(OpenCL QUIET)
find_path(OPENCL_HPP_INCLUDE_DIR CL/opencl.hpp HINTS ${OpenCL_INCLUDE_DIRS})
if(OpenCL_FOUND AND OPENCL_HPP_INCLUDE_DIR)
  set_property(SOURCE src/train/hallway_gpu.cpp APPEND PROPERTY COMPILE_DEFINITIONS OASIS_HALLWAY_OPENCL)
  target_include_directories(depth_pose_visualizer_component PRIVATE ${OPENCL_HPP_INCLUDE_DIR})
  target_link_libraries(depth_pose_visualizer_component PRIVATE OpenCL::OpenCL)
endif()
# Scalar splats store the column product before adding the row term.
# Keep that rounding in AVX2 too, or a fused operation can move a pixel.
set_property(SOURCE src/train/hallway_orbit.cpp APPEND PROPERTY COMPILE_OPTIONS
  "$<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-ffp-contract=off>")
target_compile_features(depth_pose_visualizer_component PRIVATE cxx_std_20)
target_include_directories(depth_pose_visualizer_component PRIVATE src)
target_link_libraries(depth_pose_visualizer_component PRIVATE
  nlohmann_json::nlohmann_json
  cone_network
  assimp::assimp
  apriltag::apriltag
  ${apriltag_msgs_TARGETS}
  image_transport::image_transport
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${oasis_msgs_TARGETS}
  ${oasis_room_msgs_TARGETS}
  ${OpenCV_LIBRARIES}
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  Threads::Threads
)
rclcpp_components_register_node(depth_pose_visualizer_component
  PLUGIN "oasis_visualization::DepthPoseRenderer"
  EXECUTABLE depth_pose_renderer_node
)
# Allow an independently supervised Station inset to reuse the decoded SD topic.
rclcpp_components_register_node(depth_pose_visualizer_component
  PLUGIN "oasis_visualization::ImageAnnotator"
  EXECUTABLE station_renderer_node
)
rclcpp_components_register_nodes(depth_pose_visualizer_component
  "oasis_visualization::HallwayRegistration"
)
install(TARGETS depth_pose_visualizer_component LIBRARY DESTINATION lib)

# cockpit renderer shared library
add_library(cockpit_renderer SHARED
  src/cockpit/cockpit_visualizer.cpp
)
target_include_directories(cockpit_renderer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/oasis_visualization>
  "$<BUILD_INTERFACE:${OpenCV_INCLUDE_DIRS}>"
)
target_link_libraries(cockpit_renderer PUBLIC ${OpenCV_LIBRARIES})

# cockpit ROS node shared library
add_library(cockpit_visualizer_node SHARED
  src/nodes/cockpit_visualizer_node.cpp
)
target_include_directories(cockpit_visualizer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/oasis_visualization>
)
target_link_libraries(cockpit_visualizer_node PUBLIC
  cockpit_renderer
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

# cockpit component and CLI
add_library(cockpit_visualizer_component SHARED
  src/components/cockpit_visualizer_component.cpp
)
target_link_libraries(cockpit_visualizer_component PUBLIC
  cockpit_visualizer_node
  rclcpp_components::component
)
rclcpp_components_register_nodes(cockpit_visualizer_component
  "OASIS::Visualization::CockpitVisualizerNode"
)
add_executable(cockpit_visualizer src/cli/cockpit_visualizer.cpp)
target_link_libraries(cockpit_visualizer PRIVATE cockpit_visualizer_node)

#
# OLED visualizer targets
#
# The dependency layers are rotation/renderer -> node -> component/CLI
#

# rotation_phase_warp shared library
add_library(rotation_phase_warp SHARED
  src/rotation/rotation_phase_warp.cpp
)
target_include_directories(rotation_phase_warp PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/oasis_visualization>
)

# oled_renderer shared library
add_library(oled_renderer SHARED
    src/oled/oled_visualizer.cpp
)
target_include_directories(oled_renderer PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include/oasis_visualization>
    "$<BUILD_INTERFACE:${OpenCV_INCLUDE_DIRS}>"
)
target_link_libraries(oled_renderer PUBLIC
  ${OpenCV_LIBRARIES}
)

# oled_visualizer_node shared library
add_library(oled_visualizer_node SHARED
  src/nodes/oled_visualizer_node.cpp
)
target_include_directories(oled_visualizer_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include/oasis_visualization>
)
target_link_libraries(oled_visualizer_node PUBLIC
  oled_renderer
  rclcpp::rclcpp
  rotation_phase_warp
  ${sensor_msgs_TARGETS}
)

# oled_visualizer_component shared library
add_library(oled_visualizer_component SHARED
  src/components/oled_visualizer_component.cpp
)
target_link_libraries(oled_visualizer_component PUBLIC
  oled_visualizer_node
  rclcpp_components::component
)
rclcpp_components_register_nodes(oled_visualizer_component
  "OASIS::Visualization::OledVisualizerNode"
)

# oled_visualizer executable
add_executable(oled_visualizer
    src/cli/oled_visualizer.cpp
)
target_link_libraries(oled_visualizer PRIVATE
    oled_visualizer_node
)

# E-stop renderer, GPIO output, ROS component and CLI
add_library(estop_renderer SHARED src/estop/estop_visualizer.cpp)
target_include_directories(estop_renderer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/oasis_visualization>
)

add_library(estop_led_output SHARED src/gpio/bcm_gpio_lines.cpp src/gpio/led_output.cpp)
target_include_directories(estop_led_output PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/oasis_visualization>
)
target_link_libraries(estop_led_output PRIVATE Threads::Threads)

add_library(estop_visualizer_node SHARED src/nodes/estop_visualizer_node.cpp)
target_link_libraries(estop_visualizer_node PUBLIC
  estop_renderer estop_led_output rclcpp::rclcpp ${std_msgs_TARGETS}
)
add_library(estop_visualizer_component SHARED src/components/estop_visualizer_component.cpp)
target_link_libraries(estop_visualizer_component PUBLIC
  estop_visualizer_node rclcpp_components::component
)
rclcpp_components_register_nodes(estop_visualizer_component
  "OASIS::Visualization::EstopVisualizerNode"
)
add_executable(estop_visualizer src/cli/estop_visualizer.cpp)
target_link_libraries(estop_visualizer PRIVATE estop_visualizer_node)

# Installation
install(
  TARGETS
    estop_renderer
    estop_led_output
    estop_visualizer
    estop_visualizer_component
    estop_visualizer_node
    cockpit_renderer
    cockpit_visualizer
    cockpit_visualizer_component
    cockpit_visualizer_node
    oled_renderer
    oled_visualizer
    oled_visualizer_component
    oled_visualizer_node
    rotation_phase_warp
  EXPORT oasis_visualizationTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(FILES src/estop/estop_visualizer.hpp
        DESTINATION include/oasis_visualization/estop)
install(FILES src/gpio/led_output.hpp
        DESTINATION include/oasis_visualization/gpio)
install(FILES src/nodes/estop_visualizer_node.hpp
        DESTINATION include/oasis_visualization/nodes)
install(FILES src/oled/oled_visualizer.hpp
        DESTINATION include/oasis_visualization/oled)
install(FILES src/cockpit/cockpit_visualizer.hpp
        DESTINATION include/oasis_visualization/cockpit)
install(FILES src/nodes/cockpit_visualizer_node.hpp
        DESTINATION include/oasis_visualization/nodes)
install(FILES src/nodes/oled_visualizer_node.hpp
        DESTINATION include/oasis_visualization/nodes)
install(FILES src/rotation/rotation_phase_warp.hpp
        DESTINATION include/oasis_visualization/rotation)

# Ament exports
ament_export_targets(oasis_visualizationTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(OpenCV
    rclcpp rclcpp_components
    sensor_msgs std_msgs
)

#
# Tests
#

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  if(BUILD_FALCON_CONVERTER)
    ament_add_gtest(test_falcon_asset test/train/test_falcon_asset.cpp)
    target_compile_features(test_falcon_asset PRIVATE cxx_std_20)
    target_include_directories(test_falcon_asset PRIVATE src)
    target_link_libraries(test_falcon_asset assimp::assimp ${OpenCV_LIBRARIES})
  endif()

  ament_add_gtest(test_station_shadow test/train/test_station_shadow.cpp)
  target_link_libraries(test_station_shadow train_scene nlohmann_json::nlohmann_json)

  ament_add_gtest(test_world_camera test/localization/test_camera.cpp)
  target_link_libraries(test_world_camera train_scene)

  ament_add_gtest(test_train_scene test/train/test_cone_world.cpp test/train/test_cones.cpp test/train/test_bridges.cpp test/train/test_depth_mesh.cpp
    test/train/test_raster_bands.cpp test/train/test_station_turn.cpp
    test/train/test_satellite_model.cpp
    test/train/test_laptop.cpp
    test/train/test_camera_layer.cpp test/train/test_falcon_model.cpp test/train/test_hallway_orbit.cpp test/train/test_kinect.cpp
    test/train/test_hallway_view.cpp
    test/train/test_orbit_playback.cpp
    test/train/test_train_scene.cpp test/train/test_optical.cpp test/train/test_relaxation.cpp
    test/train/test_route_motion.cpp
    test/train/test_metric.cpp test/train/test_tv.cpp test/train/test_tv_cabinet.cpp)
  if(TARGET test_train_scene)
    target_compile_definitions(test_train_scene PRIVATE CONE_MATCH_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/cones/match.txt" CONE_MODEL_PATH="${CMAKE_CURRENT_SOURCE_DIR}/models/cones/cones.txt")
    target_link_libraries(test_train_scene cone_network nlohmann_json::nlohmann_json depth_pose_visualizer_component ${apriltag_msgs_TARGETS})
  endif()

  ament_add_gtest(test_hallway_native test/train/test_hallway_native.cpp
    test/nodes/test_hallway_component.cpp
    ENV "ROS_AUTOMATIC_DISCOVERY_RANGE=OFF" "ROS_STATIC_PEERS=" "ROS_DOMAIN_ID=184")
  target_link_libraries(test_hallway_native hallway_measurement metric_depth
    rclcpp_components::component_manager ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

  ament_add_gtest(test_metric_depth test/depth/test_metric.cpp)
  target_link_libraries(test_metric_depth metric_depth)

  ament_add_gtest(test_boxcar_flow test/train/test_boxcar_flow.cpp)
  target_link_libraries(test_boxcar_flow satellite_measurement)
  ament_add_gtest(test_satellite test/train/test_satellite.cpp)
  target_link_libraries(test_satellite satellite_measurement)

  ament_add_gtest(test_train_tracker test/nodes/test_train_tracker.cpp
    ENV "ROS_AUTOMATIC_DISCOVERY_RANGE=OFF" "ROS_STATIC_PEERS=" "ROS_DOMAIN_ID=108")
  if(TARGET test_train_tracker)
    if(OASIS_BOUNDED_SHADOW)
      target_compile_definitions(test_train_tracker PRIVATE OASIS_BOUNDED_SHADOW=1)
    endif()
    target_link_libraries(test_train_tracker nlohmann_json::nlohmann_json)
    target_link_libraries(test_train_tracker train_scene metric_depth
      rclcpp_components::component_manager ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${tf2_msgs_TARGETS})
  endif()

  ament_add_gtest(test_depth_pose_renderer test/nodes/test_depth_pose_renderer.cpp)
  if(TARGET test_depth_pose_renderer)
    target_link_libraries(test_depth_pose_renderer
      train_scene
      ${apriltag_msgs_TARGETS}
      ${oasis_msgs_TARGETS}
      rclcpp::rclcpp
      rclcpp_components::component_manager
      ${sensor_msgs_TARGETS}
    )
  endif()

  ament_add_gtest(test_estop_visualizer test/estop/test_estop_visualizer.cpp)
  target_link_libraries(test_estop_visualizer estop_renderer)
  ament_add_gtest(test_led_output test/estop/test_led_output.cpp)
  target_link_libraries(test_led_output estop_led_output)

  ament_add_gtest(
    test_oled_visualizer
    test/oled/test_oled_visualizer.cpp
  )
  target_link_libraries(test_oled_visualizer oled_renderer)

  ament_add_gtest(
    test_cockpit_visualizer
    test/cockpit/test_cockpit_visualizer.cpp
  )
  target_link_libraries(test_cockpit_visualizer cockpit_renderer)

  ament_add_gtest(
    test_rotation_phase_warp
    test/rotation/test_rotation_phase_warp.cpp
  )
  target_link_libraries(test_rotation_phase_warp rotation_phase_warp)
endif()

#
# Scripts
#

install(
  PROGRAMS
    scripts/dismiss-osd.sh
  DESTINATION
    lib/${PROJECT_NAME}
)

#
# Configuration files
#

install(
  DIRECTORY
    config/systemd/
  DESTINATION
    share/${PROJECT_NAME}/systemd
)

#
# OLED graphics
#

install(
  DIRECTORY
    media/oled/
  DESTINATION
    share/${PROJECT_NAME}/media/oled
)

#
# Declare an ament Package
#

ament_package()
