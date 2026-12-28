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
project(oasis_perception_cpp)

#
# Build configuration
#

# Default to C++23
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 23)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Policy CMP0072: Prefer GLVND for OpenGL over legacy GL library
set(OpenGL_GL_PREFERENCE GLVND)

# Policy CMP0074: Ensure find_package honors *_ROOT hints so we pick up our
# custom OpenCV toolchain
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

# Policy CMP0144: Allow PCL's FindFLANN module to use FLANN_ROOT
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
  set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
endif()

# PCL still relies on CMake's FindBoost module, which CMP0167 removes in its
# NEW behavior. Keep compatibility until PCL switches to Boost's config package
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 OLD)
endif()

# Load OpenCV variables from the environment
if(DEFINED ENV{OpenCV_DIR})
  set(OpenCV_DIR $ENV{OpenCV_DIR} CACHE PATH "Path to OpenCVConfig.cmake")
endif()
if(DEFINED ENV{OpenCV_ROOT})
  set(OpenCV_ROOT $ENV{OpenCV_ROOT} CACHE PATH "Path to OpenCV installation")
endif()

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src)

#
# Dependencies
#

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(apriltag)
find_package(apriltag_msgs)
find_package(bgslibrary REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_geometry REQUIRED)
find_package(image_transport REQUIRED)
find_package(MediaPipe)
find_package(message_filters REQUIRED)
find_package(oasis_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS calib3d core imgcodecs imgproc video)
find_package(ORB_SLAM_OASIS)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

if(ORB_SLAM_OASIS_FOUND)
  find_package(DBoW2 REQUIRED)
  find_package(Eigen3 CONFIG REQUIRED)
  find_package(g2o REQUIRED)
  find_package(OpenGL REQUIRED)
  find_package(Pangolin REQUIRED)
  find_package(Sophus REQUIRED)
endif()

# Build definitions and include dirs for monocular SLAM
set(MONOCULAR_SLAM_DEFINITIONS
  HAVE_EIGEN
)
set(MONOCULAR_SLAM_INCLUDE_DIRS
  $<BUILD_INTERFACE:${OPENGL_INCLUDE_DIR}>
  ${EIGEN3_INCLUDE_DIRS}
  ${SOPHUS_INCLUDE_DIRS}
)
set(SLAM_RENDERING_SOURCES
  src/slam/CameraModel.cpp
  src/slam/MapViewRenderer.cpp
  src/slam/ViridisPaletteSampler.cpp
)

#
# apriltag_viz
#
if(apriltag_FOUND AND apriltag_msgs_FOUND)
  set(APRILTAG_VIZ_SOURCES
    src/apriltag/AprilTagGenerator.cpp
    src/apriltag/AprilTagVisualizer.cpp
    src/nodes/AprilTagVizNode.cpp
  )
  set(APRILTAG_VIZ_LIBRARIES
    apriltag::apriltag
    apriltag_msgs::apriltag_msgs__rosidl_typesupport_cpp
    cv_bridge::cv_bridge
    image_transport::image_transport
    ${OpenCV_LIBS}
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
  )

  add_executable(apriltag_viz
    ${APRILTAG_VIZ_SOURCES}
    src/cli/apriltag_viz_node.cpp
  )
  target_link_libraries(apriltag_viz PUBLIC
    ${APRILTAG_VIZ_LIBRARIES}
  )
  install(
    TARGETS
      apriltag_viz
    DESTINATION
      lib/${PROJECT_NAME}
  )

  add_library(apriltag_viz_component SHARED
    ${APRILTAG_VIZ_SOURCES}
    src/components/apriltag_viz_component.cpp
    src/ros/RosComponent.cpp
  )
  target_link_libraries(apriltag_viz_component PUBLIC
    ${APRILTAG_VIZ_LIBRARIES}
    rclcpp_components::component
  )
  install(
    TARGETS
      apriltag_viz_component
    DESTINATION
      lib
  )
  rclcpp_components_register_node(
    apriltag_viz_component
    PLUGIN "oasis_perception::AprilTagVizComponent"
    EXECUTABLE apriltag_viz_component_node
  )
endif()

#
# background_modeler
#

# Project files
set(BACKGROUND_MODELER_SOURCES
  src/background/BackgroundModelerABL.cpp
  src/nodes/BackgroundModelerNode.cpp
)
set(BACKGROUND_MODELER_LIBRARIES
  bgslibrary::bgslibrary
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# Node
add_executable(background_modeler
  ${BACKGROUND_MODELER_SOURCES}
  src/cli/background_modeler.cpp
)
target_link_libraries(background_modeler PUBLIC
  ${BACKGROUND_MODELER_LIBRARIES}
)
install(
  TARGETS
    background_modeler
  DESTINATION
    lib/${PROJECT_NAME}
)

# Component
add_library(background_modeler_component SHARED
  ${BACKGROUND_MODELER_SOURCES}
  src/components/background_modeler_component.cpp
  src/ros/RosComponent.cpp
)
target_link_libraries(background_modeler_component PUBLIC
  ${BACKGROUND_MODELER_LIBRARIES}
  rclcpp_components::component
)
install(
  TARGETS
    background_modeler_component
  DESTINATION
    lib
)
rclcpp_components_register_node(
  background_modeler_component
  PLUGIN "oasis_perception::BackgroundModelerComponent"
  EXECUTABLE background_modeler_component_node
)

#
# background_subtractor
#

# Project files
set(BACKGROUND_SUBTRACTOR_SOURCES
  src/background/BackgroundSubtractorASBL.cpp
  src/nodes/BackgroundSubtractorNode.cpp
)
set(BACKGROUND_SUBTRACTOR_LIBRARIES
  bgslibrary::bgslibrary
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# Node
add_executable(background_subtractor
  ${BACKGROUND_SUBTRACTOR_SOURCES}
  src/cli/background_subtractor.cpp
)
target_link_libraries(background_subtractor PUBLIC
  ${BACKGROUND_SUBTRACTOR_LIBRARIES}
)
install(
  TARGETS
    background_subtractor
  DESTINATION
    lib/${PROJECT_NAME}
)

# Component
add_library(background_subtractor_component SHARED
  ${BACKGROUND_SUBTRACTOR_SOURCES}
  src/components/background_subtractor_component.cpp
  src/ros/RosComponent.cpp
)
target_link_libraries(background_subtractor_component PUBLIC
  ${BACKGROUND_SUBTRACTOR_LIBRARIES}
  rclcpp_components::component
)
install(
  TARGETS
    background_subtractor_component
  DESTINATION
    lib
)
rclcpp_components_register_node(
  background_subtractor_component
  PLUGIN "oasis_perception::BackgroundSubtractorComponent"
  EXECUTABLE background_subtractor_component_node
)

#
# checkerboard_detector
#

# Project files
set(CHECKERBOARD_DETECTOR_SOURCES
  src/calibration/CheckerboardDetector.cpp
  src/nodes/CheckerboardDetectorNode.cpp
)
set(CHECKERBOARD_DETECTOR_LIBRARIES
  ${oasis_msgs_TARGETS}
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# Node
add_executable(checkerboard_detector
  ${CHECKERBOARD_DETECTOR_SOURCES}
  src/cli/checkerboard_detector.cpp
)
target_include_directories(checkerboard_detector PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(checkerboard_detector PUBLIC
  ${CHECKERBOARD_DETECTOR_LIBRARIES}
)
install(
  TARGETS
    checkerboard_detector
  DESTINATION
    lib/${PROJECT_NAME}
)

# Component
add_library(checkerboard_detector_component SHARED
  ${CHECKERBOARD_DETECTOR_SOURCES}
  src/components/checkerboard_detector_component.cpp
  src/ros/RosComponent.cpp
)
target_include_directories(checkerboard_detector_component PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(checkerboard_detector_component PUBLIC
  ${CHECKERBOARD_DETECTOR_LIBRARIES}
  rclcpp_components::component
)
install(
  TARGETS
    checkerboard_detector_component
  DESTINATION
    lib
)
rclcpp_components_register_node(
  checkerboard_detector_component
  PLUGIN "oasis_perception::CheckerboardDetectorComponent"
  EXECUTABLE checkerboard_detector_component_node
)

#
# image_downscaler
#

# Project files
set(IMAGE_DOWNSCALER_SOURCES
  src/image/ImageDownscaler.cpp
  src/nodes/ImageDownscalerNode.cpp
)
set(IMAGE_DOWNSCALER_LIBRARIES
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

# Node
add_executable(image_downscaler
  ${IMAGE_DOWNSCALER_SOURCES}
  src/cli/image_downscaler.cpp
)
target_link_libraries(image_downscaler PUBLIC
  ${IMAGE_DOWNSCALER_LIBRARIES}
)
install(
  TARGETS
    image_downscaler
  DESTINATION
    lib/${PROJECT_NAME}
)

# Component
add_library(image_downscaler_component SHARED
  ${IMAGE_DOWNSCALER_SOURCES}
  src/components/image_downscaler_component.cpp
  src/ros/RosComponent.cpp
)
target_link_libraries(image_downscaler_component PUBLIC
  ${IMAGE_DOWNSCALER_LIBRARIES}
  rclcpp_components::component
)
install(
  TARGETS
    image_downscaler_component
  DESTINATION
    lib
)
rclcpp_components_register_node(
  image_downscaler_component
  PLUGIN "oasis_perception::ImageDownscalerComponent"
  EXECUTABLE image_downscaler_component_node
)

#
# SLAM resolution relay
#

add_library(slam_resolution_relay_component SHARED
  src/components/slam_resolution_relay_component.cpp
)
target_link_libraries(slam_resolution_relay_component PRIVATE
  ${geometry_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
)
install(TARGETS slam_resolution_relay_component DESTINATION lib)
rclcpp_components_register_nodes(
  slam_resolution_relay_component
  "oasis_perception::SlamResolutionRelayComponent"
)

#
# Rectified display projections and remote camera previews
#

add_library(image_rectifier SHARED
  src/image/Rectification.cpp
  src/nodes/ImageRectifier.cpp
)
target_link_libraries(image_rectifier PRIVATE
  cv_bridge::cv_bridge
  image_geometry::image_geometry
  image_transport::image_transport
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
)
install(TARGETS image_rectifier DESTINATION lib)
rclcpp_components_register_node(
  image_rectifier
  PLUGIN "oasis_perception::ImageRectifier"
  EXECUTABLE image_rectifier_node
)

add_library(image_preview_publisher SHARED
  src/image/ImagePreview.cpp
  src/nodes/ImagePreviewPublisher.cpp
)
target_link_libraries(image_preview_publisher PRIVATE
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
)
install(TARGETS image_preview_publisher DESTINATION lib)
rclcpp_components_register_node(
  image_preview_publisher
  PLUGIN "oasis_perception::ImagePreviewPublisher"
  EXECUTABLE image_preview_publisher_node
)

#
# map_viz
#

if(ORB_SLAM_OASIS_FOUND)
  # Project files
  set(MAP_VIZ_SOURCES
    ${SLAM_RENDERING_SOURCES}
    src/apriltag/AprilTagGenerator.cpp
    src/apriltag/AprilTagVisualizer.cpp
    src/nodes/MapVizNode.cpp
  )
  set(MAP_VIZ_LIBRARIES
    ${oasis_msgs_TARGETS}
    apriltag::apriltag
    apriltag_msgs::apriltag_msgs__rosidl_typesupport_cpp
    cv_bridge::cv_bridge
    DBoW2::DBoW2
    Eigen3::Eigen
    g2o::g2o
    image_transport::image_transport
    message_filters::message_filters
    ${OpenCV_LIBS}
    ORB_SLAM_OASIS::ORB_SLAM_OASIS
    ${Pangolin_LIBRARIES}
    rclcpp::rclcpp
    ${geometry_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  )

  # Node
  add_executable(map_viz
    ${MAP_VIZ_SOURCES}
    src/cli/map_viz_node.cpp
  )
  target_compile_definitions(map_viz PUBLIC
    ${MONOCULAR_SLAM_DEFINITIONS}
  )
  target_include_directories(map_viz PUBLIC
    ${MONOCULAR_SLAM_INCLUDE_DIRS}
  )
  target_link_libraries(map_viz PUBLIC
    ${MAP_VIZ_LIBRARIES}
  )
  install(
    TARGETS
      map_viz
    DESTINATION
      lib/${PROJECT_NAME}
  )

  # Component
  add_library(map_viz_component SHARED
    ${MAP_VIZ_SOURCES}
    src/components/map_viz_component.cpp
    src/ros/RosComponent.cpp
  )
  target_compile_definitions(map_viz_component PUBLIC
    ${MONOCULAR_SLAM_DEFINITIONS}
  )
  target_include_directories(map_viz_component PUBLIC
    ${MONOCULAR_SLAM_INCLUDE_DIRS}
  )
  target_link_libraries(map_viz_component PUBLIC
    ${MAP_VIZ_LIBRARIES}
    rclcpp_components::component
  )
  install(
    TARGETS
      map_viz_component
    DESTINATION
      lib
  )
  rclcpp_components_register_node(
    map_viz_component
    PLUGIN "oasis_perception::MapVizComponent"
    EXECUTABLE map_viz_component_node
  )
endif()

#
# mesh_viewer
#

if(NOT "$ENV{OASIS_ENABLE_PCL}" STREQUAL "OFF")
  find_package(PCL REQUIRED COMPONENTS common features filters io search surface)
  find_package(pcl_conversions REQUIRED)

  # Project files
  set(MESH_VIEWER_SOURCES
    src/nodes/MeshViewerNode.cpp
    src/pointcloud/MeshRenderer.cpp
  )
  set(MESH_VIEWER_LIBRARIES
    cv_bridge::cv_bridge
    image_transport::image_transport
    ${OpenCV_LIBS}
    pcl_common
    pcl_conversions::pcl_conversions
    pcl_features
    pcl_filters
    pcl_search
    pcl_surface
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
  )

  # Node
  add_executable(mesh_viewer
    ${MESH_VIEWER_SOURCES}
    src/cli/mesh_viewer_node.cpp
  )
  target_link_libraries(mesh_viewer PUBLIC
    ${MESH_VIEWER_LIBRARIES}
  )
  install(
    TARGETS
      mesh_viewer
    DESTINATION
      lib/${PROJECT_NAME}
  )

  # Component
  add_library(mesh_viewer_component SHARED
    ${MESH_VIEWER_SOURCES}
    src/components/mesh_viewer_component.cpp
    src/ros/RosComponent.cpp
  )
  target_link_libraries(mesh_viewer_component PUBLIC
    ${MESH_VIEWER_LIBRARIES}
    rclcpp_components::component
  )
  install(
    TARGETS
      mesh_viewer_component
    DESTINATION
      lib
  )
  rclcpp_components_register_node(
    mesh_viewer_component
    PLUGIN "oasis_perception::MeshViewerComponent"
    EXECUTABLE mesh_viewer_component_node
  )
endif()

#
# monocular_slam
#

if(ORB_SLAM_OASIS_FOUND)
  # Project files
  set(MONOCULAR_SLAM_SOURCES
    ${SLAM_RENDERING_SOURCES}
    src/nodes/MonocularSlamNode.cpp
    src/ros/RosUtils.cpp
    src/slam/MonocularSlamBase.cpp
    src/slam/MonocularSlam.cpp
  )
  set(MONOCULAR_SLAM_LIBRARIES
    ament_index_cpp::ament_index_cpp
    cv_bridge::cv_bridge
    DBoW2::DBoW2
    Eigen3::Eigen
    g2o::g2o
    image_transport::image_transport
    ${OPENGL_LIBRARIES}
    ORB_SLAM_OASIS::ORB_SLAM_OASIS
    ${Pangolin_LIBRARIES}
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
  )

  # Node
  add_executable(monocular_slam
    ${MONOCULAR_SLAM_SOURCES}
    src/cli/monocular_slam_node.cpp
  )
  target_compile_definitions(monocular_slam PUBLIC
    ${MONOCULAR_SLAM_DEFINITIONS}
  )
  target_include_directories(monocular_slam PUBLIC
    ${MONOCULAR_SLAM_INCLUDE_DIRS}
  )
  target_link_libraries(monocular_slam PUBLIC
    ${MONOCULAR_SLAM_LIBRARIES}
  )
  install(
    TARGETS
      monocular_slam
    DESTINATION
      lib/${PROJECT_NAME}
  )

  # Component
  add_library(monocular_slam_component SHARED
    ${MONOCULAR_SLAM_SOURCES}
    src/components/monocular_slam_component.cpp
    src/ros/RosComponent.cpp
  )
  target_compile_definitions(monocular_slam_component PUBLIC
    ${MONOCULAR_SLAM_DEFINITIONS}
  )
  target_include_directories(monocular_slam_component PUBLIC
    ${MONOCULAR_SLAM_INCLUDE_DIRS}
  )
  target_link_libraries(monocular_slam_component PUBLIC
    ${MONOCULAR_SLAM_LIBRARIES}
    rclcpp_components::component
  )
  install(
    TARGETS
      monocular_slam_component
    DESTINATION
      lib
  )
  rclcpp_components_register_node(
    monocular_slam_component
    PLUGIN "oasis_perception::MonocularSlamComponent"
    EXECUTABLE monocular_slam_component_node
  )
endif()

#
# monocular_inertial_slam
#

if(ORB_SLAM_OASIS_FOUND)
  # Project files
  set(MONOCULAR_INERTIAL_SLAM_SOURCES
    ${SLAM_RENDERING_SOURCES}
    src/nodes/MonocularInertialSlamNode.cpp
    src/ros/RosUtils.cpp
    src/slam/MonocularSlamBase.cpp
    src/slam/MonocularInertialSlam.cpp
  )
  set(MONOCULAR_INERTIAL_SLAM_DEFINITIONS
    ${MONOCULAR_SLAM_DEFINITIONS}
  )
  set(MONOCULAR_INERTIAL_SLAM_INCLUDE_DIRS
    ${MONOCULAR_SLAM_INCLUDE_DIRS}
  )
  set(MONOCULAR_INERTIAL_SLAM_LIBRARIES
    ${MONOCULAR_SLAM_LIBRARIES}
    ${geometry_msgs_TARGETS}
    ${oasis_msgs_TARGETS}
  )

  # Node
  add_executable(monocular_inertial_slam
    ${MONOCULAR_INERTIAL_SLAM_SOURCES}
    src/cli/monocular_inertial_slam_node.cpp
  )
  target_compile_definitions(monocular_inertial_slam PUBLIC
    ${MONOCULAR_INERTIAL_SLAM_DEFINITIONS}
  )
  target_include_directories(monocular_inertial_slam PUBLIC
    ${MONOCULAR_INERTIAL_SLAM_INCLUDE_DIRS}
  )
  target_link_libraries(monocular_inertial_slam
    ${MONOCULAR_INERTIAL_SLAM_LIBRARIES}
  )
  install(
    TARGETS
      monocular_inertial_slam
    DESTINATION
      lib/${PROJECT_NAME}
  )

  # Component
  add_library(monocular_inertial_slam_component SHARED
    ${MONOCULAR_INERTIAL_SLAM_SOURCES}
    src/components/monocular_inertial_slam_component.cpp
    src/ros/RosComponent.cpp
  )
  target_compile_definitions(monocular_inertial_slam_component PUBLIC
    ${MONOCULAR_INERTIAL_SLAM_DEFINITIONS}
  )
  target_include_directories(monocular_inertial_slam_component PUBLIC
    ${MONOCULAR_INERTIAL_SLAM_INCLUDE_DIRS}
  )
  target_link_libraries(monocular_inertial_slam_component PUBLIC
    ${MONOCULAR_INERTIAL_SLAM_LIBRARIES}
    rclcpp_components::component
  )
  install(
    TARGETS
      monocular_inertial_slam_component
    DESTINATION
      lib
  )
  rclcpp_components_register_node(
    monocular_inertial_slam_component
    PLUGIN "oasis_perception::MonocularInertialSlamComponent"
    EXECUTABLE monocular_inertial_slam_component_node
  )
endif()

#
# multi_modeler
#

# Project files
set(MULTI_MODELER_SOURCES
  src/background/MultiModeler.cpp
  src/nodes/MultiModelerNode.cpp
)
set(MULTI_MODELER_LIBRARIES
  bgslibrary::bgslibrary
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# Node
add_executable(multi_modeler
  ${MULTI_MODELER_SOURCES}
  src/cli/multi_modeler.cpp
)
target_link_libraries(multi_modeler PUBLIC
  ${MULTI_MODELER_LIBRARIES}
)
install(
  TARGETS
    multi_modeler
  DESTINATION
    lib/${PROJECT_NAME}
)

# Component
add_library(multi_modeler_component SHARED
  ${MULTI_MODELER_SOURCES}
  src/components/multi_modeler_component.cpp
  src/ros/RosComponent.cpp
)
target_link_libraries(multi_modeler_component PUBLIC
  ${MULTI_MODELER_LIBRARIES}
  rclcpp_components::component
)
install(
  TARGETS
    multi_modeler_component
  DESTINATION
    lib
)
rclcpp_components_register_node(
  multi_modeler_component
  PLUGIN "oasis_perception::MultiModelerComponent"
  EXECUTABLE multi_modeler_component_node
)

#
# optical_flow
#

# Project files
set(OPTICAL_FLOW_SOURCES
  src/gapi/ImageProc.cpp
  src/gapi/Scene.cpp
  src/gapi/Video.cpp
  src/image/SceneUtils.cpp
  src/kernels/cpu/CPUImageProc.cpp
  src/kernels/cpu/CPUScene.cpp
  src/kernels/cpu/CPUVideo.cpp
  src/nodes/OpticalFlowNode.cpp
  src/utils/MathUtils.cpp
  src/video/OpticalFlow.cpp
  src/video/VisionGraph.cpp
)
set(OPTICAL_FLOW_INCLUDE_DIRS
  ${OpenCV_INCLUDE_DIRS}
)
set(OPTICAL_FLOW_LIBRARIES
  cv_bridge::cv_bridge
  image_transport::image_transport
  ${OpenCV_LIBS}
  rclcpp::rclcpp
  ${oasis_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
)

# Node
add_executable(optical_flow
  ${OPTICAL_FLOW_SOURCES}
  src/cli/optical_flow_node.cpp
)
target_include_directories(optical_flow PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(optical_flow PUBLIC
  ${OPTICAL_FLOW_LIBRARIES}
)
install(
  TARGETS
    optical_flow
  DESTINATION
    lib/${PROJECT_NAME}
)

# Component
add_library(optical_flow_component SHARED
  ${OPTICAL_FLOW_SOURCES}
  src/components/optical_flow_component.cpp
  src/ros/RosComponent.cpp
)
target_include_directories(optical_flow_component PUBLIC
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(optical_flow_component PUBLIC
  ${OPTICAL_FLOW_LIBRARIES}
  rclcpp_components::component
)
install(
  TARGETS
    optical_flow_component
  DESTINATION
    lib
)
rclcpp_components_register_node(
  optical_flow_component
  PLUGIN "oasis_perception::OpticalFlowComponent"
  EXECUTABLE optical_flow_component_node
)

#
# pose_landmarker
#

# Check if the target MediaPipe::MediaPipe is available
if(TARGET MediaPipe::MediaPipe)
  # Project files
  set(POSE_LANDMARKER_SOURCES
    src/nodes/PoseLandmarkerNode.cpp
    src/pose/PoseLandmarker.cpp
  )
  set(POSE_LANDMARKER_INCLUDE_DIRS
    ${OpenCV_INCLUDE_DIRS}
  )
  set(POSE_LANDMARKER_LIBRARIES
    ament_index_cpp::ament_index_cpp
    cv_bridge::cv_bridge
    MediaPipe::MediaPipe
    ${oasis_msgs_TARGETS}
    ${OpenCV_LIBRARIES}
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
  )

  # Node
  add_executable(pose_landmarker
    ${POSE_LANDMARKER_SOURCES}
    src/cli/pose_landmarker_node.cpp
  )
  target_include_directories(pose_landmarker PUBLIC
    ${POSE_LANDMARKER_INCLUDE_DIRS}
  )
  target_link_libraries(pose_landmarker PUBLIC
    ${POSE_LANDMARKER_LIBRARIES}
  )
  install(
    TARGETS
      pose_landmarker
    DESTINATION
      lib/${PROJECT_NAME}
  )

  # Component
  add_library(pose_landmarker_component SHARED
    ${POSE_LANDMARKER_SOURCES}
    src/components/pose_landmarker_component.cpp
    src/ros/RosComponent.cpp
  )
  target_include_directories(pose_landmarker_component PUBLIC
    ${POSE_LANDMARKER_INCLUDE_DIRS}
  )
  target_link_libraries(pose_landmarker_component PUBLIC
    ${POSE_LANDMARKER_LIBRARIES}
    rclcpp_components::component
  )
  set_property(TARGET pose_landmarker pose_landmarker_component APPEND
    PROPERTY INSTALL_RPATH "${MediaPipe_LIBRARY_DIR}"
  )
  if(APPLE)
    # LiteRT opens the Metal plugin by name using the ROS library search path
    install(FILES "${MediaPipe_LIBRARY_DIR}/libLiteRtMetalAccelerator.dylib"
      DESTINATION lib OPTIONAL
    )
  elseif(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    install(FILES "${MediaPipe_LIBRARY_DIR}/libLiteRtWebGpuAccelerator.so"
      DESTINATION lib OPTIONAL
    )
  endif()
  install(
    TARGETS
      pose_landmarker_component
    DESTINATION
      lib
  )
  rclcpp_components_register_node(
    pose_landmarker_component
    PLUGIN "oasis_perception::PoseLandmarkerComponent"
    EXECUTABLE pose_landmarker_component_node
  )
endif()

#
# Configuration files
#

install(
  DIRECTORY
    config
  DESTINATION
    share/${PROJECT_NAME}
)

#
# Testing
#

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_clang_format REQUIRED)
  find_package(ament_cmake_cppcheck REQUIRED)
  find_package(ament_cmake_flake8 REQUIRED)
  find_package(ament_cmake_lint_cmake REQUIRED)
  find_package(ament_cmake_pep257 REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)

  if(TARGET apriltag_viz_component)
    ament_add_gtest(test_AprilTagOverlay test/apriltag/test_AprilTagOverlay.cpp)
    if(TARGET test_AprilTagOverlay)
      target_link_libraries(test_AprilTagOverlay apriltag_viz_component)
    endif()
  endif()

  ament_add_gtest(test_ConePlan test/image/test_ConePlan.cpp)
  if(TARGET test_ConePlan)
    target_link_libraries(test_ConePlan ${OpenCV_LIBS})
  endif()

  ament_add_gtest(test_ImageDownscaler
    test/image/test_ImageDownscaler.cpp
    src/image/ImageDownscaler.cpp
  )
  if(TARGET test_ImageDownscaler)
    target_link_libraries(test_ImageDownscaler ${IMAGE_DOWNSCALER_LIBRARIES})
  endif()

  ament_add_gtest(test_Rectification
    test/image/test_Rectification.cpp
    src/image/Rectification.cpp
  )
  if(TARGET test_Rectification)
    target_link_libraries(test_Rectification ${OpenCV_LIBS})
  endif()

  ament_add_gtest(test_CheckerboardDetector
    test/calibration/test_CheckerboardDetector.cpp
    src/calibration/CheckerboardDetector.cpp
  )
  if(TARGET test_CheckerboardDetector)
    target_include_directories(test_CheckerboardDetector PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    target_link_libraries(test_CheckerboardDetector
      ${OpenCV_LIBS}
    )
  endif()

  ament_add_gtest(test_CheckerboardDetectorNode
    test/nodes/test_CheckerboardDetectorNode.cpp
    ${CHECKERBOARD_DETECTOR_SOURCES}
  )
  if(TARGET test_CheckerboardDetectorNode)
    target_include_directories(test_CheckerboardDetectorNode PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    target_link_libraries(test_CheckerboardDetectorNode
      ${CHECKERBOARD_DETECTOR_LIBRARIES}
    )
  endif()

  # Use the same C++ and Python style rules as the repository checks
  ament_clang_format(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../.clang-format")
  ament_cppcheck()
  ament_flake8(CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/../tox.ini")
  # Find modules and their standard arguments must match package name case
  ament_lint_cmake(--filters=-convention/filename,-package/stdargs)
  ament_pep257()
  ament_xmllint()
endif()

#
# Declare an ament Package
#

ament_package()
