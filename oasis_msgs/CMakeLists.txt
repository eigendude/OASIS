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
project(oasis_msgs)

#
# Dependencies
#

find_package(ament_cmake REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

ament_export_dependencies(rosidl_default_runtime)

#
# Message definitions
#

rosidl_generate_interfaces(
  ${PROJECT_NAME}
    msg/AprilTagDetectionReport.msg
    msg/AprilTagFrameReport.msg
    msg/AprilTagMap.msg
    msg/AprilTagMapEntry.msg
    msg/Accelerometer.msg
    msg/AhrsStatus.msg
    msg/AirQualityIndex.msg
    msg/AnalogButton.msg
    msg/AnalogReading.msg
    msg/AnalogReadings.msg
    msg/AnalogStick.msg
    msg/AVRConstants.msg
    msg/BoundingBox.msg
    msg/BoxcarEstimate.msg
    msg/CalibrationStatus.msg
    msg/LaptopState.msg
    msg/SpuReport.msg
    msg/CameraScene.msg
    msg/CameraTilt.msg
    msg/CheckerboardDetection.msg
    msg/CombinedPose.msg
    msg/CombinedPoseArray.msg
    msg/ConeFrame.msg
    msg/ConeLandmark.msg
    msg/ConeWorld.msg
    msg/ConeObservation.msg
    msg/ConductorState.msg
    msg/CPUFanSpeed.msg
    msg/DigitalButton.msg
    msg/DigitalReading.msg
    msg/DigitalWriteCommand.msg
    msg/DiskPartition.msg
    msg/EffectKind.msg
    msg/EffectMode.msg
    msg/EngineerState.msg
    msg/GasConcentration.msg
    msg/I2CDevice.msg
    msg/I2CDeviceType.msg
    msg/I2CImu.msg
    msg/ImuCalibration.msg
    msg/ImuVr.msg
    msg/LabState.msg
    msg/Landmark.msg
    msg/LeonardoState.msg
    msg/MCUMemory.msg
    msg/MCUString.msg
    msg/MediaItem.msg
    msg/MicrophoneFlac.msg
    msg/NetworkAddress.msg
    msg/NetworkInterface.msg
    msg/Nv12Metadata.msg
    msg/OpticalMeasurement.msg
    msg/OpticalPeak.msg
    msg/PeripheralConstants.msg
    msg/PeripheralInfo.msg
    msg/PeripheralInput.msg
    msg/PeripheralScan.msg
    msg/Plug.msg
    msg/PoseLandmarks.msg
    msg/PoseLandmarksArray.msg
    msg/PowerEvent.msg
    msg/PowerMeterV3.msg
    msg/PowerMode.msg
    msg/PWMWriteCommand.msg
    msg/RailUncertainty.msg
    msg/RGB.msg
    msg/SceneScore.msg
    msg/SerialDevice.msg
    msg/SerialDeviceScan.msg
    msg/ServoWriteCommand.msg
    msg/SystemTelemetry.msg
    msg/Throttle.msg
    msg/TrackJoint.msg
    msg/TrackSurvey.msg
    msg/NeuralCone.msg
    msg/NeuralConeArray.msg
    msg/TrafficCone.msg
    msg/TrafficConeArray.msg
    msg/UPSStatus.msg
    msg/UsbDevice.msg
    msg/Vibration.msg
    msg/Wheel.msg
    msg/Wifi.msg
    msg/WifiClient.msg
    msg/WifiInterface.msg
    msg/WifiRadio.msg
    srv/AnalogRead.srv
    srv/CaptureInput.srv
    srv/ConfigureEffect.srv
    srv/DigitalRead.srv
    srv/DigitalWrite.srv
    srv/GetMACAddress.srv
    srv/I2CBegin.srv
    srv/I2CEnd.srv
    srv/PowerControl.srv
    srv/PWMWrite.srv
    srv/ReportMCUMemory.srv
    srv/SceneAt.srv
    srv/ServoWrite.srv
    srv/SetAnalogMode.srv
    srv/SetDigitalMode.srv
    srv/SetDisplay.srv
    srv/SetDisplayContrast.srv
    srv/SetEffect.srv
    srv/SetPlug.srv
    srv/SetRGB.srv
    srv/SetSamplingInterval.srv
    srv/UPSCommand.srv
    srv/WoLCommand.srv
  DEPENDENCIES
    apriltag_msgs
    builtin_interfaces
    geometry_msgs
    nav_msgs
    sensor_msgs
    std_msgs
)

#
# Declare an ament Package
#

ament_package()
