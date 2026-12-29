/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "train/camera_epoch.hpp"
#include "train/decoder.hpp"
#include "train/messages.hpp"
#include "train/metric.hpp"
#include "train/registration_gate.hpp"
#include "train/vision.hpp"

#include <condition_variable>
#include <mutex>
#include <set>
#include <thread>

#include <ffmpeg_image_transport_msgs/msg/ffmpeg_packet.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace oasis_visualization
{
// Each feed has its own decoder, metadata rendezvous and vision worker.
// Callbacks only retain bounded references. All times are ROS ns.
class OpticalInput
{
  using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;
  using Info = sensor_msgs::msg::CameraInfo;
  using Packet = ffmpeg_image_transport_msgs::msg::FFMPEGPacket;
  using Image = sensor_msgs::msg::Image;
  using Depth = sensor_msgs::msg::CompressedImage;
  using Event = OASIS::TRAIN::OpticalEvent;
  struct Preview
  {
    Event event; // Current image, withheld until calibration is verified
    OASIS::TRAIN::Lens lens; // Intrinsics and held T0 registration used
    int64_t anchor; // Independent support exposure in ROS ns
  };
  struct Job
  {
    Event event;
    std::string frame;
    std::function<cv::Mat()> read;
    cv::Mat pixels;
    uint64_t generation{};
    bool attempted{};
    std::optional<Preview> preview;
    int64_t poseNs{};
    const char* waiting{"calibration-missing"};
  };

public:
  // A single ordered completion stream per camera keeps a preview
  // ahead of its exact replacement across concurrent drains
  struct Measurement
  {
    Event primary; // Production event, with the original exposure
    std::optional<Event> alternate; // Only for a second depth detector
  };
  OpticalInput(rclcpp::Node& node,
               const OASIS::TRAIN::Scene& scene,
               uint8_t source,
               const cv::Mat& reference,
               std::unique_ptr<OASIS::TRAIN::MetricSurvey> survey = {},
               bool fastFalcon = false,
               bool promoted = false,
               bool compare = false);
  ~OpticalInput();
  std::optional<OASIS::TRAIN::RegistrationGate::Snapshot> Registration(const std::string& row,
                                                                       int64_t received);
  void InvalidPose(int64_t ns);
  void Pose(Camera::ConstSharedPtr message, bool expectRegistration = false);
  std::deque<Measurement> Drain();
  void Clear();
  void Covered(int64_t ns);
  bool Registered(const Event& e, int64_t support, int64_t now);
  // Disabled between drains without subscribers
  std::deque<std::string> Diagnostics(bool enabled);

private:
  std::set<int64_t> m_covered;
  void Push(const std_msgs::msg::Header& header, std::function<cv::Mat()> read);
  void Run();
  void Note(std::string text);
  void Reject(const Event& event, const char* reason);
  bool m_trace{};
  std::deque<std::string> m_notes;
  void Cancel(int64_t ns);
  void Release(Job& job, const OASIS::TRAIN::Lens& calibration);
  bool Ready(Job& job, OASIS::TRAIN::Lens& lens);
  rclcpp::Node& m_node;
  const OASIS::TRAIN::Scene& m_scene;
  const uint8_t m_source;
  OASIS::TRAIN::Vision m_vision;
  OASIS::TRAIN::Decoder m_decoder;
  std::mutex m_mutex;
  std::condition_variable m_wake;
  bool m_stop{}, m_reset{};
  uint64_t m_generation{};
  int64_t m_last{};
  std::deque<Job> m_queue;
  std::map<int64_t, Job> m_pending;
  std::map<int64_t, Info::ConstSharedPtr> m_info;
  std::map<int64_t, Camera::ConstSharedPtr> m_pose;
  std::unique_ptr<OASIS::TRAIN::MetricSurvey> m_survey;
  std::optional<OASIS::TRAIN::CameraEpoch> m_epoch;
  OASIS::TRAIN::RegistrationGate m_registration;
  void Complete(Measurement measurement);
  const bool m_promoted, m_compare;
  std::deque<Measurement> m_complete;
  rclcpp::SubscriptionBase::SharedPtr m_video, m_cal;
  std::thread m_thread;
};
} // namespace oasis_visualization
