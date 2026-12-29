/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/ros/DeskPublisher.hpp"
#include "localization/exposure.hpp"

#include <gtest/gtest.h>

using namespace OASIS;
namespace
{
class Blank final : public Camera::Frame
{
public:
  explicit Blank(int64_t ns) : Frame(ns, {1, 1, ns, 0, 0, 0, 0, ns}) {}
  Camera::Color GetColor() const override
  {
    return {false, "ITU_R_709_2", "ITU_R_709_2", "ITU_R_709_2", "TopLeft", ""};
  }
  int64_t ExposureNs() const override { return 12000000; }
  void Write(std::span<uint8_t> nv12,
             std::span<uint8_t> bgr,
             Camera::BgrConverter&,
             const Camera::Interpretation&) const override
  {
    EXPECT_TRUE(bgr.empty());
    std::fill(nv12.begin(), nv12.end(), 128);
  }
};
} // namespace

TEST(DeskPublisher, RegistrationAndMeasurementWithoutVideoOrCamera)
{
  using namespace std::chrono_literals;
  using String = ROS::DeskPublisher::String;
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>(
      "desk_test",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "/macbook/optical/desk:=/test/desk_out",
                                       "-r", "/oasis/desk/registration:=/test/desk_in"}));
  Camera::CaptureStats stats;
  {
    ROS::DeskPublisher tap(*node, DESK_TEST_SURVEY, stats);
    std::string payload;
    auto sub = node->create_subscription<String>("/test/desk_out", rclcpp::SensorDataQoS(),
                                                 [&](const String& m) { payload = m.data; });
    auto reg = node->create_publisher<String>("/test/desk_in", 5);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto wait = [&](auto ready)
    {
      const auto deadline = std::chrono::steady_clock::now() + 3s;
      while (!ready() && std::chrono::steady_clock::now() < deadline)
      {
        executor.spin_some();
        std::this_thread::sleep_for(1ms);
      }
      return ready();
    };
    ASSERT_TRUE(wait([&] { return reg->get_subscription_count() && sub->get_publisher_count(); }));
    ROS::DeskPublisher::Info info;
    info.header.frame_id = "desk_camera_optical_frame";
    info.width = 1920;
    info.height = 1080;
    info.distortion_model = "plumb_bob";
    info.k = {1367, 0, 959.5, 0, 1367, 539.5, 0, 0, 1};
    info.d.resize(5);
    auto t = node->now().nanoseconds();
    auto sample = std::make_shared<Blank>(t);
    std::weak_ptr<Blank> retained = sample;
    tap.Offer(std::move(sample), info);
    ASSERT_TRUE(wait([&] { return retained.expired(); }));
    LOCALIZATION::ExposureEstimate fix;
    fix.id = "desk";
    fix.movable = true;
    fix.state = "observed";
    fix.exposure = fix.support = fix.published = fix.generation = fix.revision = t;
    fix.landmarks = {"fixture"};
    fix.seen = 1;
    auto& pose = fix.camera.emplace();
    pose.pose = cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(0, 0, -3));
    pose.covariance = LOCALIZATION::Cov::eye() * .0001;
    String row;
    row.data = fix.Encode();
    reg->publish(row);
    ASSERT_TRUE(wait([&] { return !payload.empty(); }));
    EXPECT_NE(payload.find(R"("status":"missing")"), std::string::npos);
    EXPECT_NE(payload.find(R"("aperture_ns":12000000)"), std::string::npos);
    EXPECT_NE(payload.find(R"("exposure_ns":)" + std::to_string(t)), std::string::npos);
    EXPECT_LT(payload.size(), 65536u);
  }
  rclcpp::shutdown();
}
