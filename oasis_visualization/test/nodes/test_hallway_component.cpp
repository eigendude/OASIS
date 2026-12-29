/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/hallway_wire.hpp"
#include "train/messages.hpp"

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <rclcpp_components/component_manager.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>

namespace
{
using namespace OASIS::TRAIN;
using namespace std::chrono_literals;
using Text = std_msgs::msg::String;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using PoseMsg = geometry_msgs::msg::PoseWithCovarianceStamped;
using Json = nlohmann::json;

class HallwayComponent : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(HallwayComponent, OriginalBgrWithoutEncodedReaders)
{
  rclcpp_components::ComponentManager manager;
  std::shared_ptr<rclcpp_components::NodeFactory> factory;
  for (const auto& r : manager.get_component_resources("oasis_visualization"))
    if (r.first == "oasis_visualization::HallwayNative")
      factory = manager.create_component_factory(r);
  ASSERT_TRUE(factory);
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  options.append_parameter_override("track_sha256", std::string(64, 'd'));
  const auto worker = std::static_pointer_cast<rclcpp::Node>(
      factory->create_node_instance(options).get_node_instance());
  auto node = std::make_shared<rclcpp::Node>("hallway_test", options);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(worker);
  executor.add_node(node);
  const auto image = node->create_publisher<Image>("/oasis/hallway/hd/image_color", 4);
  const auto info = node->create_publisher<Info>("/oasis/hallway/hd/camera_info", 4);
  const auto pose = node->create_publisher<PoseMsg>("/oasis/hallway/optical_pose", 4);
  const auto trace = node->create_publisher<Text>("/oasis/hallway/optical_registration",
                                                  rclcpp::QoS(4).best_effort().transient_local());
  std::vector<Json> results;
  auto reader = node->create_subscription<Text>("/nas/optical/hallway", rclcpp::SensorDataQoS(),
                                                [&](Text::ConstSharedPtr m)
                                                { results.push_back(Json::parse(m->data)); });
  const auto stamp = node->now();
  Scene scene(SurveyPath());
  PoseMsg p;
  p.header.frame_id = BASE_FRAME;
  p.header.stamp = stamp;
  p.pose = Distribution(scene.hallway.inv(), cv::Matx33d::eye() * 1e-6, .001);
  Info cal;
  cal.header.frame_id = "kinect2_rgb_optical_frame";
  cal.header.stamp = stamp;
  cal.width = 1920;
  cal.height = 1080;
  std::copy_n(scene.hallwayK.val, 9, cal.k.begin());
  cal.distortion_model = "plumb_bob";
  cal.d.resize(5);
  auto bgr = std::make_unique<Image>();
  bgr->header = cal.header;
  bgr->width = 1920;
  bgr->height = 1080;
  bgr->step = bgr->width * 3;
  bgr->encoding = "bgr8";
  bgr->data.resize(bgr->step * bgr->height);
  const auto ns = stamp.nanoseconds();
  Text msg;
  msg.data = Json{
      {"v", 1},
      {"valid_stamp", true},
      {"stamp_ns", ns},
      {"frame", cal.header.frame_id},
      {"callback", 1},
      {"previous_ns", 0},
      {"mount_state", 1},
      {"predicted", false},
      {"outcome", "published"},
      {"support_ns", ns},
      {"accepted", {1, 2}},
      {"callback_ns", ns},
      {"finished_ns",
       ns}}.dump();
  EXPECT_EQ(image->get_intra_process_subscription_count(), 1u);
  image->publish(std::move(bgr));
  info->publish(cal);
  pose->publish(p);
  trace->publish(msg);
  const auto end = std::chrono::steady_clock::now() + 2s;
  while (results.empty() && std::chrono::steady_clock::now() < end)
    executor.spin_once(10ms);
  ASSERT_EQ(results.size(), 1u);
  EXPECT_EQ(results[0]["exposure_ns"], ns);
  EXPECT_EQ(results[0]["registration"]["provenance"], "measured");
  EXPECT_EQ(results[0]["status"], "missing");
  EXPECT_EQ(results[0]["source_id"], 2);
  EXPECT_TRUE(results[0]["candidates"].empty());
}
} // namespace
