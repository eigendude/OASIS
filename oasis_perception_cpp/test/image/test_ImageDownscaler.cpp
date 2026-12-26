/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "image/ImageDownscaler.h"

#include <chrono>
#include <thread>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

namespace
{
using namespace std::chrono_literals;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Compressed = sensor_msgs::msg::CompressedImage;

class Downscaler : public testing::TestWithParam<bool>
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_P(Downscaler, ReconnectWithoutPrimingFrames)
{
  auto options = rclcpp::NodeOptions().use_intra_process_comms(GetParam());
  options.arguments(
      {"--ros-args", "-r", "scaled:=small/image", "-r", "small/camera_info:=small/calibration"});
  options.append_parameter_override(
      "small.image.enable_pub_plugins",
      std::vector<std::string>{"image_transport/raw", "image_transport/compressed"});
  auto node = std::make_shared<rclcpp::Node>("scaler", options);
  auto reader = std::make_shared<rclcpp::Node>(
      "reader", rclcpp::NodeOptions().use_intra_process_comms(GetParam()));
  OASIS::IMAGE::ImageDownscaler scale(node, "input/image", "scaled", "raw", 8, 6, {}, {});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(reader);
  auto wait = [&](auto ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    do
    {
      executor.spin_some();
      if (ready())
        return true;
      std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  };
  auto image = std::make_shared<Image>();
  image->header.frame_id = "lens";
  image->encoding = "bgr8";
  image->width = 16;
  image->height = 12;
  image->step = 48;
  auto info = std::make_shared<Info>();
  info->width = 16;
  info->height = 12;
  info->k[0] = 12;
  info->p[6] = 5;
  info->roi.width = 10;
  info->roi.height = 8;
  auto send = [&]
  {
    ++image->header.stamp.sec;
    info->header = image->header;
    scale.ReceiveImage(image, info);
  };
  for (int cycle = 0; cycle < 2; ++cycle)
  {
    image->data.clear();
    send();
    Info::ConstSharedPtr calibration;
    auto metadata = reader->create_subscription<Info>(
        "small/calibration", 1, [&](Info::ConstSharedPtr value) { calibration = value; });
    ASSERT_TRUE(wait([&] { return metadata->get_publisher_count() == 1; }));
    // A calibration-only reader must never access the empty pixel buffer
    send();
    ASSERT_TRUE(wait([&] { return calibration != nullptr; }));
    EXPECT_EQ(calibration->header, image->header);
    EXPECT_EQ(calibration->width, 8u);
    EXPECT_EQ(calibration->k[0], 6.);
    EXPECT_EQ(calibration->p[6], 2.5);
    EXPECT_EQ(calibration->roi.width, 5u);
    image->data.assign(image->step * image->height, 70 + cycle);
    Image::ConstSharedPtr frame;
    auto raw = reader->create_subscription<Image>("small/image", 1, [&](Image::ConstSharedPtr value)
                                                  { frame = value; });
    ASSERT_TRUE(wait([&] { return raw->get_publisher_count() == 1; }));
    send();
    ASSERT_TRUE(wait([&] { return frame && calibration->header == image->header; }));
    EXPECT_EQ(frame->header, image->header);
    EXPECT_EQ(frame->encoding, image->encoding);
    EXPECT_EQ(frame->data, std::vector<uint8_t>(8 * 6 * 3, 70 + cycle));
    raw.reset();
    metadata.reset();
    Compressed::ConstSharedPtr packet;
    auto jpeg = reader->create_subscription<Compressed>(
        "small/image/compressed", 1, [&](Compressed::ConstSharedPtr value) { packet = value; });
    ASSERT_TRUE(wait([&] { return jpeg->get_publisher_count() == 1; }));
    send();
    ASSERT_TRUE(wait([&] { return packet != nullptr; }));
    EXPECT_EQ(packet->header, image->header);
    EXPECT_FALSE(packet->data.empty());
    jpeg.reset();
    ASSERT_TRUE(wait([&] { return node->count_subscribers("small/image/compressed") == 0; }));
  }
}
INSTANTIATE_TEST_SUITE_P(Delivery, Downscaler, testing::Bool());
} // namespace
