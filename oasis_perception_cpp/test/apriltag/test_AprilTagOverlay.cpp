/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "apriltag/AprilTagVisualizer.h"

#include <cv_bridge/cv_bridge.hpp>
#include <gtest/gtest.h>
#include <rclcpp/time.hpp>

namespace
{
using Array = apriltag_msgs::msg::AprilTagDetectionArray;
using Detection = apriltag_msgs::msg::AprilTagDetection;

std_msgs::msg::Header Header(int milliseconds)
{
  std_msgs::msg::Header header;
  header.frame_id = "camera";
  header.stamp = rclcpp::Time(milliseconds * 1000000LL);
  return header;
}

Detection Tag(int id, int x)
{
  Detection tag;
  tag.family = "tag36h11";
  tag.id = id;
  for (size_t i = 0; i < tag.corners.size(); ++i)
  {
    tag.corners[i].x = x + (i == 1 || i == 2 ? 12 : -12);
    tag.corners[i].y = 50 + (i < 2 ? -12 : 12);
  }
  return tag;
}

class AprilTagOverlayTest : public ::testing::Test
{
protected:
  void Observe(int ms, std::initializer_list<Detection> tags)
  {
    auto msg = std::make_shared<Array>();
    msg->header = Header(ms);
    msg->detections = tags;
    visualizer.ProcessDetections(msg);
  }

  cv::Mat Frame(int ms)
  {
    const cv_bridge::CvImage camera(Header(ms), "bgr8", cv::Mat::zeros(100, 300, CV_8UC3));
    return cv_bridge::toCvCopy(visualizer.ProcessImage(*camera.toImageMsg()))->image;
  }

  static bool Visible(const cv::Mat& image, int x)
  {
    return cv::norm(image(cv::Rect(x - 30, 20, 60, 60)), cv::NORM_INF) > 0;
  }

  OASIS::AprilTagVisualizer visualizer{rclcpp::get_logger("tag_test")};
};

TEST_F(AprilTagOverlayTest, HoldsEachTagAcrossPartialAndEmptyArraysThenExpiresIt)
{
  Frame(1000);
  Observe(1000, {Tag(1, 50), Tag(9, 150)});
  Observe(1200, {Tag(9, 150)});
  Observe(1300, {});
  const auto partial = Frame(1350);
  EXPECT_TRUE(Visible(partial, 50));
  EXPECT_TRUE(Visible(partial, 150));

  const auto expired = Frame(1550);
  EXPECT_FALSE(Visible(expired, 50));
  EXPECT_TRUE(Visible(expired, 150));
  EXPECT_FALSE(Visible(Frame(1701), 150));
}

TEST_F(AprilTagOverlayTest, UsesNewestObservationAtOrBeforeCameraFrame)
{
  Frame(1000);
  Observe(1000, {Tag(1, 50)});
  Observe(1200, {Tag(1, 250)});
  Observe(1100, {Tag(1, 150)});

  const auto earlier = Frame(1150);
  EXPECT_TRUE(Visible(earlier, 150));
  EXPECT_FALSE(Visible(earlier, 250));

  const auto current = Frame(1250);
  EXPECT_TRUE(Visible(current, 250));
  EXPECT_FALSE(Visible(current, 150));
}
} // namespace
