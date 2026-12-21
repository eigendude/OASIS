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
#include <opencv2/imgproc.hpp>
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

TEST_F(AprilTagOverlayTest, PreservesThePrintedFrameAndDrawsOnlyThePayload)
{
  auto tag = Tag(0, 80);
  for (size_t i = 0; i < tag.corners.size(); ++i)
  {
    tag.corners[i].x = (i == 1 || i == 2) ? 120.25 : 40.25;
    tag.corners[i].y = i < 2 ? 120.25 : 40.25;
  }
  Observe(1000, {tag});
  cv::Mat camera(160, 160, CV_8UC3);
  cv::randu(camera, 10, 90);
  for (const int t : {1000, 1300})
  {
    auto frame = camera.clone();
    visualizer.RenderDetections(frame, Header(t));
    cv::Mat ring = cv::Mat::zeros(camera.size(), CV_8U);
    ring(cv::Rect(40, 40, 80, 80)).setTo(255);
    ring(cv::Rect(50, 50, 60, 60)).setTo(0);
    if (t > 1000)
      cv::dilate(ring, ring, cv::Mat());
    EXPECT_EQ(cv::norm(frame, camera, cv::NORM_INF, ring), 0.);
    EXPECT_EQ(frame.at<cv::Vec3b>(85, 38), cv::Vec3b(208, 224, 64));
    EXPECT_EQ(frame.at<cv::Vec3b>(55, 55), cv::Vec3b(255, 255, 255));
    EXPECT_EQ(frame.at<cv::Vec3b>(55, 75), cv::Vec3b(0, 0, 0));
  }
}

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
