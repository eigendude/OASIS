/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "calibration/CheckerboardDetector.h"
#include "nodes/CheckerboardDetectorNode.h"

#include <functional>
#include <memory>
#include <utility>
#include <vector>

#include <cv_bridge/cv_bridge.hpp>
#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace OASIS
{
class CheckerboardDetectorNodeTestAccess
{
public:
  template<typename Callback>
  static void SetDetectionCallback(CheckerboardDetectorNode& detectorNode,
                                   Callback&& detectionCallback)
  {
    detectorNode.m_detectionCallback = std::forward<Callback>(detectionCallback);
  }

  template<typename Callback>
  static void SetDebugImageCallback(CheckerboardDetectorNode& detectorNode,
                                    Callback&& debugImageCallback)
  {
    detectorNode.m_debugImageCallback = std::forward<Callback>(debugImageCallback);
  }

  template<typename Callback>
  static void SetStatusCallback(CheckerboardDetectorNode& detectorNode, Callback&& statusCallback)
  {
    detectorNode.m_statusCallback = std::forward<Callback>(statusCallback);
  }

  static void OnImage(CheckerboardDetectorNode& detectorNode,
                      const sensor_msgs::msg::Image::ConstSharedPtr& imageMessage)
  {
    detectorNode.OnImage(imageMessage);
  }
};
} // namespace OASIS

namespace
{
class CheckerboardDetectorNodeTest : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok())
    {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok())
      rclcpp::shutdown();
  }

  static sensor_msgs::msg::Image::ConstSharedPtr CreateMono8Image()
  {
    const cv::Mat image{480, 640, CV_8UC1, cv::Scalar{127}};
    cv_bridge::CvImage cvImage;
    cvImage.encoding = sensor_msgs::image_encodings::MONO8;
    cvImage.image = image;
    return cvImage.toImageMsg();
  }

  static sensor_msgs::msg::Image::ConstSharedPtr CreateImage(const cv::Mat& image,
                                                             const std::string& encoding)
  {
    cv_bridge::CvImage cvImage;
    cvImage.encoding = encoding;
    cvImage.image = image;
    return cvImage.toImageMsg();
  }
};

TEST_F(CheckerboardDetectorNodeTest, DetectionExceptionIsContainedAndLaterFrameIsProcessed)
{
  rclcpp::Node node{"checkerboard_detection_exception_test"};
  OASIS::CheckerboardDetectorNode detectorNode{node};
  std::vector<bool> statuses;
  size_t detectionCallCount = 0;

  OASIS::CheckerboardDetectorNodeTestAccess::SetDetectionCallback(
      detectorNode,
      [&detectionCallCount](const cv::Mat&, OASIS::CALIBRATION::CheckerboardDetection& detection)
      {
        ++detectionCallCount;
        if (detectionCallCount == 1)
          CV_Error(cv::Error::StsAssert, "Injected checkerboard detection failure");

        detection.found = true;
      });
  OASIS::CheckerboardDetectorNodeTestAccess::SetDebugImageCallback(
      detectorNode, [](const sensor_msgs::msg::Image::ConstSharedPtr&, const cv::Mat&,
                       const OASIS::CALIBRATION::CheckerboardDetection&) {});
  OASIS::CheckerboardDetectorNodeTestAccess::SetStatusCallback(detectorNode, [&statuses](bool found)
                                                               { statuses.push_back(found); });

  const sensor_msgs::msg::Image::ConstSharedPtr imageMessage = CreateMono8Image();
  EXPECT_NO_THROW(OASIS::CheckerboardDetectorNodeTestAccess::OnImage(detectorNode, imageMessage));
  EXPECT_NO_THROW(OASIS::CheckerboardDetectorNodeTestAccess::OnImage(detectorNode, imageMessage));

  EXPECT_EQ(detectionCallCount, 2U);
  EXPECT_EQ(statuses, (std::vector<bool>{true}));
}

TEST_F(CheckerboardDetectorNodeTest, DebugExceptionDoesNotReplaceDetectionStatus)
{
  rclcpp::Node node{"checkerboard_debug_exception_test"};
  OASIS::CheckerboardDetectorNode detectorNode{node};
  std::vector<bool> statuses;

  OASIS::CheckerboardDetectorNodeTestAccess::SetDetectionCallback(
      detectorNode, [](const cv::Mat&, OASIS::CALIBRATION::CheckerboardDetection& detection)
      { detection.found = true; });
  OASIS::CheckerboardDetectorNodeTestAccess::SetDebugImageCallback(
      detectorNode, [](const sensor_msgs::msg::Image::ConstSharedPtr&, const cv::Mat&,
                       const OASIS::CALIBRATION::CheckerboardDetection&)
      { CV_Error(cv::Error::StsError, "Injected debug image failure"); });
  OASIS::CheckerboardDetectorNodeTestAccess::SetStatusCallback(detectorNode, [&statuses](bool found)
                                                               { statuses.push_back(found); });

  EXPECT_NO_THROW(
      OASIS::CheckerboardDetectorNodeTestAccess::OnImage(detectorNode, CreateMono8Image()));
  EXPECT_EQ(statuses, (std::vector<bool>{true}));
}

TEST_F(CheckerboardDetectorNodeTest, Mono16IsConvertedAndUnsupportedDepthIsRejected)
{
  rclcpp::Node node{"checkerboard_conversion_contract_test"};
  OASIS::CheckerboardDetectorNode detectorNode{node};
  std::vector<bool> statuses;
  size_t detectionCallCount = 0;

  OASIS::CheckerboardDetectorNodeTestAccess::SetDetectionCallback(
      detectorNode,
      [&detectionCallCount](const cv::Mat& gray,
                            OASIS::CALIBRATION::CheckerboardDetection& detection)
      {
        ++detectionCallCount;
        EXPECT_EQ(gray.type(), CV_8UC1);
        EXPECT_EQ(gray.at<uint8_t>(0, 0), 255);
        detection.found = true;
      });
  OASIS::CheckerboardDetectorNodeTestAccess::SetDebugImageCallback(
      detectorNode, [](const sensor_msgs::msg::Image::ConstSharedPtr&, const cv::Mat&,
                       const OASIS::CALIBRATION::CheckerboardDetection&) {});
  OASIS::CheckerboardDetectorNodeTestAccess::SetStatusCallback(detectorNode, [&statuses](bool found)
                                                               { statuses.push_back(found); });

  const cv::Mat unsupportedImage{4, 4, CV_32FC1, cv::Scalar{1.0}};
  EXPECT_NO_THROW(OASIS::CheckerboardDetectorNodeTestAccess::OnImage(
      detectorNode, CreateImage(unsupportedImage, sensor_msgs::image_encodings::TYPE_32FC1)));

  const cv::Mat mono16Image{4, 4, CV_16UC1, cv::Scalar{65535}};
  EXPECT_NO_THROW(OASIS::CheckerboardDetectorNodeTestAccess::OnImage(
      detectorNode, CreateImage(mono16Image, sensor_msgs::image_encodings::MONO16)));

  EXPECT_EQ(detectionCallCount, 1U);
  EXPECT_EQ(statuses, (std::vector<bool>{true}));
}

TEST_F(CheckerboardDetectorNodeTest, PublishesOnlyCurrentOrderedPointsOnProcessedFrames)
{
  using Result = oasis_msgs::msg::CheckerboardDetection;
  using Access = OASIS::CheckerboardDetectorNodeTestAccess;

  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  options.append_parameter_override("processing_interval", 2);
  options.append_parameter_override("publish_debug_image", false);
  auto node = std::make_shared<rclcpp::Node>("test_board", "/test_board", options);
  OASIS::CheckerboardDetectorNode detector{*node};
  ASSERT_TRUE(detector.Initialize());
  std::vector<Result> results;
  const auto subscription = node->create_subscription<Result>(
      "checkerboard_detection", rclcpp::SensorDataQoS(),
      [&results](Result::ConstSharedPtr msg) { results.push_back(*msg); });
  std::vector<bool> statuses;
  Access::SetStatusCallback(detector, [&](bool found) { statuses.push_back(found); });
  int calls = 0;
  Access::SetDetectionCallback(
      detector,
      [&](const cv::Mat&, OASIS::CALIBRATION::CheckerboardDetection& detection)
      {
        ++calls;
        if (calls == 3)
          CV_Error(cv::Error::StsError, "Detector failed");

        detection.found = calls == 1;
        // Simulate partial output left behind by a classic detector miss
        for (int i = 0; i < (detection.found ? 48 : 3); ++i)
          detection.corners.emplace_back(i + 0.25f, i + 0.75f);
      });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  for (int i = 0; i < 7; ++i)
  {
    auto image = std::make_shared<sensor_msgs::msg::Image>(*CreateMono8Image());
    image->header.frame_id = "optical";
    image->header.stamp.sec = 42;
    image->header.stamp.nanosec = 100 + i;
    if (i == 6)
      image->encoding = "invalid";
    Access::OnImage(detector, image);
    executor.spin_some();
  }

  EXPECT_EQ(calls, 3);
  EXPECT_EQ(statuses, (std::vector<bool>{true, false}));
  ASSERT_EQ(results.size(), 4U);
  for (size_t i = 0; i < results.size(); ++i)
  {
    const auto& result = results[i];
    EXPECT_EQ(result.header.frame_id, "optical");
    EXPECT_EQ(result.header.stamp.sec, 42);
    EXPECT_EQ(result.header.stamp.nanosec, 100 + 2 * i);
    EXPECT_EQ(result.image_width, 640U);
    EXPECT_EQ(result.image_height, 480U);
    EXPECT_EQ(result.pattern_width, 8U);
    EXPECT_EQ(result.pattern_height, 6U);
    EXPECT_EQ(result.valid, i < 2);
    EXPECT_EQ(result.found, i == 0);
    ASSERT_EQ(result.corners_xy.size(), i == 0 ? 96U : 0U);
  }
  for (int i = 0; i < 48; ++i)
  {
    EXPECT_EQ(results.front().corners_xy[2 * i], i + 0.25f);
    EXPECT_EQ(results.front().corners_xy[2 * i + 1], i + 0.75f);
  }
  detector.Deinitialize();
}

TEST_F(CheckerboardDetectorNodeTest, ParkNeedsDistinctValidMisses)
{
  using Access = OASIS::CheckerboardDetectorNodeTestAccess;
  rclcpp::NodeOptions options;
  options.append_parameter_override("check_cells", true);
  options.append_parameter_override("publish_debug_image", false);
  rclcpp::Node node{"park_visibility", options};
  OASIS::CheckerboardDetectorNode detector{node};
  ASSERT_TRUE(detector.Initialize());
  std::vector<bool> statuses;
  Access::SetStatusCallback(detector, [&](bool found) { statuses.push_back(found); });
  int calls = 0;
  Access::SetDetectionCallback(detector,
                               [&](const cv::Mat&, OASIS::CALIBRATION::CheckerboardDetection& d)
                               {
                                 if (++calls == 1)
                                 {
                                   d.found = true;
                                   d.corners.resize(48);
                                 }
                                 d.valid = calls != 3;
                               });
  for (int ns : {1, 2, 3, 4, 4, 3})
  {
    auto image = std::make_shared<sensor_msgs::msg::Image>(*CreateMono8Image());
    image->header.stamp.nanosec = ns;
    Access::OnImage(detector, image);
  }
  EXPECT_EQ(statuses, (std::vector<bool>{true}));
  auto image = std::make_shared<sensor_msgs::msg::Image>(*CreateMono8Image());
  image->header.stamp.nanosec = 5;
  Access::OnImage(detector, image);
  EXPECT_EQ(statuses, (std::vector<bool>{true, false}));
}
} // namespace
