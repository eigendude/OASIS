/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/avfoundation/Hevc.hpp"
#include "camera/avfoundation/Sample.hpp"
#include "nodes/AvFoundationCameraNode.hpp"

#include <algorithm>
#include <fstream>

#include <gtest/gtest.h>

using namespace OASIS;

TEST(AvFoundation, RetainedSamplePreservesMetadataWithoutLockingOrBorrowing)
{
  CVPixelBufferRef pixel{};
  constexpr OSType format = kCVPixelFormatType_420YpCbCr8BiPlanarFullRange;
  ASSERT_EQ(CVPixelBufferCreate(nullptr, 64, 48, format, nullptr, &pixel), kCVReturnSuccess);
  CVBufferSetAttachment(pixel, kCVImageBufferYCbCrMatrixKey, kCVImageBufferYCbCrMatrix_ITU_R_709_2,
                        kCVAttachmentMode_ShouldPropagate);
  CMVideoFormatDescriptionRef desc{};
  ASSERT_EQ(CMVideoFormatDescriptionCreateForImageBuffer(nullptr, pixel, &desc), noErr);
  CMSampleTimingInfo timing{kCMTimeInvalid, CMTimeMake(1, 15), kCMTimeInvalid};
  CMSampleBufferRef sample{};
  ASSERT_EQ(CMSampleBufferCreateReadyWithImageBuffer(nullptr, pixel, desc, &timing, &sample),
            noErr);
  // Force the worker to recover matrix from the retained format description
  CVBufferRemoveAttachment(pixel, kCVImageBufferYCbCrMatrixKey);
  EXPECT_THROW(Camera::RetainFrame(sample, 123, 64, 50, format), std::runtime_error);
  EXPECT_THROW(Camera::RetainFrame(sample, 123, 64, 48, kCVPixelFormatType_32BGRA),
               std::runtime_error);
  CVBufferSetAttachment(pixel, kCVImageBufferTransferFunctionKey,
                        kCVImageBufferTransferFunction_ITU_R_2100_HLG,
                        kCVAttachmentMode_ShouldPropagate);
  EXPECT_THROW(Camera::RetainFrame(sample, 123, 64, 48, format), std::runtime_error);
  CVBufferRemoveAttachment(pixel, kCVImageBufferTransferFunctionKey);
  auto frame = Camera::RetainFrame(sample, 123, 64, 48, format);
  CFRelease(sample);
  CFRelease(desc);
  CVPixelBufferRelease(pixel);
  EXPECT_EQ(frame->stamp, 123);
  auto color = frame->GetColor();
  EXPECT_TRUE(color.fullRange);
  EXPECT_EQ(color.matrix, "ITU_R_709_2");
  EXPECT_TRUE(color.chromaTop.empty());
}

TEST(AvFoundation, RejectsSimulationAndFreezesStartupParameters)
{
  rclcpp::init(0, nullptr);
  {
    auto loader = ROS::MakeCameraPluginLoader();
    auto options =
        rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
    EXPECT_THROW(ROS::AvFoundationCameraNode(loader, options), std::invalid_argument);
    options.parameter_overrides({rclcpp::Parameter("fps", 20)});
    ROS::AvFoundationCameraNode node(loader, options);
    EXPECT_EQ(node.get_parameter("fps").as_int(), 20);
    EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("fps", 30)).successful);
    EXPECT_FALSE(node.set_parameter(rclcpp::Parameter("use_sim_time", true)).successful);
  }
  rclcpp::shutdown();
}

TEST(AvFoundation, IndependentHevcPictureWithoutSubsequentCapture)
{
  Camera::Hevc encoder(1920, 1080, 150000000);
  EXPECT_THROW(encoder.Encode({}, 0), std::invalid_argument);
  for (int i = 0; i < 3; ++i)
  {
    const std::vector<uint8_t> image(Camera::BgrSize(1920, 1080), 50 * i);
    const auto data = encoder.Encode(image, i);
    std::vector<int> types;
    for (size_t j = 0; j + 4 < data.size(); ++j)
    {
      if (!data[j] && !data[j + 1] && !data[j + 2] && data[j + 3] == 1)
        types.push_back((data[j + 4] >> 1) & 63);
    }
    // HEVC parameter sets and an independently decodable picture
    for (int type : {32, 33, 34})
      EXPECT_NE(std::find(types.begin(), types.end(), type), types.end());
    EXPECT_TRUE(
        std::any_of(types.begin(), types.end(), [](int type) { return type >= 16 && type <= 21; }));
  }
}

TEST(AvFoundation, TelemetrySaturationNeverOverwritesAnUnreadRow)
{
  Camera::TimingQueue<int64_t, 2> queue;
  EXPECT_FALSE(queue.Pop());
  ASSERT_TRUE(queue.Push(10));
  ASSERT_TRUE(queue.Push(11));
  EXPECT_FALSE(queue.Push(12));
  EXPECT_EQ(queue.lost, 1u);
  EXPECT_EQ(queue.Pop(), 10);
  EXPECT_TRUE(queue.Push(13));
  EXPECT_EQ(queue.Pop(), 11);
  EXPECT_EQ(queue.Pop(), 13);
  EXPECT_FALSE(queue.Pop());
}

TEST(AvFoundation, TelemetryIsOptInAndClosesOnDisable)
{
  Camera::Trace trace;
  EXPECT_TRUE(trace.Poll(false).empty());
  ASSERT_FALSE(trace.enabled);
  const auto path = trace.Poll(true);
  ASSERT_FALSE(path.empty());
  EXPECT_TRUE(trace.enabled);
  Camera::SampleTiming capture{};
  capture.stamp = 123;
  trace.samples.Push(capture);
  Camera::PublicationTiming worker{};
  worker.stamp = 123;
  trace.publications.Push(worker);
  EXPECT_TRUE(trace.Poll(true).empty());
  trace.Poll(false);
  EXPECT_FALSE(trace.enabled);
  std::ifstream file(path);
  std::string line;
  ASSERT_TRUE(std::getline(file, line));
  EXPECT_EQ(line.find("C,0,0,123,"), 0u);
  ASSERT_TRUE(std::getline(file, line));
  EXPECT_EQ(line.find("W,123,"), 0u);
  EXPECT_EQ(std::remove(path.c_str()), 0);
  EXPECT_EQ(trace.errors, 0u);
}
