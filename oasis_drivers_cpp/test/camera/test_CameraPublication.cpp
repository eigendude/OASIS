/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/ros/CameraPublisher.hpp"

#include <filesystem>
#include <fstream>
#include <thread>

#include <gtest/gtest.h>
#include <image_transport/subscriber_plugin.hpp>
#include <pluginlib/class_loader.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/srv/set_camera_info.hpp>

using namespace OASIS;
using namespace std::chrono_literals;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Meta = oasis_msgs::msg::Nv12Metadata;

namespace
{
class TestFrame : public Camera::Frame
{
public:
  TestFrame() : Frame(1'234'567'890) {}
  Camera::Color GetColor() const override
  {
    return {false, "ITU_R_709_2", "ITU_R_709_2", "ITU_R_709_2", "Left", ""};
  }
  void Write(std::span<uint8_t> native,
             std::span<uint8_t> bgr,
             Camera::BgrConverter& converter,
             const Camera::Interpretation& color) const override
  {
    ++reads;
    std::vector<uint8_t> y(64 * 48, 100), uv(64 * 24);
    for (size_t i = 0; i < uv.size(); i += 2)
    {
      uv[i] = 90;
      uv[i + 1] = 200;
    }
    Camera::Nv12View view(64, 48, {y, 64, 48, 64}, {uv, 32, 24, 64});
    if (!native.empty())
      view.Pack(native);
    if (!bgr.empty())
      converter.Convert(view, false, color, bgr);
  }
  mutable unsigned reads{};
};

class CameraPublication : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override
  {
    char temp[] = "/tmp/oasis-camera-cal-XXXXXX";
    ASSERT_NE(mkdtemp(temp), nullptr);
    directory = temp;
    Open();
  }
  void Open(bool intraProcess = false)
  {
    auto options = rclcpp::NodeOptions().parameter_overrides(
        {rclcpp::Parameter("calibration_url", "file://" + directory + "/camera.yaml")});
    options.use_intra_process_comms(intraProcess);
    node = std::make_shared<rclcpp::Node>("camera", "/camera_test", options);
    executor.add_node(node);
    publisher = std::make_unique<ROS::CameraPublisher>(*node, Camera::CaptureConfig{"", 64, 48, 15},
                                                       pubLoader);
  }
  void Close()
  {
    publisher.reset();
    executor.remove_node(node);
    node.reset();
  }
  void TearDown() override
  {
    Close();
    std::filesystem::remove_all(directory);
  }
  template<class Predicate>
  bool Wait(Predicate done)
  {
    auto deadline = std::chrono::steady_clock::now() + 5s;
    do
    {
      publisher->Publish(frame);
      executor.spin_some();
      if (done())
        return true;
      std::this_thread::sleep_for(10ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }
  image_transport::PubLoaderPtr pubLoader = ROS::MakeCameraPluginLoader();
  image_transport::SubLoaderPtr subLoader = std::make_shared<image_transport::SubLoader>(
      "image_transport", "image_transport::SubscriberPlugin");
  rclcpp::executors::SingleThreadedExecutor executor;
  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<ROS::CameraPublisher> publisher;
  std::shared_ptr<TestFrame> frame = std::make_shared<TestFrame>();
  std::string directory;
};
} // namespace

TEST_F(CameraPublication, PreEncodeTapNeedsNoVideoReaderAndSharesExposure)
{
  int calls = 0;
  publisher->SetTap(
      [&](auto sample, const Info& info)
      {
        EXPECT_EQ(sample, frame);
        EXPECT_EQ(frame->stamp, rclcpp::Time(info.header.stamp).nanoseconds());
        EXPECT_EQ(frame->reads, 0u);
        ++calls;
        throw std::runtime_error("simulated failure of optional worker");
      });
  EXPECT_NO_THROW(publisher->Publish(frame));
  EXPECT_EQ(calls, 1);
  EXPECT_EQ(frame->reads, 0u);
  publisher->SetTap({});
  publisher->Publish(frame);
  EXPECT_EQ(calls, 1);
}

TEST_F(CameraPublication, RawAndCompressedTransportRoundTripsAreLazy)
{
  publisher->Publish(frame);
  EXPECT_EQ(frame->reads, 0u);

  Meta::ConstSharedPtr metadata;
  Info::ConstSharedPtr info;
  auto metaSub = node->create_subscription<Meta>("image_nv12_metadata", 1,
                                                 [&](Meta::ConstSharedPtr msg) { metadata = msg; });
  auto infoSub = node->create_subscription<Info>("camera_info", 1,
                                                 [&](Info::ConstSharedPtr msg) { info = msg; });
  ASSERT_TRUE(Wait([&] { return metadata && info; }));
  EXPECT_EQ(info->header, metadata->header);
  EXPECT_EQ(info->width, 64u);
  EXPECT_EQ(info->height, 48u);
  EXPECT_EQ(info->k[0], 0);
  EXPECT_EQ(frame->reads, 0u);

  Image::ConstSharedPtr native;
  auto nativeSub = node->create_subscription<Image>("image_nv12", 1, [&](Image::ConstSharedPtr msg)
                                                    { native = msg; });
  ASSERT_TRUE(Wait([&] { return !!native; }));
  EXPECT_EQ(native->encoding, "nv12");
  EXPECT_EQ(native->width, 64u);
  EXPECT_EQ(native->height, 48u);
  EXPECT_EQ(native->step, 64u);
  ASSERT_EQ(native->data.size(), 64 * 72u);
  EXPECT_EQ(native->data[0], 100);
  EXPECT_EQ(native->data[64 * 48], 90);
  EXPECT_EQ(native->data[64 * 48 + 1], 200);
  EXPECT_EQ(native->header, metadata->header);
  EXPECT_EQ(metadata->matrix, "ITU_R_709_2");
  EXPECT_EQ(metadata->conversion_matrix_source, "reported");
  EXPECT_EQ(metadata->pixel_format, "420v");
  EXPECT_EQ(publisher->conversions, 0u);
  nativeSub.reset();
  // Drain DDS discovery before measuring the compressed-only path
  ASSERT_TRUE(Wait([&] { return node->count_subscribers("/camera_test/image_nv12") == 0; }));
  const auto nativeCount = publisher->nativeCount.load();
  Image::ConstSharedPtr decoded;
  image_transport::Subscriber sub(
      *node, "image_raw", [&](const Image::ConstSharedPtr& msg) { decoded = msg; }, subLoader,
      "compressed", rclcpp::QoS(1));
  ASSERT_TRUE(Wait([&] { return !!decoded; }));
  EXPECT_EQ(publisher->nativeCount, nativeCount);
  EXPECT_EQ(decoded->header, native->header);
  EXPECT_EQ(decoded->encoding, "bgr8");
  EXPECT_EQ(decoded->width, 64u);
  EXPECT_EQ(decoded->height, 48u);
  EXPECT_EQ(decoded->step, 192u);
  ASSERT_EQ(decoded->data.size(), 64 * 48 * 3u);
  EXPECT_NEAR(decoded->data[0], 18, 4);
  EXPECT_NEAR(decoded->data[1], 68, 4);
  EXPECT_NEAR(decoded->data[2], 227, 4);
  Image::ConstSharedPtr raw;
  auto rawSub = node->create_subscription<Image>("image_raw", 1,
                                                 [&](Image::ConstSharedPtr msg) { raw = msg; });
  ASSERT_TRUE(Wait([&] { return !!raw; }));
  auto before = publisher->conversions.load();
  auto reads = frame->reads;
  publisher->Publish(frame);
  EXPECT_EQ(frame->reads, reads + 1);
  EXPECT_EQ(publisher->conversions, before + 1);
  EXPECT_EQ(raw->header, decoded->header);
}

TEST_F(CameraPublication, DeliversRawFramesToBothInProcessConsumers)
{
  Close();
  Open(true);
  Image::ConstSharedPtr pose;
  Image::UniquePtr renderer;
  const auto qos = rclcpp::SensorDataQoS().keep_last(1);
  auto poseSub = node->create_subscription<Image>(
      "image_raw", qos,
      [&](Image::ConstSharedPtr msg, const rclcpp::MessageInfo& info)
      {
        EXPECT_TRUE(info.get_rmw_message_info().from_intra_process);
        pose = std::move(msg);
      });
  auto rendererSub = node->create_subscription<Image>(
      "image_raw", qos,
      [&](Image::UniquePtr msg, const rclcpp::MessageInfo& info)
      {
        EXPECT_TRUE(info.get_rmw_message_info().from_intra_process);
        renderer = std::move(msg);
      });
  ASSERT_TRUE(Wait([&] { return pose && renderer; }));
  EXPECT_EQ(pose->header, renderer->header);
  EXPECT_EQ(pose->encoding, "bgr8");
  EXPECT_EQ(pose->data, renderer->data);
}

TEST_F(CameraPublication, CalibrationServicePersistsAndIncompatibleModeClearsIntrinsics)
{
  using SetInfo = sensor_msgs::srv::SetCameraInfo;
  auto client = node->create_client<SetInfo>("set_camera_info");
  ASSERT_TRUE(client->wait_for_service(3s));
  auto req = std::make_shared<SetInfo::Request>();
  req->camera_info.width = 64;
  req->camera_info.height = 48;
  req->camera_info.distortion_model = "plumb_bob";
  req->camera_info.d = {0, 0, 0, 0, 0};
  req->camera_info.k = {20, 0, 32, 0, 20, 24, 0, 0, 1};
  auto save = client->async_send_request(req);
  ASSERT_EQ(executor.spin_until_future_complete(save, 3s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(save.get()->success);
  client.reset();
  Close();
  Open();
  Info::ConstSharedPtr info;
  auto sub = node->create_subscription<Info>("camera_info", 1,
                                             [&](Info::ConstSharedPtr msg) { info = msg; });
  ASSERT_TRUE(Wait([&] { return !!info; }));
  EXPECT_EQ(info->k, req->camera_info.k);
  client = node->create_client<SetInfo>("set_camera_info");
  ASSERT_TRUE(client->wait_for_service(3s));
  req->camera_info.width = 128;
  auto mismatch = client->async_send_request(req);
  ASSERT_EQ(executor.spin_until_future_complete(mismatch, 3s), rclcpp::FutureReturnCode::SUCCESS);
  ASSERT_TRUE(Wait([&] { return info->k[0] == 0; }));
  EXPECT_EQ(info->width, 64u);
  EXPECT_EQ(info->height, 48u);
  EXPECT_EQ(frame->reads, 0u);
}

TEST(CameraIdentity, SeparatesDevicesAndSupportsExplicitName)
{
  EXPECT_EQ(ROS::CalibrationName("", ""), "macbook");
  EXPECT_NE(ROS::CalibrationName("external", ""), "macbook");
  EXPECT_NE(ROS::CalibrationName("a-b", ""), ROS::CalibrationName("a_b", ""));
  EXPECT_EQ(ROS::CalibrationName("external", "bench"), "bench");
}
