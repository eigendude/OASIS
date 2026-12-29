/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "depth/metric.hpp"
#include "train/messages.hpp"
#include "train/metric.hpp"

#include <chrono>
#include <filesystem>
#include <sstream>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <gtest/gtest.h>
#include <oasis_msgs/msg/optical_measurement.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/component_manager.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace
{
using namespace OASIS::TRAIN;
using namespace std::chrono_literals;
using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;
using Info = sensor_msgs::msg::CameraInfo;
using Depth = sensor_msgs::msg::CompressedImage;
using Text = std_msgs::msg::String;

// A downward-looking registered grid sees only the synthetic roof at 1 m.
// The volume detector cannot acquire a car here without a color observation.
class Production : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    lens.k = cv::Matx33d(560, 0, 480, 0, 560, 270, 0, 0, 1);
    lens.optical =
        cv::Affine3d(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(-.079, 0, 1.1)) *
        scene.Pose(1.).inv();
    pose.header.frame_id = BASE_FRAME;
    pose.pose = Distribution(lens.optical.inv(), cv::Matx33d::eye() * 1e-6, .001);
    info.header.frame_id = image.header.frame_id = "kinect2_rgb_optical_frame";
    info.width = 960;
    info.height = 540;
    info.distortion_model = "plumb_bob";
    info.d.resize(5);
    std::copy_n(lens.k.val, 9, info.k.begin());
    cv::Mat roof(540, 960, CV_16U, cv::Scalar(0));
    roof(cv::Rect(436, 261, 88, 18)).setTo(978);
    image.format = "16UC1; compressedDepth png";
    image.data.resize(12);
    std::vector<uchar> png;
    ASSERT_TRUE(cv::imencode(".png", roof, png));
    image.data.insert(image.data.end(), png.begin(), png.end());

    path =
        std::filesystem::temp_directory_path() /
        ("oasis-test-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".yml.gz");
    cv::FileStorage out(path.string(), cv::FileStorage::WRITE | cv::FileStorage::BASE64);
    cv::Mat row(1, 66, CV_64F, cv::Scalar(0));
    std::copy_n(lens.k.val, 9, row.ptr<double>());
    const auto archived = lens.optical * FromLegacyJ1();
    std::copy_n(archived.matrix.val, 16, row.ptr<double>() + 14);
    std::copy_n(pose.pose.covariance.begin(), 36, row.ptr<double>() + 30);
    out << "format" << "oasis.optical.background/1" << "lens" << row << "mask"
        << cv::Mat(540, 960, CV_8U, cv::Scalar(0)) << "depth" << "[";
    for (int i = 0; i < 5; ++i)
      out << cv::Mat(540, 960, CV_16U, cv::Scalar(1400));
    out << "]";
    out.release();
    const auto resources = manager.get_component_resources("oasis_visualization");
    for (const auto& r : resources)
      if (r.first == "oasis_visualization::TrainTracker")
        factory = manager.create_component_factory(r);
    ASSERT_TRUE(factory);
  }

  void TearDown() override { std::filesystem::remove(path); }

  template<class F>
  bool Spin(F ready)
  {
    const auto end = std::chrono::steady_clock::now() + 4s;
    do
    {
      executor.spin_some();
      if (ready())
        return true;
      std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < end);
    return false;
  }

  bool metric{}, native{};
  void Start(bool promoted, bool missing = false)
  {
    rclcpp::NodeOptions options;
    if (metric)
    {
      options.append_parameter_override("depth_transport", std::string("metric_qhd_v1"));
      depth = node->create_publisher<Depth>("/oasis/hallway/qhd/image_depth_rect/metric_qhd_v1", 5);
    }
    if (native)
    {
      options.append_parameter_override(
          "native_shadow_sources",
          std::vector<std::string>{"2 42 " + std::string(64, 'a') + " fixture"});
      options.append_parameter_override("native_shadow_survey", std::string(64, 'b'));
    }
    if (!promoted)
      options.append_parameter_override("optical_estimator", std::string("legacy"));
    if (promoted)
    {
      options.append_parameter_override("optical_background",
                                        path.string() + (missing ? ".missing" : ""));
      options.append_parameter_override("compare_legacy", !missing);
    }
    tracker = std::static_pointer_cast<rclcpp::Node>(
        factory->create_node_instance(options).get_node_instance());
    ASSERT_EQ(rcl_enable_ros_time_override(tracker->get_clock()->get_clock_handle()), RCL_RET_OK);
    Tick(0);
    executor.add_node(tracker);
    executor.add_node(node);
    ASSERT_TRUE(Spin(
        [&]
        {
          return depth->get_subscription_count() && camera->get_subscription_count() &&
                 calibration->get_subscription_count() && query->service_is_ready() &&
                 track->get_publisher_count();
        }));
    for (const auto* topic :
         {"/oasis/desk/hd/image_raw/h265", "/oasis/desk/hd/camera_info", "/oasis/desk/pose"})
      EXPECT_EQ(node->count_subscribers(topic), 1u);
    EXPECT_EQ(track->get_publisher_count(), 1u);
    EXPECT_EQ(node->count_subscribers("/oasis/boxcar/optical/native"), native ? 1u : 0u);
    EXPECT_EQ(observation->get_publisher_count(), 1u);
    EXPECT_EQ(lagged->get_publisher_count(), promoted ? 1u : 0u);
    EXPECT_EQ(node->count_publishers("/oasis/boxcar/optical/shadow"),
              promoted && !missing ? 1u : 0u);
  }

  void Tick(int ms)
  {
    now = 10000000000LL + ms * 1000000LL;
    ASSERT_EQ(rcl_set_ros_time_override(tracker->get_clock()->get_clock_handle(), now), RCL_RET_OK);
  }

  void Feed(int ms)
  {
    Tick(ms);
    image.header.stamp = info.header.stamp = pose.header.stamp = rclcpp::Time(now);
    camera->publish(pose);
    calibration->publish(info);
    if (metric)
    {
      auto packet = image;
      packet.format = OASIS::DEPTH::FORMAT;
      cv::Mat raster =
          cv::imdecode(std::vector<uchar>(image.data.begin() + 12, image.data.end()), -1);
      ASSERT_TRUE(
          OASIS::DEPTH::Encoder().Encode({raster.data, 2 * raster.total()}, now, packet.data));
      depth->publish(packet);
    }
    else
      depth->publish(image);
    const auto expected = events + 1;
    ASSERT_TRUE(Spin([&] { return events >= expected; }));
  }

  Query::Response SceneAt(int64_t ns, bool historical = false)
  {
    auto client = historical ? past : query;
    auto request = std::make_shared<Query::Request>();
    request->exposure.stamp = rclcpp::Time(ns);
    auto result = client->async_send_request(request);
    if (!Spin([&] { return result.wait_for(0s) == std::future_status::ready; }))
      throw std::runtime_error("Scene request timed out");
    return *result.get();
  }

  Scene scene{SurveyPath()};
  Lens lens;
  Camera pose;
  Info info;
  Depth image;
  std::filesystem::path path;
  int events{};
  int64_t now{};
  Estimate::ConstSharedPtr current, direct;
  std::string product;
  rclcpp_components::ComponentManager manager;
  std::shared_ptr<rclcpp_components::NodeFactory> factory;
  rclcpp::Node::SharedPtr tracker;
  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("optical_fixture");
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<Camera>::SharedPtr camera =
      node->create_publisher<Camera>("/oasis/hallway/optical_pose", 5);
  rclcpp::Publisher<Info>::SharedPtr calibration =
      node->create_publisher<Info>("/oasis/hallway/qhd/depth_camera_info", 5);
  rclcpp::Publisher<Depth>::SharedPtr depth =
      node->create_publisher<Depth>("/oasis/hallway/qhd/image_depth_rect/compressedDepth", 5);
  rclcpp::Client<Query>::SharedPtr query = node->create_client<Query>("/oasis/scene_at");
  rclcpp::Client<Query>::SharedPtr past = node->create_client<Query>("/oasis/scene_at_lagged");
  rclcpp::Subscription<Text>::SharedPtr evidence = node->create_subscription<Text>(
      "/oasis/boxcar/optical/evidence", 10, [this](Text::ConstSharedPtr) { ++events; });
  rclcpp::Subscription<Estimate>::SharedPtr track = node->create_subscription<Estimate>(
      "/oasis/boxcar/track", 10, [this](Estimate::ConstSharedPtr m) { current = m; });
  rclcpp::Subscription<Estimate>::SharedPtr observation = node->create_subscription<Estimate>(
      "/oasis/boxcar/observation", 10, [this](Estimate::ConstSharedPtr m) { direct = m; });
  rclcpp::Subscription<Text>::SharedPtr lagged = node->create_subscription<Text>(
      "/oasis/boxcar/optical/lagged", 10, [this](Text::ConstSharedPtr m) { product = m->data; });
};

TEST_F(Production, FalconSceneUsesTheWorldMeasurementAndItsOwnDeadline)
{
  auto falcon = node->create_publisher<Camera>("/oasis/falcon/pose", 5);
  ASSERT_NO_FATAL_FAILURE(Start(false));
  ASSERT_TRUE(Spin([&] { return falcon->get_subscription_count() == 1; }));
  pose.header.stamp = rclcpp::Time(now);
  falcon->publish(pose);
  ASSERT_TRUE(Spin([&] { return tracker->count_publishers("/oasis/falcon/pose") == 1; }));
  const auto reply = SceneAt(now);
  ASSERT_TRUE(reply.falcon_valid);
  EXPECT_EQ(reply.falcon_observation, pose.header);
  EXPECT_EQ(reply.falcon, pose.pose);
  Tick(750);
  EXPECT_TRUE(SceneAt(now).falcon_valid);
  Tick(751);
  EXPECT_FALSE(SceneAt(now).falcon_valid);
}

TEST_F(Production, StationLensFollowsOnlyTheExactT0Registration)
{
  using Image = sensor_msgs::msg::Image;
  auto poses = node->create_publisher<Camera>("/oasis/station/mount_pose", 5);
  auto video = node->create_publisher<Image>("/oasis/station/sd/image_raw", 5);
  auto cal = node->create_publisher<Info>("/oasis/station/image_raw/h264/camera_info", 5);
  std::vector<std::string> rows;
  auto trace = node->create_subscription<Text>(
      "/oasis/boxcar/optical/v3", rclcpp::SensorDataQoS(),
      [&](const Text& msg)
      {
        std::istringstream row(msg.data);
        std::string field, kind;
        int source;
        if (row >> field >> field >> kind >> field >> source && kind == "lens" && source == 1)
          rows.push_back(msg.data);
      });
  ASSERT_NO_FATAL_FAILURE(Start(false));
  ASSERT_TRUE(Spin(
      [&]
      {
        return poses->get_subscription_count() && video->get_subscription_count() &&
               cal->get_subscription_count() && trace->get_publisher_count();
      }));
  // Let Collect enable per-exposure diagnostics
  ASSERT_NO_FATAL_FAILURE(Feed(0));
  rows.clear();
  Image frame;
  info.header.frame_id = frame.header.frame_id = "camera";
  info.width = frame.width = 640;
  info.height = frame.height = 480;
  frame.encoding = "bgr8";
  frame.step = frame.width * 3;
  frame.data.resize(frame.step * frame.height);
  std::copy_n(scene.stationK.val, 9, info.k.begin());
  std::copy_n(scene.stationD.ptr<double>(), 5, info.d.begin());
  for (int i = 1; i <= 3; ++i)
  {
    Tick(67 * i);
    pose.header.frame_id = "T0";
    pose.header.stamp = rclcpp::Time(now + (i == 1 ? 1 : 0));
    const auto moved = scene.station * cv::Affine3d(cv::Vec3d(), cv::Vec3d(.01 * i, 0, 0));
    pose.pose = Distribution(moved, cv::Matx33d::eye() * .0001, .01);
    frame.header.stamp = info.header.stamp = rclcpp::Time(now);
    video->publish(frame);
    cal->publish(info);
    poses->publish(pose);
    if (i == 1)
      continue;
    ASSERT_TRUE(Spin([&] { return !rows.empty(); }));
    std::istringstream row(rows.front());
    rows.clear();
    std::string field;
    int64_t exposure, registration;
    int source;
    ASSERT_TRUE(row >> field >> field >> field >> exposure >> source >> registration);
    EXPECT_EQ(source, 1);
    EXPECT_EQ(exposure, now);
    EXPECT_EQ(registration, now);
    // Skip visibility mask, fisheye flag, intrinsics and distortion
    for (int j = 0; j < 2 + 9 + 5; ++j)
      row >> field;
    cv::Matx44d optical;
    for (auto& value : optical.val)
      ASSERT_TRUE(row >> value);
    EXPECT_LT(cv::norm(optical - moved.inv().matrix), 1e-8);
    for (int j = 0; j < 36; ++j)
      ASSERT_TRUE(row >> field);
    ASSERT_TRUE(row >> field);
    EXPECT_EQ(field, "T0");
  }
}

TEST_F(Production, IdenticalDepthObservationsAcrossTransports)
{
  std::optional<Estimate> baseline;
  for (bool optimized : {false, true})
  {
    metric = optimized;
    ASSERT_NO_FATAL_FAILURE(Start(true));
    for (int t : {0, 40, 80, 120})
      ASSERT_NO_FATAL_FAILURE(Feed(t));
    Tick(330);
    ASSERT_TRUE(Spin(
        [&]
        { return direct && current && rclcpp::Time(current->header.stamp).nanoseconds() == now; }));
    ASSERT_EQ(direct->cameras, 8);
    if (!baseline)
      baseline = *direct;
    else
    {
      EXPECT_EQ(direct->header, baseline->header);
      EXPECT_EQ(direct->position_m, baseline->position_m);
      EXPECT_EQ(direct->velocity_mps, baseline->velocity_mps);
      EXPECT_EQ(direct->covariance, baseline->covariance);
    }
    executor.remove_node(tracker);
    executor.remove_node(node);
    tracker.reset();
    current.reset();
    direct.reset();
  }
}

TEST_F(Production, AcquisitionReplayAndClockReset)
{
  using TF = tf2_msgs::msg::TFMessage;
  using World = geometry_msgs::msg::PoseStamped;
  using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
  using Imu = sensor_msgs::msg::Imu;
  TF::ConstSharedPtr tf;
  World::ConstSharedPtr world;
  Camera::ConstSharedPtr local;
  Twist::ConstSharedPtr twist;
  Imu::ConstSharedPtr imu;
  const auto frames =
      node->create_subscription<TF>("/tf", 10, [&](TF::ConstSharedPtr m) { tf = m; });
  const auto poses = node->create_subscription<World>("/oasis/boxcar/pose", 10,
                                                      [&](World::ConstSharedPtr m) { world = m; });
  const auto j1 = node->create_subscription<Camera>("/oasis/boxcar/j1/pose", 10,
                                                    [&](Camera::ConstSharedPtr m) { local = m; });
  const auto velocities = node->create_subscription<Twist>(
      "/oasis/boxcar/ahrs/forward_twist", 10, [&](Twist::ConstSharedPtr m) { twist = m; });
  const auto attitudes = node->create_subscription<Imu>("/oasis/boxcar/ahrs/imu", 10,
                                                        [&](Imu::ConstSharedPtr m) { imu = m; });
  ASSERT_NO_FATAL_FAILURE(Start(true));
  for (int t : {0, 40, 80, 120})
    ASSERT_NO_FATAL_FAILURE(Feed(t));
  const auto exposure = now;
  Tick(330);
  ASSERT_TRUE(Spin(
      [&]
      {
        return current && direct && rclcpp::Time(current->header.stamp).nanoseconds() == now &&
               product.starts_with(
                   "oasis.optical.estimate/1 2i2 10080000000 10330000000 10330000000 1 smoothed");
      }));
  EXPECT_EQ(rclcpp::Time(direct->header.stamp).nanoseconds(), exposure);
  EXPECT_EQ(direct->cameras, 8);
  EXPECT_LT(direct->covariance[3], 0);
  auto live = SceneAt(now);
  ASSERT_TRUE(live.boxcar_valid);
  ASSERT_TRUE(Spin(
      [&]
      {
        return tf && tf->transforms.size() == 1 && world && local && twist && imu &&
               tf->transforms[0].header.stamp == live.header.stamp &&
               world->header == live.header && local->header.stamp == live.header.stamp &&
               twist->header.stamp == live.header.stamp && imu->header.stamp == live.header.stamp;
      }));
  EXPECT_EQ(tf->transforms[0].child_frame_id, "boxcar/base_link");
  EXPECT_EQ(tf->transforms[0].transform.rotation, live.boxcar.pose.orientation);
  EXPECT_EQ(world->pose, live.boxcar.pose);
  EXPECT_EQ(world->header.frame_id, "T0");
  EXPECT_NEAR(world->pose.position.z - local->pose.pose.position.z, .0096, 1e-12);
  EXPECT_LT(
      cv::norm(Transform(live.boxcar).matrix - (scene.Joint(1) * Transform(local->pose)).matrix),
      1e-12);
  EXPECT_EQ(local->header.frame_id, "J1");
  EXPECT_EQ(local->pose, live.boxcar_j1);
  EXPECT_EQ(imu->orientation, world->pose.orientation);
  EXPECT_EQ(imu->orientation_covariance[0], live.boxcar.covariance[21]);
  EXPECT_DOUBLE_EQ(twist->twist.twist.linear.x, current->velocity_mps);
  EXPECT_DOUBLE_EQ(twist->twist.covariance[0], current->covariance[3]);
  EXPECT_DOUBLE_EQ(live.track.position_m, current->position_m);
  EXPECT_EQ(live.track.covariance, current->covariance);
  EXPECT_FALSE(SceneAt(exposure - 80000000).boxcar_valid);
  EXPECT_TRUE(SceneAt(exposure - 40000000, true).boxcar_valid);
  EXPECT_FALSE(SceneAt(exposure, true).boxcar_valid);
  Tick(1100);
  EXPECT_FALSE(SceneAt(now).boxcar_valid);
  for (int t : {1150, 1190, 1230})
    ASSERT_NO_FATAL_FAILURE(Feed(t));
  EXPECT_TRUE(SceneAt(now).boxcar_valid);
  Tick(-100);
  EXPECT_FALSE(SceneAt(exposure).boxcar_valid);
  EXPECT_FALSE(SceneAt(exposure - 40000000, true).boxcar_valid);
  for (int t : {0, 40, 80})
    ASSERT_NO_FATAL_FAILURE(Feed(t));
  EXPECT_TRUE(SceneAt(now).boxcar_valid);
}

TEST_F(Production, DeskSnapshotUsesTheCausalSceneAtRegistration)
{
  auto desk = node->create_publisher<Camera>("/oasis/desk/pose", 5);
  std::vector<Camera> cars;
  auto snapshots = node->create_subscription<Camera>(
      "/oasis/desk/boxcar_pose", 5, [&](const Camera& msg) { cars.push_back(msg); });
  ASSERT_NO_FATAL_FAILURE(Start(true));
  ASSERT_TRUE(
      Spin([&] { return desk->get_subscription_count() && snapshots->get_publisher_count(); }));
  for (int t : {0, 40, 80, 120})
    ASSERT_NO_FATAL_FAILURE(Feed(t));
  Tick(330);
  Camera frame = pose;
  frame.header.frame_id = "T0";
  // Before acquisition, then between two updates
  frame.header.stamp = rclcpp::Time(now - 290000000);
  desk->publish(frame);
  frame.header.stamp = rclcpp::Time(now - 230000000);
  desk->publish(frame);
  ASSERT_TRUE(Spin([&] { return !cars.empty(); }));
  ASSERT_EQ(cars.size(), 1u);
  EXPECT_EQ(cars.front().header, frame.header);
  const auto sceneAtFrame = SceneAt(now - 230000000);
  ASSERT_TRUE(sceneAtFrame.boxcar_valid);
  EXPECT_EQ(cars.front().pose, sceneAtFrame.boxcar);
}

TEST_F(Production, LegacyCannotAcquireFromChangedDepth)
{
  ASSERT_NO_FATAL_FAILURE(Start(false));
  for (int t : {0, 40, 80, 120})
    ASSERT_NO_FATAL_FAILURE(Feed(t));
  EXPECT_FALSE(SceneAt(now).boxcar_valid);
  EXPECT_FALSE(current || direct);
}

TEST_F(Production, MissingBackgroundAndInvalidPose)
{
  ASSERT_NO_FATAL_FAILURE(Start(true, true));
  const auto valid = pose;
  pose.pose.covariance[0] = -1;
  pose.header.stamp = rclcpp::Time(now);
  camera->publish(pose);
  EXPECT_FALSE(SceneAt(now).hallway_valid);
  pose = valid;
  for (int t : {40, 80, 120})
    ASSERT_NO_FATAL_FAILURE(Feed(t));
  EXPECT_TRUE(SceneAt(now).hallway_valid);
  EXPECT_FALSE(SceneAt(now).boxcar_valid);
  EXPECT_FALSE(current || direct);
}

TEST_F(Production, MovedMountCannotSeed)
{
  ASSERT_NO_FATAL_FAILURE(Start(true));
  const auto valid = pose;
  pose.pose.pose.position.x += .1;
  for (int t : {0, 40, 80})
    ASSERT_NO_FATAL_FAILURE(Feed(t));
  EXPECT_FALSE(SceneAt(now).boxcar_valid);
  pose = valid;
  for (int t : {120, 160, 200})
    ASSERT_NO_FATAL_FAILURE(Feed(t));
  EXPECT_TRUE(SceneAt(now).boxcar_valid);
}
TEST_F(Production, NativeShadowLeavesLiveStateUntouched)
{
  using Packet = oasis_msgs::msg::OpticalMeasurement;
  native = true;
  ASSERT_NO_FATAL_FAILURE(Start(true));
  auto qos = rclcpp::SensorDataQoS();
  auto pub = node->create_publisher<Packet>("/oasis/boxcar/optical/native", qos);
  std::vector<std::string> results;
  auto sub = node->create_subscription<Text>("/oasis/boxcar/optical/native_shadow", qos,
                                             [&](const Text& m)
                                             {
                                               if (m.data.starts_with("native "))
                                                 results.push_back(m.data);
                                             });
  ASSERT_TRUE(Spin([&] { return sub->get_publisher_count() && pub->get_subscription_count(); }));
  Tick(100);
  Packet p;
  p.version = p.VERSION;
  p.source_bit = p.HALLWAY;
  p.generation = 42;
  p.native = p.registered = p.supported = true;
  p.status = p.OBSERVED;
  p.track_sha256 = std::string(64, 'b');
  p.calibration = std::string(64, 'a');
  p.publisher_id = p.detector = p.registration_id = "fixture";
  p.clock_id = "test";
  p.exposure_ns = p.sensor_ns = now - 50000000;
  p.done_ns = p.received_ns = now;
  p.revision = 1;
  p.digest = std::string(64, 'c');
  p.candidates.resize(1);
  auto& c = p.candidates.front();
  c.s_m = .164;
  c.shared_m = .012;
  c.support = 1.;
  c.score = .9;
  c.scale_m = .02;
  c.variance_m2 = .0004;
  pub->publish(p);
  ASSERT_TRUE(Spin([&] { return results.size() == 1; }));
  EXPECT_NE(results.back().find(" exact "), std::string::npos);
  pub->publish(p);
  ASSERT_TRUE(Spin([&] { return results.size() == 2; }));
  EXPECT_NE(results.back().find(" duplicate "), std::string::npos);
  p.status = p.RETRACT;
  p.parent = p.digest;
  p.digest = std::string(64, 'd');
  ++p.revision;
  pub->publish(p);
  ASSERT_TRUE(Spin([&] { return results.size() == 3; }));
  EXPECT_TRUE(results.back().ends_with("withdrawn"));
  EXPECT_FALSE(SceneAt(now).boxcar_valid);
}
} // namespace
