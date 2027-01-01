/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "depth/metric.hpp"
#include "ros/camera_history.hpp"
#include "train/messages.hpp"
#include "train/metric.hpp"
#include "train/native_wire.hpp"

#include <chrono>
#include <filesystem>
#include <sstream>
#include <thread>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#ifdef OASIS_BOUNDED_SHADOW
#include <oasis_msgs/msg/optical_measurement.hpp>
#endif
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

  bool metric{}, native{}, live{};
  void Start(bool promoted, bool missing = false)
  {
    rclcpp::NodeOptions options;
    if (metric)
    {
      options.append_parameter_override("depth_transport", std::string("metric_qhd_v1"));
      depth = node->create_publisher<Depth>("/oasis/hallway/qhd/image_depth_rect/metric_qhd_v1", 5);
    }
    if (live)
    {
      options.append_parameter_override("native_color", std::string("primary"));
      options.append_parameter_override("native_color_calibration", std::string(64, 'a'));
      options.append_parameter_override("native_track", std::string(64, 'b'));
      options.append_parameter_override("native_geometry", std::string(64, 'c'));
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
  using State = OASIS::ROOM::State;
  auto falcon = node->create_publisher<State>("/oasis/falcon/localization", 5);
  auto map = node->create_publisher<Camera>("/oasis/world/j1", OASIS::LOCALIZATION::MapQuality());
  ASSERT_NO_FATAL_FAILURE(Start(false));
  ASSERT_TRUE(
      Spin([&] { return falcon->get_subscription_count() == 1 && map->get_subscription_count(); }));
  pose.header.stamp = rclcpp::Time(now);
  map->publish(pose);
  executor.spin_all(1s);
  State row;
  row.camera = "falcon";
  row.header = pose.header;
  row.pose = pose.pose;
  row.status = State::MEASURED;
  row.observation = row.map_revision = row.generation = row.published = pose.header.stamp;
  row.valid_until = rclcpp::Time(now + 135'000'000);
  falcon->publish(row);
  executor.spin_all(1s);
  const auto reply = SceneAt(now);
  ASSERT_TRUE(reply.falcon_valid);
  EXPECT_EQ(reply.falcon_observation, pose.header);
  EXPECT_EQ(reply.falcon, pose.pose);
  Tick(135);
  EXPECT_TRUE(SceneAt(now).falcon_valid);
  Tick(136);
  EXPECT_FALSE(SceneAt(now).falcon_valid);
}

TEST_F(Production, StationGridJoinsOnlyItsOwnExposureAndCannotReplaceTheMount)
{
  using namespace OASIS::ROOM;
  using State = OASIS::ROOM::State;
  auto map = node->create_publisher<Camera>("/oasis/world/j1", OASIS::LOCALIZATION::MapQuality());
  auto station = node->create_publisher<State>("/oasis/station/localization", 10);
  auto contact = node->create_publisher<Text>("/station/optical/contact", rclcpp::SensorDataQoS());
  auto client = node->create_client<Cameras>("/oasis/world/cameras_at");
  ASSERT_NO_FATAL_FAILURE(Start(false));
  ASSERT_TRUE(Spin(
      [&]
      {
        return client->service_is_ready() && map->get_subscription_count() &&
               station->get_subscription_count() && contact->get_subscription_count();
      }));
  pose.header.stamp = rclcpp::Time(now);
  map->publish(pose);
  executor.spin_all(1s);
  State row;
  row.header = pose.header;
  row.map_revision = row.generation = row.observation = row.published = pose.header.stamp;
  row.status = State::MOUNT;
  row.camera = "station";
  row.pose = pose.pose;
  row.valid_until = rclcpp::Time(now + 135'000'000);
  station->publish(row);
  executor.spin_all(1s);
  auto snapshot = [&]
  {
    auto req = std::make_shared<Cameras::Request>();
    req->exposure = row.header.stamp;
    auto reply = client->async_send_request(req);
    if (!Spin([&] { return reply.wait_for(0s) == std::future_status::ready; }))
      throw std::runtime_error("Room request timed out");
    const auto rows = reply.get()->cameras;
    for (size_t i = 0; i < rows.size(); ++i)
    {
      EXPECT_EQ(rows[i].camera, NAMES[i]);
      if (i != 4)
        EXPECT_EQ(rows[i].status, State::UNAVAILABLE);
    }
    return rows[4];
  };
  EXPECT_EQ(snapshot().status, State::MOUNT);
  const auto t = now;
  Tick(45);
  nlohmann::json grid = {{"schema", "oasis.station.optical/1"},
                         {"camera", "station"},
                         {"source", "native"},
                         {"exposure_ns", t},
                         {"done_ns", t + 1},
                         {"sensor_ns", 2200},
                         {"generation", 3},
                         {"sequence", 12},
                         {"revision", 1},
                         {"parent", nullptr},
                         {"detector", "test"},
                         {"calibration", std::string(64, 'a')},
                         {"status", "grid"},
                         {"grid_median_px", 3.8},
                         {"grid_max_px", 4.78},
                         {"grid_contrast", -111.}};
  const auto send = [&]
  {
    Text raw;
    raw.data = grid.dump();
    contact->publish(raw);
    executor.spin_all(1s);
  };
  send();
  auto measured = snapshot();
  EXPECT_EQ(measured.station_grid, State::GRID_CONFLICT);
  EXPECT_EQ(measured.station_evidence, grid.dump());
  EXPECT_EQ(measured.pose, pose.pose);
  EXPECT_EQ(SceneAt(t).station, pose.pose);
  auto first = row;
  station->publish(first);
  executor.spin_all(1s);
  EXPECT_EQ(snapshot().received, measured.received);
  row.status = State::PREDICTED;
  row.published = row.header.stamp = rclcpp::Time(now);
  station->publish(row);
  executor.spin_all(1s);
  auto unknown = snapshot();
  EXPECT_EQ(unknown.station_grid, State::GRID_UNKNOWN);
  EXPECT_EQ(unknown.status, State::UNAVAILABLE);
  grid["exposure_ns"] = now;
  grid["done_ns"] = now + 1;
  grid["sequence"] = 13;
  grid["grid_median_px"] = .3;
  grid["grid_max_px"] = 1.4;
  grid["grid_contrast"] = 50;
  grid["status"] = "missing";
  Tick(65);
  send();
  EXPECT_EQ(snapshot().status, State::PREDICTED);
  grid["grid_contrast"] = 51;
  send();
  EXPECT_EQ(snapshot().status, State::UNAVAILABLE);
  EXPECT_TRUE(snapshot().station_evidence.empty());
  // A late, same-stamp withdrawal must survive an old valid retransmit.
  row = first;
  OASIS::ROOM::History::Withdraw(row);
  station->publish(row);
  station->publish(first);
  executor.spin_all(1s);
  EXPECT_EQ(snapshot().status, State::UNAVAILABLE);
  EXPECT_EQ(SceneAt(t).station, OASIS::TRAIN::Pose{});
}

TEST(CameraHistory, DelayedMeasurementsCoverTransportButMissesEndTheInterval)
{
  using namespace OASIS::ROOM;
  using State = OASIS::ROOM::State;
  OASIS::ROOM::History history;
  State row;
  row.header.frame_id = BASE_FRAME;
  row.header.stamp = row.published = row.observation = row.generation = row.map_revision =
      rclcpp::Time(10, 0);
  const auto t = Ns(row.header.stamp);
  row.received = rclcpp::Time(t + 236'000'000);
  row.status = State::MEASURED;
  row.pose = Distribution(cv::Affine3d::Identity(), cv::Matx33d::eye() * .1, .01);
  history.Map(row.map_revision);
  for (const std::string camera : {"desk", "satellite", "falcon", "hallway"})
  {
    row.camera = camera;
    const auto age = OASIS::LOCALIZATION::ProjectionCoverage(camera, true);
    row.valid_until = rclcpp::Time(t + age);
    ASSERT_TRUE(history.Add(row));
    EXPECT_EQ(history.At(camera, t + age).status, State::PREDICTED);
    EXPECT_EQ(history.At(camera, t + age + 1).status, State::UNAVAILABLE);
    if (camera != "hallway")
      EXPECT_EQ(history.At(camera, t + 210'000'000).status, State::PREDICTED);
    auto miss = row;
    miss.published = miss.header.stamp = rclcpp::Time(t + 60'000'000);
    miss.status = State::UNAVAILABLE;
    ASSERT_TRUE(history.Add(miss));
    EXPECT_EQ(history.At(camera, t + 80'000'000).status, State::UNAVAILABLE);
  }
}

TEST(CameraHistory, SourceAgeCovarianceWithdrawalAndMapChange)
{
  using namespace OASIS::ROOM;
  using State = OASIS::ROOM::State;
  OASIS::ROOM::History history;
  State row;
  row.header.frame_id = BASE_FRAME;
  row.header.stamp = row.published = row.received = row.inertial = rclcpp::Time(20, 0);
  row.observation = row.generation = row.map_revision = rclcpp::Time(10, 0);
  row.valid_until = rclcpp::Time(20, 135000000);
  row.status = State::STATIONARY;
  row.camera = "hallway";
  row.pose = Distribution(cv::Affine3d::Identity(), cv::Matx33d::eye() * .1, .01);
  EXPECT_FALSE(history.Add(row));
  history.Map(row.map_revision);
  ASSERT_TRUE(history.Add(row));
  const auto t = Ns(row.header.stamp);
  EXPECT_EQ(history.At("hallway", t - 1).status, State::UNAVAILABLE);
  const auto held = history.At("hallway", t + 100'000'000);
  EXPECT_EQ(held.observation, row.observation);
  EXPECT_EQ(held.status, State::STATIONARY);
  EXPECT_NEAR(held.pose.covariance[0] - row.pose.covariance[0], .0201, 1e-8);
  EXPECT_EQ(history.At("hallway", t + 135'000'001).status, State::UNAVAILABLE);
  State bad = row;
  bad.header.stamp = bad.published = bad.received = rclcpp::Time(t + 1);
  bad.pose.covariance[0] = -1;
  ASSERT_TRUE(history.Add(bad));
  EXPECT_EQ(history.At("hallway", t + 1).status, State::UNAVAILABLE);
  EXPECT_FALSE(history.Add(row));
  history.Map(rclcpp::Time(21, 0));
  EXPECT_FALSE(history.Add(row));
  EXPECT_EQ(history.At("hallway", t).status, State::UNAVAILABLE);
}

TEST_F(Production, StationLensFollowsOnlyTheExactT0Registration)
{
  using Image = sensor_msgs::msg::Image;
  using Room = OASIS::ROOM::State;
  auto station = node->create_publisher<Room>("/oasis/station/localization", 10);
  auto map = node->create_publisher<Camera>("/oasis/world/j1", OASIS::LOCALIZATION::MapQuality());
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
        return map->get_subscription_count() && station->get_subscription_count() &&
               poses->get_subscription_count() && video->get_subscription_count() &&
               cal->get_subscription_count() && trace->get_publisher_count();
      }));
  // Let Collect enable per-exposure diagnostics
  ASSERT_NO_FATAL_FAILURE(Feed(0));
  rows.clear();
  pose.header.frame_id = "T0";
  const auto revision = pose.header.stamp = rclcpp::Time(now);
  map->publish(pose);
  executor.spin_all(1s);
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
    if (i == 3)
    {
      // Lose mount_pose. The exact measured room path alone must wake
      // the Station worker, without promoting a grid to train authority.
      Room c;
      c.camera = "station";
      c.map_revision = c.generation = revision;
      c.observation = c.published = c.header.stamp = pose.header.stamp;
      c.header.frame_id = "T0";
      c.valid_until = rclcpp::Time(now + 135000000);
      c.pose = pose.pose;
      c.status = Room::MOUNT;
      station->publish(c);
    }
    else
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
  EXPECT_FALSE(SceneAt(now).hallway_valid) << "Raw tracking inputs cannot publish a room pose";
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
#ifdef OASIS_BOUNDED_SHADOW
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
#endif

nlohmann::json Contact(int64_t ns)
{
  using J = nlohmann::json;
  J peak = {{"s_m", .164},      {"scale_m", .032}, {"variance_m2", .001024}, {"score", .95},
            {"shared_m", .012}, {"support", 1.},   {"common_id", "pose"}};
  return {{"schema", "oasis.hallway.optical/1"},
          {"camera", "hallway"},
          {"sensor", "color"},
          {"source", "native"},
          {"source_id", 2},
          {"clock", "ROS Unix SDK acquisition"},
          {"generation", 41},
          {"publisher", "color"},
          {"detector", "2i2-hallway-1"},
          {"frame", "T0"},
          {"calibration", std::string(64, 'a')},
          {"track_sha256", std::string(64, 'b')},
          {"geometry_sha256", std::string(64, 'c')},
          {"status", "observed"},
          {"support", true},
          {"exposure_ns", ns},
          {"sensor_ns", ns},
          {"sequence", 9},
          {"revision", 1},
          {"parent", nullptr},
          {"done_ns", ns + 2000000},
          {"candidates", J::array({peak})},
          {"registration",
           {{"valid", true},
            {"provenance", "measured"},
            {"mount_state", 2},
            {"outcome", "published"},
            {"support_ns", ns},
            {"age_ns", 0},
            {"id", "pose"}}}};
}

TEST_F(Production, NativeColorArrivesBeforeVideoAndCannotDuplicate)
{
  live = true;
  ASSERT_NO_FATAL_FAILURE(Start(true));
  auto qos = rclcpp::SensorDataQoS();
  auto pub = node->create_publisher<Text>("/nas/optical/hallway", qos);
  std::vector<std::string> rows;
  auto sub = node->create_subscription<Text>("/oasis/boxcar/optical/native_delivery", qos,
                                             [&](const Text& m)
                                             {
                                               if (m.data.starts_with("contact "))
                                                 rows.push_back(m.data);
                                             });
  ASSERT_TRUE(Spin([&] { return pub->get_subscription_count() && sub->get_publisher_count(); }));
  Tick(100);
  const auto ns = now - 30000000;
  auto send = [&](nlohmann::json j)
  {
    Text msg;
    msg.data = j.dump();
    pub->publish(msg);
  };
  send(Contact(ns));
  ASSERT_TRUE(Spin([&] { return rows.size() == 1 && events && direct; }));
  EXPECT_EQ(rclcpp::Time(direct->header.stamp).nanoseconds(), ns);
  EXPECT_EQ(direct->cameras, 2);
  EXPECT_NE(rows.back().find(" exact 1 "), std::string::npos);
  EXPECT_TRUE(SceneAt(now).boxcar_valid);
  send(Contact(ns));
  ASSERT_TRUE(Spin([&] { return rows.size() == 2; }));
  EXPECT_NE(rows.back().find(" duplicate 0 "), std::string::npos);
  auto stale = Contact(ns + 1000000);
  stale["calibration"] = std::string(64, 'd');
  send(stale);
  ASSERT_TRUE(Spin([&] { return rows.size() == 3; }));
  EXPECT_NE(rows.back().find(" binding 0 "), std::string::npos);
  ASSERT_TRUE(tracker->set_parameter(rclcpp::Parameter("native_color", "shadow")).successful);
  auto restarted = Contact(ns + 2000000);
  restarted["generation"] = 42;
  send(restarted);
  ASSERT_TRUE(Spin([&] { return rows.size() == 4; }));
  EXPECT_NE(rows.back().find(" exact 0 "), std::string::npos);
  EXPECT_EQ(events, 1);
}

TEST(BoxcarEvidence, FullSurveyBinding)
{
  const Scene scene(SurveyPath());
  auto survey = RailSurvey(scene);
  const auto matches = [&]
  {
    return nlohmann::json::parse(MapSource("fixture", 10, scene, survey, {}))
        .at("survey_matches")
        .get<bool>();
  };
  survey.header.stamp.nanosec = 16;
  EXPECT_TRUE(matches());
  survey.center_covariance[1] += 1e-9;
  EXPECT_FALSE(matches());
}

TEST(BoxcarEvidence, ExactQueryAndExposure)
{
  const Scene scene(SurveyPath());
  const std::string identity = SceneIdentity(SurveyPath());
  ASSERT_EQ(identity.size(), 64u);
  State state;
  state.mean = {-0.002, .4};
  state.observedNs = 1798660012123456789LL;
  state.views = 3;
  state.cov = cv::Matx22d(.0004, -.0001, -.0001, .01);
  Query::Response reply;
  SetCar(reply, scene, state);
  const auto ns = state.observedNs + 100001;
  const auto data = nlohmann::json::parse(StateEvidence(identity, ns, state, reply.boxcar));
  EXPECT_EQ(data.at("query_ns"), ns);
  EXPECT_EQ(data.at("observed_ns"), state.observedNs);
  EXPECT_EQ(data.at("installation"), identity);
  EXPECT_EQ(data.at("state").at(0), -.002);
  EXPECT_EQ(data.at("covariance").at(1), -.0001);
  EXPECT_EQ(data.at("legacy_covariance"), reply.boxcar.covariance);
  EXPECT_TRUE(data.at("absolute_covariance").is_null());
  EXPECT_GT(reply.track.position_m, 0);
}

TEST(NativeContactWire, ClockIdentityAndBackground)
{
  const int64_t ns = 1798524701000000123;
  auto j = Contact(ns);
  auto parse = [&] { return ReadContact(j.dump(), 10, "writer", ns + 30000000); };
  EXPECT_EQ(parse().update.event.ns, ns);
  EXPECT_THROW(ReadContact(j.dump(), 16, "writer", ns + 30000000), std::invalid_argument);
  EXPECT_THROW(ReadContact("{\"source_id\":8," + j.dump().substr(1), 10, "w", ns + 30000000),
               std::invalid_argument);
  j["exposure_ns"] = double(ns);
  EXPECT_THROW(parse(), std::invalid_argument);
  j = Contact(ns);
  j["sensor"] = "depth";
  j["source_id"] = 8;
  j["background_sha256"] = std::string(64, 'd');
  j["changed_available"] = false;
  j["background_pose_ns"] = 0;
  j["corridor_u8"] = "AAAA";
  auto missing = parse();
  EXPECT_TRUE(missing.update.withheld);
  EXPECT_FALSE(missing.update.withdrawn);
  EXPECT_EQ(missing.update.event.count, 0);
  j["corridor_u8"] = "A!";
  EXPECT_THROW(parse(), std::invalid_argument);
}

TEST(NativeContactWire, RestartRequiresNewerGenerationAndExposure)
{
  NativeLifetime history;
  auto u = ReadContact(Contact(1000).dump(), 2, "a", 5000000).update;
  EXPECT_TRUE(history.Admit(u));
  u.epoch.publisher = "b";
  EXPECT_FALSE(history.Admit(u));
  ++u.epoch.generation;
  EXPECT_FALSE(history.Admit(u));
  ++u.event.ns;
  EXPECT_TRUE(history.Admit(u));
  --u.epoch.generation;
  ++u.event.ns;
  EXPECT_FALSE(history.Admit(u));
}
} // namespace
