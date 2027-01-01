/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/guide_calibration.hpp"
#include "ros/landmarks.hpp"
#include "ros/station_grid.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <ament_index_cpp/has_resource.hpp>
#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <gtest/gtest.h>
#include <oasis_msgs/msg/combined_pose_array.hpp>
#include <oasis_msgs/msg/pose_landmarks_array.hpp>
#include <oasis_msgs/srv/scene_at.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/component_manager.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace
{
using Image = sensor_msgs::msg::Image;
using Poses = oasis_msgs::msg::PoseLandmarksArray;
using namespace std::chrono_literals;

class DepthPoseRendererTest : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  virtual bool Hallway() const { return false; }
  virtual bool Desk() const { return false; }
  virtual bool Satellite() const { return false; }
  virtual bool Station() const { return false; }
  virtual bool Annotate() const { return false; }
  virtual bool ConfirmNewPose() const { return false; }

  void SetUp() override
  {
    const auto resources = m_manager.get_component_resources("oasis_visualization");
    const std::string plugin = Annotate() ? "oasis_visualization::ImageAnnotator"
                                          : "oasis_visualization::DepthPoseRenderer";
    const auto component =
        std::find_if(resources.begin(), resources.end(),
                     [&plugin](const auto& resource) { return resource.first == plugin; });
    ASSERT_NE(component, resources.end()) << plugin;
    const auto factory = m_manager.create_component_factory(*component);
    ASSERT_TRUE(factory);
    rclcpp::NodeOptions options;
    if (ConfirmNewPose())
    {
      options.append_parameter_override("confirm_new_pose", true);
      options.append_parameter_override("max_pose_age_ms", 300);
      options.append_parameter_override("presentation_delay_ms", 100);
    }
    options.use_intra_process_comms(true);
    if (Hallway())
    {
      options.append_parameter_override("scene_view", std::string("hallway"));
      options.append_parameter_override("presentation_delay_ms", 0);
      options.arguments({"--ros-args",
                         "-r",
                         "__ns:=/depth_pose_test",
                         "-r",
                         "/oasis/hallway/optical_pose:=optical_pose",
                         "-r",
                         "/oasis/hallway/imu:=imu",
                         "-r",
                         "/oasis/falcon/pose:=falcon_pose",
                         "-r",
                         "/oasis/world/desks:=desks",
                         "-r",
                         "/oasis/scene_at:=scene_at",
                         "-r",
                         "/oasis/desk/pose:=desk_pose",
                         "-r",
                         "/oasis/desk/hd/camera_info:=desk_info",
                         "-r",
                         "/oasis/satellite/pose:=satellite_pose",
                         "-r",
                         "/oasis/satellite/hd/camera_info:=satellite_info"});
    }
    else if (Station())
    {
      options.append_parameter_override("scene_view", std::string("station"));
      options.append_parameter_override("presentation_delay_ms", 67);
      options.arguments({"--ros-args", "-r", "__ns:=/depth_pose_test", "-r",
                         "/oasis/station/mount_pose:=station_pose", "-r",
                         "/oasis/station/predicted_pose:=station_prediction", "-r",
                         "/oasis/scene_at:=scene_at", "-r",
                         "/oasis/station/checkerboard_detection:=grid", "-r",
                         "/oasis/world/checkerboard:=board"});
    }
    else if (Satellite())
    {
      options.append_parameter_override("scene_view", std::string("satellite"));
      options.append_parameter_override("confirm_new_pose", true);
      options.append_parameter_override("max_pose_age_ms", 400);
      options.arguments({"--ros-args", "-r", "__ns:=/depth_pose_test", "-r",
                         "/oasis/satellite/pose:=satellite_pose", "-r",
                         "/oasis/scene_at:=scene_at"});
    }
    else if (Desk())
    {
      options.append_parameter_override("scene_view", std::string("desk"));
      options.arguments({"--ros-args", "-r", "__ns:=/depth_pose_test", "-r",
                         "/oasis/desk/pose:=desk_pose", "-r", "/oasis/scene_at:=scene_at", "-r",
                         "/oasis/desk/boxcar_pose:=desk_car"});
    }
    else
      options.arguments({"--ros-args", "-r", "__ns:=/depth_pose_test"});
    m_renderer = factory->create_node_instance(options);
    m_executor.add_node(m_renderer.get_node_base_interface());
    m_executor.add_node(m_camera);
    m_images = m_camera->create_publisher<Image>("image", rclcpp::QoS(1).best_effort());
    m_poses = m_camera->create_publisher<Poses>("pose_landmarks", 1);
  }

  template<typename Predicate>
  bool SpinUntil(Predicate ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + 4s;
    do
    {
      m_executor.spin_some();
      if (ready())
        return true;
      std::this_thread::sleep_for(2ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }

  void Connect()
  {
    m_output = m_camera->create_subscription<Image>(Annotate() ? "annotated" : "pose_image", 1,
                                                    [this](Image::ConstSharedPtr image)
                                                    { m_rendered = std::move(image); });
    ASSERT_TRUE(SpinUntil(
        [this]
        {
          return m_images->get_intra_process_subscription_count() == 1 &&
                 m_poses->get_intra_process_subscription_count() == 1;
        }));
  }

  void Pose(unsigned ms, const std::string& frame, bool visible = true, float x = 0.25f)
  {
    auto msg = std::make_unique<Poses>();
    msg->header.frame_id = frame;
    msg->header.stamp.nanosec = ms * 1000000;
    if (visible)
    {
      auto& joints = msg->poses.emplace_back().landmarks;
      joints.resize(2);
      joints[0].x = x;
      joints[0].y = 0.5f;
      joints[1].x = 0.75f;
      joints[1].y = 0.5f;
    }
    m_poses->publish(std::move(msg));
    // Drain discovery notifications and the newly ready intra-process callback
    m_executor.spin_all(1s);
  }

  static Image::UniquePtr MakeFrame(unsigned ms)
  {
    auto msg = std::make_unique<Image>();
    msg->header.frame_id = "optical";
    msg->header.stamp.nanosec = ms * 1000000;
    msg->encoding = "bgr8";
    msg->height = 33;
    msg->width = 65;
    msg->step = 200;
    msg->data.assign(msg->height * msg->step, 23);
    return msg;
  }

  void Frame(unsigned ms, bool skeleton)
  {
    SCOPED_TRACE(ms);
    auto msg = MakeFrame(ms);
    const auto header = msg->header;
    const auto* pixels = msg->data.data();
    m_rendered.reset();
    m_images->publish(std::move(msg));
    ASSERT_TRUE(SpinUntil([this] { return m_rendered != nullptr; }));
    EXPECT_EQ(m_rendered->header, header);
    EXPECT_EQ(m_rendered->encoding, "bgr8");
    if (m_images->get_intra_process_subscription_count() == 1)
      EXPECT_EQ(m_rendered->data.data(), pixels) << "Sole intra-process owner can draw in place";
    const size_t joint = 16 * m_rendered->step + 16 * 3;
    const size_t limb = 16 * m_rendered->step + 32 * 3;
    if (skeleton)
    {
      EXPECT_EQ(m_rendered->data.at(joint), 0);
      EXPECT_EQ(m_rendered->data.at(joint + 1), 138);
      EXPECT_EQ(m_rendered->data.at(joint + 2), 255);
      EXPECT_EQ(m_rendered->data.at(limb), 255);
      EXPECT_EQ(m_rendered->data.at(limb + 1), 255);
      EXPECT_EQ(m_rendered->data.at(limb + 2), 255);
      EXPECT_EQ(m_rendered->data.at(limb + 2 * m_rendered->step), 255)
          << "The white limb must extend at least two pixels either side of its center";
      EXPECT_EQ(m_rendered->data.at(limb - 2 * m_rendered->step), 255);
      EXPECT_EQ(m_rendered->data.back(), 23);
    }
    else
      EXPECT_TRUE(std::all_of(m_rendered->data.begin(), m_rendered->data.end(),
                              [](auto v) { return v == 23; }));
  }

  rclcpp_components::ComponentManager m_manager;
  rclcpp_components::NodeInstanceWrapper m_renderer;
  std::shared_ptr<rclcpp::Node> m_camera = std::make_shared<rclcpp::Node>(
      "camera", "/depth_pose_test", rclcpp::NodeOptions().use_intra_process_comms(true));
  rclcpp::executors::SingleThreadedExecutor m_executor;
  rclcpp::Publisher<Image>::SharedPtr m_images;
  rclcpp::Publisher<Poses>::SharedPtr m_poses;
  rclcpp::Subscription<Image>::SharedPtr m_output;
  Image::ConstSharedPtr m_rendered;
};

class ImageAnnotatorTest : public DepthPoseRendererTest
{
  bool Annotate() const override { return true; }
};

TEST(GuideCalibration, AcceptsOnlyNativeColourModelsOnTheExpectedGrid)
{
  using namespace OASIS::TRAIN;
  sensor_msgs::msg::CameraInfo info;
  info.width = 1920;
  info.height = 1080;
  info.header.frame_id = "camera_link";
  info.k = {832., 0., 959., 0., 831., 548., 0., 0., 1.};
  info.distortion_model = "equidistant";
  info.d = {.028, 1.209, -1.273, .347};
  info.r = {1., 0., 0., 0., 1., 0., 0., 0., 1.};
  const auto native = ReadFalconLens(info);
  ASSERT_TRUE(native);
  EXPECT_EQ(native->k, cv::Matx33d(info.k.data()));
  EXPECT_EQ(native->r, cv::Matx33d::eye());
  EXPECT_EQ(native->d, cv::Vec4d(info.d.data()));
  info.roi.x_offset = 1;
  EXPECT_FALSE(ReadFalconLens(info));
  info.roi.x_offset = 0;
  info.header.frame_id = "kinect2_rgb_optical_frame";
  EXPECT_FALSE(ReadFalconLens(info));
  info.distortion_model = "plumb_bob";
  EXPECT_FALSE(ReadHallwayDistortion(info));
  info.d = {.00991, .00406, -.00055, .00097, -.01218};
  ASSERT_TRUE(ReadHallwayDistortion(info));
  EXPECT_EQ(*ReadHallwayDistortion(info), PlumbBob(info.d.data()));
  info.width = 960;
  EXPECT_FALSE(ReadHallwayDistortion(info));
  info.width = 1920;
  info.d[0] = NAN;
  EXPECT_FALSE(ReadHallwayDistortion(info));
}

class HallwayRendererTest : public ImageAnnotatorTest
{
  bool Hallway() const override { return true; }
};

TEST_F(HallwayRendererTest, HoldsAQuietPairThroughMissingSceneAndBlankFrames)
{
  using namespace OASIS::TRAIN;
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
  using Imu = sensor_msgs::msg::Imu;
  using View = geometry_msgs::msg::PoseStamped;
  const Scene scene(SurveyPath());
  const auto qos = rclcpp::SensorDataQoS();
  const auto imu = m_camera->create_publisher<Imu>("imu", qos);
  const auto tags = m_camera->create_publisher<Tags>("apriltags", qos);
  View::ConstSharedPtr eye;
  auto views = m_camera->create_subscription<View>("image_annotator/view/pose", qos,
                                                   [&](View::ConstSharedPtr msg) { eye = msg; });
  // The tracker can lack the very pair solved locally by the display
  auto service = m_camera->create_service<Query>(
      "scene_at",
      [](Query::Request::SharedPtr request, Query::Response::SharedPtr reply)
      {
        reply->header = request->exposure;
        reply->header.frame_id = BASE_FRAME;
        reply->hallway_valid = false;
      });
  Connect();
  ASSERT_TRUE(SpinUntil(
      [&]
      {
        return imu->get_intra_process_subscription_count() == 1 &&
               tags->get_intra_process_subscription_count() == 1 &&
               views->get_publisher_count() == 1;
      }));
  const auto header = [](int ms)
  {
    std_msgs::msg::Header h;
    h.frame_id = "kinect2_rgb_optical_frame";
    h.stamp = rclcpp::Time(int64_t(ms) * 1000000);
    return h;
  };
  auto force = [&](int ms, double x)
  {
    Imu m;
    m.header = header(ms);
    m.linear_acceleration.x = x;
    m.linear_acceleration.y = -9.8;
    m.linear_acceleration_covariance[0] = m.linear_acceleration_covariance[4] =
        m.linear_acceleration_covariance[8] = 1.;
    imu->publish(m);
    m_executor.spin_all(1s);
  };
  auto render = [&](int ms, const cv::Affine3d* detected, const cv::Affine3d* expected)
  {
    SCOPED_TRACE(ms);
    Tags msg;
    msg.header = header(ms);
    if (detected)
      for (int id : {5, 9})
      {
        auto& d = msg.detections.emplace_back();
        d.family = "tag36h11";
        d.id = id;
        const auto slot = scene.Find(d.family, d.id).value();
        for (size_t i = 0; i < 4; ++i)
        {
          const auto p =
              scene.hallwayK * (*detected * cv::Vec3d(scene.hallwayTags.ptr<double>(4 * slot + i)));
          d.corners[i].x = p[0] / p[2] + .5;
          d.corners[i].y = p[1] / p[2] + .5;
        }
      }
    tags->publish(msg);
    m_executor.spin_all(1s);
    auto frame = MakeFrame(0);
    frame->header = msg.header;
    frame->width = 1920;
    frame->height = 1080;
    frame->step = 5760;
    frame->data.assign(frame->height * frame->step, 0);
    eye.reset();
    m_rendered.reset();
    m_images->publish(std::move(frame));
    ASSERT_TRUE(SpinUntil([&] { return m_rendered && (!expected || eye); }));
    ASSERT_EQ(m_rendered->header, msg.header);
    const auto ink = std::count_if(m_rendered->data.begin(), m_rendered->data.end(),
                                   [](auto x) { return x != 0; });
    if (!expected)
    {
      EXPECT_FALSE(eye);
      EXPECT_EQ(ink, 0);
      return;
    }
    EXPECT_GT(ink, 12000);
    ASSERT_EQ(eye->header.stamp, msg.header.stamp);
    const auto pose = OASIS::LOCALIZATION::ReadPose(eye->pose);
    ASSERT_TRUE(pose);
    EXPECT_LT(cv::norm(pose->inv().matrix - expected->matrix), 1e-4);
  };
  force(100, 0.);
  force(200, 0.);
  render(210, &scene.hallway, &scene.hallway);
  const auto moved = cv::Affine3d(cv::Vec3d(0, .02, 0), cv::Vec3d()) * scene.hallway;
  render(277, &moved, &moved);
  render(310, nullptr, &moved);
  for (int ms = 400; ms <= 1300; ms += 100)
    force(ms, 0.);
  render(1310, nullptr, &moved);
  force(1400, .8);
  render(1410, nullptr, nullptr);
  render(1477, &scene.hallway, &scene.hallway);
}

TEST_F(HallwayRendererTest, JoinsEachLaptopToItsOwnSourceExposure)
{
  using namespace OASIS::TRAIN;
  using OASIS::LOCALIZATION::Stamped;
  using Info = sensor_msgs::msg::CameraInfo;
  using V = cv::Vec3d;

  const Scene survey(SurveyPath());
  auto eye = m_camera->create_publisher<Stamped>("optical_pose", 5);
  auto desk = m_camera->create_publisher<Stamped>("desk_pose", 5);
  auto satellite = m_camera->create_publisher<Stamped>("satellite_pose", 5);
  auto deskInfo = m_camera->create_publisher<Info>("desk_info", 1);
  auto satelliteInfo = m_camera->create_publisher<Info>("satellite_info", 1);
  Connect();
  ASSERT_TRUE(SpinUntil(
      [&]
      {
        return eye->get_subscription_count() && desk->get_subscription_count() &&
               satellite->get_subscription_count() && deskInfo->get_subscription_count() &&
               satelliteInfo->get_subscription_count();
      }));

  auto observe = [&](unsigned ms, const cv::Affine3d& pose)
  {
    Stamped msg;
    msg.header.frame_id = BASE_FRAME;
    msg.header.stamp.nanosec = ms * 1000000;
    msg.pose = Distribution(pose, cv::Matx33d::eye() * .001, .01);
    return msg;
  };
  auto render = [&](unsigned ms, cv::Mat& result)
  {
    SCOPED_TRACE(ms);
    eye->publish(observe(ms, survey.hallway.inv()));
    m_executor.spin_all(1s);
    auto image = MakeFrame(ms);
    image->header.frame_id = "kinect2_rgb_optical_frame";
    image->width = 1920;
    image->height = 1080;
    image->step = 5760;
    image->data.assign(image->height * image->step, 0);
    m_rendered.reset();
    m_images->publish(std::move(image));
    ASSERT_TRUE(SpinUntil([&] { return m_rendered != nullptr; }));
    ASSERT_EQ(m_rendered->header.stamp.nanosec, ms * 1000000);
    ASSERT_EQ(m_rendered->data.size(), 1080u * 5760u);
    result.create(1080, 1920, CV_8UC3);
    std::copy(m_rendered->data.begin(), m_rendered->data.end(), result.data);
  };

  cv::Mat empty, deskOnly, body, both, frame;
  ASSERT_NO_FATAL_FAILURE(render(10, empty));
  // Separate halves of the registered HD image, looking back at the Kinect
  const auto left = survey.hallway.inv() * cv::Affine3d(V(0, 3., .2), V(-.6, -.2, 1.9));
  const auto right = survey.hallway.inv() * cv::Affine3d(V(0, 3.2, -.1), V(.6, -.2, 1.9));
  desk->publish(observe(20, left));
  Info info;
  info.header.frame_id = "desk_camera_optical_frame";
  info.header.stamp.nanosec = 20000000;
  info.width = 1920;
  info.height = 1080;
  info.distortion_model = "plumb_bob";
  info.d.resize(5);
  info.k = {1367.71, 0, 959.5, 0, 1367.71, 539.5, 0, 0, 1};
  auto deskLens = info;
  deskInfo->publish(deskLens);
  ASSERT_NO_FATAL_FAILURE(render(20, deskOnly));
  EXPECT_GT(cv::norm(empty, deskOnly, cv::NORM_INF), 0);

  satellite->publish(observe(100, right));
  info.header.frame_id = "satellite_camera_optical_frame";
  info.header.stamp.nanosec = 99000000;
  info.width = 1280;
  info.height = 720;
  info.k = {1164.37, 0, 639.5, 0, 1164.37, 359.5, 0, 0, 1};
  satelliteInfo->publish(info);
  ASSERT_NO_FATAL_FAILURE(render(100, body));
  EXPECT_GT(cv::norm(body, deskOnly, cv::NORM_INF), 0);
  info.header.stamp.nanosec = 100000000;
  satelliteInfo->publish(info);
  ASSERT_NO_FATAL_FAILURE(render(110, both));
  EXPECT_GT(cv::norm(body, both, cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(deskOnly.colRange(0, 960), both.colRange(0, 960), cv::NORM_INF), 0);

  // The interpolated pose still uses the earlier valid calibration.
  // At the next real sample the wrong optical frame hides only the guide.
  satellite->publish(observe(200, right));
  info.header.stamp.nanosec = 200000000;
  info.header.frame_id = "desk_camera_optical_frame";
  satelliteInfo->publish(info);
  ASSERT_NO_FATAL_FAILURE(render(150, frame));
  EXPECT_EQ(cv::norm(frame, both, cv::NORM_INF), 0);
  ASSERT_NO_FATAL_FAILURE(render(200, frame));
  EXPECT_EQ(cv::norm(frame, body, cv::NORM_INF), 0);

  info.header.frame_id = "satellite_camera_optical_frame";
  satelliteInfo->publish(info);
  // Invalid covariance cannot extend the 750 ms hold
  auto bad = observe(700, left);
  bad.pose.covariance[0] = -1;
  satellite->publish(bad);
  ASSERT_NO_FATAL_FAILURE(render(771, frame));
  EXPECT_EQ(cv::norm(frame.colRange(0, 960), empty.colRange(0, 960), cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(frame.colRange(960, 1920), both.colRange(960, 1920), cv::NORM_INF), 0);

  // Reacquire Desk at a new pose while Satellite reaches its own deadline
  desk->publish(observe(800, left * cv::Affine3d(V(.2, .1, .1), V(.08, 0, 0))));
  deskLens.header.stamp.nanosec = 800000000;
  deskInfo->publish(deskLens);
  cv::Mat moved;
  ASSERT_NO_FATAL_FAILURE(render(950, moved));
  EXPECT_GT(cv::norm(moved.colRange(0, 960), both.colRange(0, 960), cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(moved.colRange(960, 1920), both.colRange(960, 1920), cv::NORM_INF), 0);
  ASSERT_NO_FATAL_FAILURE(render(951, frame));
  EXPECT_EQ(cv::norm(frame.colRange(0, 960), moved.colRange(0, 960), cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(frame.colRange(960, 1920), empty.colRange(960, 1920), cv::NORM_INF), 0);

  // Rewinding the clock must not revive either original observation
  ASSERT_NO_FATAL_FAILURE(render(110, frame));
  EXPECT_EQ(cv::norm(frame, empty, cv::NORM_INF), 0);
}

TEST_F(HallwayRendererTest, KeepsLiveDesksThroughSceneTimeoutsWithoutReusingTheCar)
{
  using namespace OASIS::LOCALIZATION;
  using namespace OASIS::TRAIN;
  const Scene survey(SurveyPath());
  auto desks = m_camera->create_publisher<DeskMap>("desks", MapQuality());
  auto poses = m_camera->create_publisher<Stamped>("optical_pose", 5);
  Stamped camera;
  camera.header.frame_id = OASIS::TRAIN::BASE_FRAME;
  camera.pose = Distribution(survey.hallway.inv(), cv::Matx33d::eye() * .003, .025);
  auto falcon = m_camera->create_publisher<Stamped>("falcon_pose", 5);
  Stamped ship;
  ship.header.frame_id = BASE_FRAME;
  ship.pose =
      Distribution(survey.hallway.inv() * cv::Affine3d(cv::Vec3d(0, .8, 0), cv::Vec3d(0, -.3, 2.4)),
                   cv::Matx33d::eye() * .001, .01);
  bool valid = true, car = false, late = false, shipValid = false;
  auto service = m_camera->create_service<Query>(
      "scene_at",
      [&](Query::Request::SharedPtr request, Query::Response::SharedPtr reply)
      {
        if (late)
          std::this_thread::sleep_for(60ms);
        reply->header.frame_id = OASIS::TRAIN::BASE_FRAME;
        reply->header.stamp = request->exposure.stamp;
        reply->hallway_valid = valid;
        reply->hallway = camera.pose;
        reply->falcon_valid = shipValid;
        reply->falcon_observation = reply->header;
        reply->falcon = ship.pose;
        reply->boxcar_valid = car;
        reply->boxcar = Distribution(survey.Pose(.7), cv::Matx33d::zeros(), 0);
      });
  Connect();
  ASSERT_TRUE(SpinUntil([&] { return desks->get_subscription_count() == 1; }));
  desks->publish(DeskLandmarks(DESK_SURVEY));
  m_executor.spin_all(1s);

  auto render = [&](unsigned ms)
  {
    SCOPED_TRACE(ms);
    auto image = MakeFrame(ms);
    image->header.frame_id = "kinect2_rgb_optical_frame";
    image->width = 1920;
    image->height = 1080;
    image->step = 5760;
    image->data.assign(image->height * image->step, 0);
    // A changing background pixel must survive every render
    image->data.front() = static_cast<uint8_t>(ms);
    const auto header = image->header;
    m_rendered.reset();
    m_images->publish(std::move(image));
    ASSERT_TRUE(SpinUntil([&] { return m_rendered != nullptr; }));
    EXPECT_EQ(m_rendered->header, header);
    EXPECT_EQ(m_rendered->data.front(), static_cast<uint8_t>(ms));
  };
  const auto blank = [&]
  {
    return std::all_of(m_rendered->data.begin() + 1, m_rendered->data.end(),
                       [](auto c) { return !c; });
  };
  auto observe = [&](unsigned ms)
  {
    camera.header.stamp.nanosec = ms * 1000000;
    poses->publish(camera);
    m_executor.spin_all(1s);
  };

  ASSERT_NO_FATAL_FAILURE(render(100));
  ASSERT_FALSE(blank());
  const auto registered = m_rendered;
  const auto matches = [&]
  {
    return std::equal(registered->data.begin() + 1, registered->data.end(),
                      m_rendered->data.begin() + 1, m_rendered->data.end());
  };
  car = true;
  ASSERT_NO_FATAL_FAILURE(render(133));
  ASSERT_FALSE(matches());

  // Eight missed replies during a live pause, with fresh 15 Hz registration
  late = true;
  for (unsigned ms : {167, 234, 301, 368})
  {
    observe(ms - 12);
    for (auto frame : {ms, ms + 33})
    {
      ASSERT_NO_FATAL_FAILURE(render(frame));
      EXPECT_TRUE(matches()) << frame;
    }
  }
  // The last registration was at 356 ms. Neither a query nor a future
  // registration may renew it beyond the fixed camera's 135 ms limit.
  observe(520);
  ASSERT_NO_FATAL_FAILURE(render(491));
  EXPECT_TRUE(matches());
  ASSERT_NO_FATAL_FAILURE(render(492));
  EXPECT_TRUE(blank());
  const auto covariance = camera.pose.covariance;
  camera.pose.covariance.fill(0.);
  observe(525);
  ASSERT_NO_FATAL_FAILURE(render(526));
  EXPECT_TRUE(blank());
  camera.pose.covariance = covariance;
  observe(540);
  late = false;
  valid = false;
  car = false;
  ASSERT_NO_FATAL_FAILURE(render(550));
  EXPECT_TRUE(blank()) << "Respect an explicit invalid registration";
  valid = true;
  ASSERT_NO_FATAL_FAILURE(render(583));
  EXPECT_TRUE(matches());

  // The tracker may briefly miss its deadline while its optical stream
  // is healthy. The hull and amber guide must survive on those frames.
  shipValid = true;
  ASSERT_NO_FATAL_FAILURE(render(600));
  ASSERT_FALSE(matches());
  const auto visible = m_rendered;
  auto fix = [&](unsigned ms)
  {
    ship.header.stamp.nanosec = ms * 1000000;
    falcon->publish(ship);
    observe(ms);
  };
  late = true;
  fix(620);
  for (unsigned ms : {633, 666, 699, 732, 755})
  {
    ASSERT_NO_FATAL_FAILURE(render(ms));
    EXPECT_TRUE(
        std::equal(visible->data.begin() + 1, visible->data.end(), m_rendered->data.begin() + 1))
        << ms;
  }
  observe(754);
  fix(770);
  ASSERT_NO_FATAL_FAILURE(render(756));
  EXPECT_TRUE(matches()) << "Ignore expired and future optical samples";
  late = false;
  shipValid = false;
  ASSERT_NO_FATAL_FAILURE(render(780));
  EXPECT_TRUE(matches()) << "Respect an explicit invalid Falcon";
  late = true;
  ASSERT_NO_FATAL_FAILURE(render(800));
  EXPECT_TRUE(matches()) << "Timeout cannot undo a negative reply";
}

class StationRendererTest : public ImageAnnotatorTest
{
  bool Station() const override { return true; }
};

TEST_F(StationRendererTest, MovesPrintAndRailsOnConsecutiveExposuresAndDropsMissingFits)
{
  using namespace OASIS::LOCALIZATION;
  using namespace OASIS::TRAIN;
  using Grid = oasis_msgs::msg::CheckerboardDetection;
  const Scene survey(SurveyPath());
  auto project = [&](const cv::Affine3d& pose, double x, double y)
  {
    const std::vector<cv::Point3d> xyz{{x, y, 0.}};
    std::vector<cv::Point2d> uv;
    cv::projectPoints(xyz, pose.rvec(), pose.translation(), survey.stationK, survey.stationD, uv);
    return uv.front();
  };
  auto grids = m_camera->create_publisher<Grid>("grid", rclcpp::SensorDataQoS());
  auto boards = m_camera->create_publisher<Stamped>("board", MapQuality());
  auto origins = m_camera->create_publisher<Stamped>("origin", MapQuality());
  auto extra = m_camera->create_publisher<Stamped>("station_pose", 5);
  Stamped::ConstSharedPtr prediction;
  auto predictions = m_camera->create_subscription<Stamped>(
      "station_prediction", 5, [&](Stamped::ConstSharedPtr msg) { prediction = msg; });
  Stamped::ConstSharedPtr raw;
  auto rawPoses = m_camera->create_subscription<Stamped>(
      "raw_pose", 5, [&](Stamped::ConstSharedPtr msg) { raw = msg; });
  Stamped::ConstSharedPtr mount;
  auto mounts = m_camera->create_subscription<Stamped>(
      "station_pose", rclcpp::SensorDataQoS(), [&](Stamped::ConstSharedPtr msg) { mount = msg; });
  m_output = m_camera->create_subscription<Image>(
      "train_image", 1, [this](Image::ConstSharedPtr image) { m_rendered = std::move(image); });

  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  options.append_parameter_override("camera", std::string("station"));
  options.arguments({"--ros-args", "-r", "__ns:=/depth_pose_test", "-r",
                     "/oasis/station/mount_pose:=station_pose", "-r",
                     "/oasis/station/predicted_pose:=station_prediction", "-r",
                     "/oasis/station/pose:=raw_pose", "-r", "/oasis/station/sd/image_raw:=image",
                     "-r", "/oasis/station/checkerboard_detection:=grid", "-r",
                     "/oasis/world/checkerboard:=board", "-r", "/oasis/world/j1:=origin"});
  rclcpp_components::NodeInstanceWrapper world;
  for (const auto& resource : m_manager.get_component_resources("oasis_visualization"))
    if (resource.first == "oasis_visualization::WorldCamera")
      world = m_manager.create_component_factory(resource)->create_node_instance(options);
  ASSERT_TRUE(world.get_node_base_interface());
  m_executor.add_node(world.get_node_base_interface());
  ASSERT_TRUE(SpinUntil(
      [&]
      {
        return grids->get_subscription_count() == 2 && boards->get_subscription_count() == 2 &&
               origins->get_subscription_count() && m_images->get_subscription_count() == 2 &&
               extra->get_subscription_count() == 2 && mounts->get_publisher_count() == 2 &&
               rawPoses->get_publisher_count() && predictions->get_publisher_count();
      }));

  const auto board = survey.station * survey.stationFromBoard;
  Stamped map;
  map.header.frame_id = "T0";
  map.pose = Message({survey.Joint(1), Cov::zeros()});
  origins->publish(map);
  map.pose = Message({survey.board, Cov::eye() * .0001});
  boards->publish(map);
  m_executor.spin_all(1s);

  bool railOnly = false;
  auto frame = [&](unsigned ms, const cv::Affine3d& fromBoard, int offset,
                   std::chrono::milliseconds lag = 0ms, const Stamped* earlyMount = nullptr)
  {
    auto image = MakeFrame(ms);
    image->header.frame_id = "camera";
    image->width = 640;
    image->height = 480;
    image->step = 1920;
    image->data.assign(image->height * image->step, 23);
    Grid grid;
    grid.header = image->header;
    grid.header.stamp.nanosec += offset;
    grid.image_width = image->width;
    grid.image_height = image->height;
    grid.valid = grid.found = true;
    grid.pattern_width = 8;
    grid.pattern_height = 6;
    for (int y = 0; y < 6; ++y)
      for (int x = 0; x < 8; ++x)
      {
        const auto uv = project(fromBoard, (x - 3.5) * .025, (2.5 - y) * .025);
        grid.corners_xy.push_back(uv.x);
        grid.corners_xy.push_back(uv.y);
      }
    if (railOnly)
    {
      grid.found = false;
      grid.corners_xy.clear();
      const auto optical = fromBoard * board.inv();
      cv::Mat pixels(480, 640, CV_8UC3, image->data.data());
      std::vector<cv::Point> ridge;
      for (double s = 0; s < survey.Distance(4); s += .004)
      {
        const auto xyz = survey.Contact(s) + cv::Vec3d(0, .020, 0);
        std::vector<cv::Point2d> uv;
        cv::projectPoints(std::vector<cv::Point3d>{xyz}, optical.rvec(), optical.translation(),
                          survey.stationK, survey.stationD, uv);
        ridge.emplace_back(uv.front());
      }
      cv::polylines(pixels, ridge, false, cv::Scalar::all(90), 3);
    }
    const auto header = image->header;
    if (offset)
    {
      Stamped future = map;
      future.header.stamp = grid.header.stamp;
      future.pose = Message({board * fromBoard.inv(), Cov::eye() * .0001});
      extra->publish(future);
    }
    if (earlyMount)
    {
      auto pose = *earlyMount;
      pose.header.stamp = header.stamp;
      extra->publish(pose);
    }
    m_rendered.reset();
    if (lag == 0ms)
      grids->publish(grid);
    m_images->publish(std::move(image));
    if (lag > 0ms)
    {
      m_executor.spin_all(1s);
      std::this_thread::sleep_for(lag);
      grids->publish(grid);
    }
    ASSERT_TRUE(SpinUntil([&] { return m_rendered != nullptr; }));
    EXPECT_EQ(m_rendered->header, header);
  };
  const auto shifted =
      cv::Affine3d(cv::Vec3d(.01, .03, .02), cv::Vec3d(.02, .005, 0)) * survey.stationFromBoard;
  auto changed = [&](const cv::Affine3d& camera)
  {
    const cv::Point p = project(camera, -.1125, .0875);
    return m_rendered->data.at(p.y * m_rendered->step + 3 * p.x) > 160;
  };
  ASSERT_NO_FATAL_FAILURE(frame(100, survey.stationFromBoard, 0));
  EXPECT_TRUE(changed(survey.stationFromBoard));
  // The native corner ring and the original image edge need no Full metadata
  const cv::Point mark = project(survey.stationFromBoard, -.0875, .0625);
  const auto index = (mark.y - 9) * m_rendered->step + 3 * mark.x;
  EXPECT_EQ(m_rendered->data.at(index + 2), 255);
  EXPECT_EQ(m_rendered->data.front(), 23);
  const auto first = m_rendered;
  ASSERT_TRUE(SpinUntil(
      [&]
      {
        return raw && mount && raw->header.stamp == first->header.stamp &&
               mount->header.stamp == first->header.stamp;
      }));
  const auto originalMount = mount;
  const auto original = raw->pose.pose;
  const auto jitter = cv::Affine3d(cv::Vec3d(), cv::Vec3d(.0006, 0, 0)) * survey.stationFromBoard;
  ASSERT_NO_FATAL_FAILURE(frame(167, jitter, 0));
  ASSERT_TRUE(SpinUntil([&] { return raw && raw->header.stamp == m_rendered->header.stamp; }));
  EXPECT_NE(raw->pose.pose, original);
  EXPECT_TRUE(std::equal(first->data.begin() + 350 * first->step, first->data.end(),
                         m_rendered->data.begin() + 350 * m_rendered->step));
  ASSERT_NO_FATAL_FAILURE(frame(234, shifted, 0));
  EXPECT_TRUE(changed(shifted));
  EXPECT_FALSE(changed(survey.stationFromBoard));
  EXPECT_FALSE(std::equal(first->data.begin() + 350 * first->step, first->data.end(),
                          m_rendered->data.begin() + 350 * m_rendered->step));
  // A delayed grid must restore the original outline and rails on its
  // own exposure, even after the normal 67 ms draw time.
  ASSERT_NO_FATAL_FAILURE(frame(301, survey.stationFromBoard, 0, 85ms));
  EXPECT_TRUE(changed(survey.stationFromBoard));
  EXPECT_TRUE(m_rendered->data == first->data);
  // Neither the last fit nor a pose one nanosecond ahead may be drawn
  ASSERT_NO_FATAL_FAILURE(frame(368, shifted, 1));
  EXPECT_TRUE(std::all_of(m_rendered->data.begin(), m_rendered->data.end(),
                          [](auto pixel) { return pixel == 23; }));
  ASSERT_NO_FATAL_FAILURE(frame(435, shifted, 0));
  EXPECT_TRUE(changed(shifted));
  // The mount and measured corners travel on separate subscriptions
  ASSERT_NO_FATAL_FAILURE(frame(502, survey.stationFromBoard, 0, 85ms, originalMount.get()));
  EXPECT_TRUE(m_rendered->data == first->data)
      << "Keep exact-exposure corner marks when the mount arrives first";

  // A visible rail can verify a short display hold. It cannot provide
  // a new measured camera pose or extend its own lifetime.
  railOnly = true;
  ASSERT_NO_FATAL_FAILURE(frame(569, survey.stationFromBoard, 0));
  ASSERT_TRUE(prediction);
  EXPECT_EQ(prediction->header.stamp, m_rendered->header.stamp);
  EXPECT_TRUE(changed(survey.stationFromBoard));
  EXPECT_EQ(raw->header.stamp.nanosec, 502000000u);
  EXPECT_EQ(mount->header.stamp.nanosec, 502000000u);
  ASSERT_NO_FATAL_FAILURE(frame(638, survey.stationFromBoard, 0));
  EXPECT_FALSE(changed(survey.stationFromBoard));
  EXPECT_EQ(prediction->header.stamp.nanosec, 569000000u);
  EXPECT_EQ(raw->header.stamp.nanosec, 502000000u);
  EXPECT_EQ(mount->header.stamp.nanosec, 502000000u);

  // A slow detector can skip a frame while the renderer still has
  // fresh, independently verifiable pixels on the upper wall print.
  auto skipped = [&](unsigned ms, const cv::Affine3d& pose, bool visible)
  {
    auto image = MakeFrame(ms);
    image->header.frame_id = "camera";
    image->width = 640;
    image->height = 480;
    image->step = 1920;
    image->data.assign(image->height * image->step, 23);
    cv::Mat pixels(480, 640, CV_8UC3, image->data.data());
    for (int y = 0; y < 5; ++y)
      for (int x = 0; x < 9; ++x)
      {
        std::vector<cv::Point> cell;
        for (const auto& c : std::array<cv::Point, 4>{{{0, 0}, {1, 0}, {1, 1}, {0, 1}}})
          cell.emplace_back(project(pose, .025 * (x + c.x - 4.5), .025 * (3.5 - y - c.y)));
        cv::fillConvexPoly(pixels, cell, cv::Scalar::all((x + y) % 2 ? 200 : 20));
      }
    const auto unpainted = image->data;
    const auto header = image->header;
    m_rendered.reset();
    m_images->publish(std::move(image));
    ASSERT_TRUE(SpinUntil([&] { return m_rendered != nullptr; }));
    EXPECT_EQ(m_rendered->header, header);
    if (visible)
      EXPECT_TRUE(std::equal(first->data.begin() + 350 * first->step, first->data.end(),
                             m_rendered->data.begin() + 350 * m_rendered->step));
    else
      EXPECT_EQ(m_rendered->data, unpainted);
  };
  railOnly = false;
  ASSERT_NO_FATAL_FAILURE(frame(680, survey.stationFromBoard, 0));
  ASSERT_NO_FATAL_FAILURE(skipped(713, survey.stationFromBoard, true));
  ASSERT_NO_FATAL_FAILURE(skipped(746, shifted, false));
  ASSERT_NO_FATAL_FAILURE(skipped(780, survey.stationFromBoard, false));
  EXPECT_EQ(raw->header.stamp.nanosec, 680000000u);
  EXPECT_EQ(mount->header.stamp.nanosec, 680000000u);
  EXPECT_EQ(prediction->header.stamp.nanosec, 569000000u);
}

class SatelliteRendererTest : public ImageAnnotatorTest
{
  bool Satellite() const override { return true; }
};

TEST_F(SatelliteRendererTest, BridgesShortFaceAndBodyLossesWithoutRenewingOrSwappingFaces)
{
  using Combined = oasis_msgs::msg::CombinedPoseArray;
  auto full = m_camera->create_publisher<Combined>("combined_pose", 1);
  m_output = m_camera->create_subscription<Image>(
      "annotated", 1, [this](Image::ConstSharedPtr image) { m_rendered = std::move(image); });
  ASSERT_TRUE(SpinUntil(
      [&]
      {
        return full->get_intra_process_subscription_count() == 1 &&
               m_images->get_intra_process_subscription_count() == 1;
      }));
  auto draw =
      [&](unsigned ms, bool body, bool face, bool expectBody, bool expectFace, float x = .5f)
  {
    SCOPED_TRACE(ms);
    auto frame = MakeFrame(ms);
    Combined msg;
    msg.header = frame->header;
    if (body)
    {
      auto& person = msg.poses.emplace_back();
      for (auto& point : person.body)
      {
        point.x = x;
        point.y = .75f;
      }
      if (face)
      {
        person.face.resize(478);
        for (auto& point : person.face)
        {
          point.x = x;
          point.y = .25f;
        }
      }
    }
    full->publish(msg);
    m_executor.spin_all(1s);
    m_rendered.reset();
    m_images->publish(std::move(frame));
    ASSERT_TRUE(SpinUntil([&] { return m_rendered != nullptr; }));
    const auto changed = [&](int row)
    {
      const auto first = m_rendered->data.begin() + row * m_rendered->step;
      return std::any_of(first, first + m_rendered->step, [](auto v) { return v != 23; });
    };
    EXPECT_EQ(changed(24), expectBody);
    EXPECT_EQ(changed(8), expectFace);
  };
  draw(10, true, true, false, false);
  draw(77, true, true, true, true);
  draw(144, true, false, true, true);
  draw(211, true, false, true, true);
  draw(278, true, false, true, false);
  draw(345, true, true, true, true);
  draw(412, true, false, true, false, .8f);
  draw(745, false, false, true, false);
  draw(813, false, false, false, false);
}

class DeskRendererTest : public ImageAnnotatorTest
{
  bool Desk() const override { return true; }
};

TEST_F(DeskRendererTest, DrawsMeasuredTagsAndRegistersRailsAndCarOnlyAtExposure)
{
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
  using Info = sensor_msgs::msg::CameraInfo;
  using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;
  using Query = oasis_msgs::srv::SceneAt;
  auto tags = m_camera->create_publisher<Tags>("apriltags", 1);
  auto info = m_camera->create_publisher<Info>("camera_info", 1);
  auto pose = m_camera->create_publisher<Camera>("desk_pose", 1);
  auto cars = m_camera->create_publisher<Camera>("desk_car", 5);
  bool valid = false, late = false, wrongStamp = false;
  auto service = m_camera->create_service<Query>(
      "scene_at",
      [&](Query::Request::SharedPtr request, Query::Response::SharedPtr reply)
      {
        reply->header.frame_id = OASIS::TRAIN::BASE_FRAME;
        reply->header.stamp = request->exposure.stamp;
        if (late)
          std::this_thread::sleep_for(60ms);
        if (wrongStamp)
          ++reply->header.stamp.nanosec;
        reply->boxcar_valid = valid;
        reply->boxcar.pose.position.x = 1.6;
        reply->boxcar.pose.position.y = .2;
        reply->boxcar.pose.orientation.w = 1;
      });
  m_output = m_camera->create_subscription<Image>(
      "train_image", 1, [this](Image::ConstSharedPtr image) { m_rendered = std::move(image); });
  ASSERT_TRUE(SpinUntil(
      [&]
      {
        return m_images->get_subscription_count() && tags->get_subscription_count() &&
               info->get_subscription_count() && pose->get_subscription_count() &&
               cars->get_subscription_count();
      }));

  auto render = [&](unsigned ms, bool print, int offset, bool calibrated, double radial = 0.)
  {
    auto image = MakeFrame(ms);
    image->header.frame_id = "desk_camera_optical_frame";
    image->width = 1920;
    image->height = 1080;
    image->step = 5760;
    image->data.assign(image->height * image->step, 23);
    const auto header = image->header;
    if (print)
    {
      Tags detected;
      detected.header = header;
      auto& tag = detected.detections.emplace_back();
      tag.family = "tag36h11";
      for (int i = 0; i < 4; ++i)
      {
        tag.corners[i].x = (i == 1 || i == 2) ? 180 : 100;
        tag.corners[i].y = i < 2 ? 180 : 100;
      }
      tags->publish(detected);
    }
    Info k;
    k.header = header;
    k.width = image->width;
    k.height = image->height;
    k.distortion_model = "plumb_bob";
    k.d = {radial, 0., 0., 0., 0.};
    if (calibrated)
      k.k = {1360, 0, 960, 0, 1360, 540, 0, 0, 1};
    info->publish(k);
    Camera camera;
    camera.header = header;
    camera.header.frame_id = "T0";
    camera.header.stamp.nanosec += offset;
    camera.pose.pose.position.x = 1.6;
    camera.pose.pose.position.y = .2;
    camera.pose.pose.position.z = 3.5;
    camera.pose.pose.orientation.x = 1;
    camera.pose.pose.orientation.w = 0;
    pose->publish(camera);
    m_rendered.reset();
    m_images->publish(std::move(image));
    ASSERT_TRUE(SpinUntil([&] { return m_rendered != nullptr; }));
    EXPECT_EQ(m_rendered->header, header);
  };
  const auto changed = [&]
  {
    return std::count_if(m_rendered->data.begin(), m_rendered->data.end(),
                         [](auto v) { return v != 23; });
  };
  ASSERT_NO_FATAL_FAILURE(render(100, true, 1, true));
  EXPECT_GT(changed(), 0);
  ASSERT_NO_FATAL_FAILURE(render(150, false, 0, false));
  EXPECT_EQ(changed(), 0);
  ASSERT_NO_FATAL_FAILURE(render(200, false, 0, true));
  EXPECT_GT(changed(), 1000);
  const auto rails = m_rendered;
  valid = true;
  ASSERT_NO_FATAL_FAILURE(render(250, false, 0, true));
  EXPECT_TRUE(rails->data != m_rendered->data);
  const auto car = m_rendered;
  ASSERT_NO_FATAL_FAILURE(render(300, false, 1, true));
  EXPECT_EQ(changed(), 0);

  Camera snapshot;
  snapshot.header.frame_id = "T0";
  snapshot.pose = OASIS::TRAIN::Distribution(cv::Affine3d(cv::Vec3d{}, cv::Vec3d(1.6, .2, 0)),
                                             cv::Matx33d::eye() * .0004, .006);
  auto send = [&](unsigned ms)
  {
    snapshot.header.stamp.nanosec = ms * 1000000;
    cars->publish(snapshot);
  };
  late = true;
  for (unsigned ms : {350, 417, 484})
  {
    send(ms);
    ASSERT_NO_FATAL_FAILURE(render(ms, false, 0, true));
    EXPECT_EQ(m_rendered->data, car->data);
  }
  send(551);
  ASSERT_NO_FATAL_FAILURE(render(550, false, 0, true));
  EXPECT_EQ(m_rendered->data, rails->data);
  send(600);
  ASSERT_NO_FATAL_FAILURE(render(600, false, 1, true));
  EXPECT_EQ(changed(), 0);
  late = false;
  valid = false;
  send(650);
  ASSERT_NO_FATAL_FAILURE(render(650, false, 0, true));
  EXPECT_EQ(m_rendered->data, rails->data);
  valid = true;
  wrongStamp = true;
  send(700);
  ASSERT_NO_FATAL_FAILURE(render(700, false, 0, true));
  EXPECT_EQ(m_rendered->data, rails->data);
  wrongStamp = false;
  late = true;
  snapshot.pose.covariance.fill(0.);
  send(750);
  ASSERT_NO_FATAL_FAILURE(render(750, false, 0, true));
  EXPECT_EQ(m_rendered->data, rails->data);

  // Even with distortion, the detector and pose model report native pixels.
  // Only the projected rails and car depend on the lens and camera pose.
  late = false;
  Pose(800, "desk_camera_optical_frame");
  ASSERT_NO_FATAL_FAILURE(render(800, true, 1, true, -.1));
  auto pixel = [&](int x, int y)
  {
    const auto index = m_rendered->step * y + 3 * x;
    return cv::Vec3b(m_rendered->data.data() + index);
  };
  EXPECT_EQ(pixel(1919, 1079), cv::Vec3b::all(23));
  EXPECT_EQ(pixel(480, 540), cv::Vec3b(0, 138, 255));
  // The stroke sits outside the measured edge to preserve the black frame
  EXPECT_EQ(pixel(98, 140), cv::Vec3b(208, 224, 64));
  EXPECT_NE(pixel(140, 140), cv::Vec3b::all(23));
  ASSERT_NO_FATAL_FAILURE(render(999, false, 1, true));
  EXPECT_EQ(changed(), 0);
}

TEST_F(ImageAnnotatorTest, DrawsAlignedTagsAndPoseAndClearsHistory)
{
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
  auto detections = m_camera->create_publisher<Tags>("apriltags", 1);
  Connect();
  ASSERT_TRUE(SpinUntil([&] { return detections->get_intra_process_subscription_count() == 1; }));
  Tags tags;
  tags.header = MakeFrame(100)->header;
  auto& tag = tags.detections.emplace_back();
  tag.id = 5;
  for (size_t i = 0; i < tag.corners.size(); ++i)
  {
    tag.corners[i].x = i == 0 || i == 3 ? 50 : 61;
    tag.corners[i].y = i < 2 ? 4 : 10;
  }
  tags.header.frame_id = "other";
  detections->publish(tags);
  Frame(100, false);
  tags.header.frame_id = "optical";
  detections->publish(tags);
  Frame(50, false);
  Pose(100, "optical");
  Frame(105, true);
  const size_t corner = 4 * m_rendered->step + 50 * 3;
  EXPECT_EQ(m_rendered->data.at(corner), 255);
  EXPECT_EQ(m_rendered->data.at(corner + 1), 255);
  EXPECT_EQ(m_rendered->data.at(corner + 2), 0);
  Frame(251, false);
  tags.header = MakeFrame(300)->header;
  detections->publish(tags);
  m_output.reset();
  ASSERT_TRUE(SpinUntil([&] { return detections->get_intra_process_subscription_count() == 0; }));
  Connect();
  Frame(305, false);
}

TEST_F(ImageAnnotatorTest, ProjectsTheTagCodeWithTheDetectorsCornerOrder)
{
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
  auto detections = m_camera->create_publisher<Tags>("apriltags", 1);
  Connect();
  ASSERT_TRUE(SpinUntil([&] { return detections->get_intra_process_subscription_count() == 1; }));
  auto frame = MakeFrame(100);
  frame->width = frame->height = 104;
  frame->step = 3 * frame->width;
  frame->data.assign(frame->height * frame->step, 23);
  Tags tags;
  tags.header = frame->header;
  auto& tag = tags.detections.emplace_back();
  tag.id = 5;
  tag.family = "tag36h11";
  for (size_t i = 0; i < tag.corners.size(); ++i)
  {
    tag.corners[i].x = i == 0 || i == 3 ? 12 : 91;
    tag.corners[i].y = i < 2 ? 91 : 12;
  }
  detections->publish(tags);
  m_images->publish(std::move(frame));
  ASSERT_TRUE(SpinUntil([this] { return m_rendered != nullptr; }));

  // The measured 80 px square spans eight cells including the ink frame
  const auto cell = [this](int x, int y, int value)
  {
    const auto offset = (17 + y * 10) * m_rendered->step + (17 + x * 10) * 3;
    for (int channel = 0; channel < 3; ++channel)
      EXPECT_EQ(m_rendered->data.at(offset + channel), value);
  };
  for (int i = 0; i < 8; ++i)
  {
    cell(i, 0, 23);
    cell(i, 7, 23);
    cell(0, i, 23);
    cell(7, i, 23);
  }
  // Asymmetric payload of 36h11 ID 5, with the first corner at bottom left
  cell(1, 1, 255);
  cell(6, 1, 0);
  cell(1, 5, 0);
  cell(6, 4, 255);
  EXPECT_EQ(m_rendered->data.front(), 23);
}

class HallwayPoseTest : public DepthPoseRendererTest
{
  bool ConfirmNewPose() const override { return true; }
};

TEST_F(HallwayPoseTest, ConfirmArrivalBridgeMissAndExpire)
{
  Connect();
  Pose(10, "optical");
  Pose(10, "optical");
  Frame(20, false);
  Pose(77, "optical", false);
  Pose(143, "optical");
  Frame(150, false);
  Pose(210, "optical");
  Frame(220, true);
  Pose(310, "optical", false);
  Frame(430, true);
  Frame(511, false);
  Pose(530, "optical");
  Frame(540, false);
  Pose(840, "optical");
  Frame(850, false);
  Pose(920, "optical");
  Frame(930, true);
}

TEST_F(DepthPoseRendererTest, RawWebcamUsesFaceAndHandsFromTheSameCapture)
{
  using Combined = oasis_msgs::msg::CombinedPoseArray;
  auto full = m_camera->create_publisher<Combined>("combined_pose", 1);
  m_output = m_camera->create_subscription<Image>(
      "pose_image", 1, [this](Image::ConstSharedPtr image) { m_rendered = std::move(image); });
  ASSERT_TRUE(SpinUntil(
      [&]
      {
        return full->get_intra_process_subscription_count() == 1 &&
               m_images->get_intra_process_subscription_count() == 1 &&
               m_poses->get_intra_process_subscription_count() == 0;
      }));

  auto frame = MakeFrame(100);
  frame->data[0] = 19;
  frame->data[2] = 91;
  const auto header = frame->header;
  Combined msg;
  msg.header = header;
  auto& person = msg.poses.emplace_back();
  person.face.resize(478);
  person.left_hand.resize(21);
  person.right_hand.resize(21);
  auto place = [](auto& points, float x, float y)
  {
    for (auto& point : points)
    {
      point.x = x;
      point.y = y;
    }
  };
  place(person.body, 0.5f, 0.75f);
  place(person.face, 0.5f, 0.25f);
  place(person.left_hand, 0.25f, 0.5f);
  place(person.right_hand, 0.75f, 0.5f);
  full->publish(msg);
  m_images->publish(std::move(frame));
  ASSERT_TRUE(SpinUntil([this] { return m_rendered != nullptr; }));
  EXPECT_EQ(m_rendered->header, header);
  EXPECT_EQ(m_rendered->encoding, "bgr8");
  EXPECT_EQ(m_rendered->data.at(0), 19);
  EXPECT_EQ(m_rendered->data.at(2), 91);
  const auto joint = [this](int x, int y)
  {
    const auto offset = y * m_rendered->step + 3 * x;
    EXPECT_EQ(m_rendered->data.at(offset), 0);
    EXPECT_EQ(m_rendered->data.at(offset + 1), 138);
    EXPECT_EQ(m_rendered->data.at(offset + 2), 255);
  };
  joint(32, 24);
  joint(32, 8);
  joint(16, 16);
  joint(48, 16);
  EXPECT_EQ(m_rendered->data.back(), 23);
  Frame(251, false);

  full.reset();
  ASSERT_TRUE(SpinUntil([this] { return m_poses->get_intra_process_subscription_count() == 1; }));
  Pose(400, "optical");
  Frame(400, true);
}

TEST_F(DepthPoseRendererTest, LegacyRgbInputProducesBgrWithoutChangingRowPadding)
{
  Connect();
  auto frame = MakeFrame(100);
  frame->encoding = "rgb8";
  frame->data[0] = 91;
  frame->data[2] = 19;
  m_images->publish(std::move(frame));
  ASSERT_TRUE(SpinUntil([this] { return m_rendered != nullptr; }));
  EXPECT_EQ(m_rendered->encoding, "bgr8");
  EXPECT_EQ(m_rendered->data.at(0), 19);
  EXPECT_EQ(m_rendered->data.at(2), 91);
  EXPECT_EQ(m_rendered->data.at(m_rendered->step - 1), 23);
}

TEST_F(DepthPoseRendererTest, DepthAdvancesWithOrWithoutACompatiblePose)
{
  Connect();
  Frame(90, false);
  Pose(110, "optical");
  Frame(100, true);
  Frame(120, true);
  Pose(121, "other");
  Frame(125, true);
  Pose(190, "optical", false);
  Frame(130, true);
  Frame(191, true);
  Pose(200, "optical");
  Pose(195, "optical", false);
  Frame(350, true);
  Frame(351, false);
}

TEST_F(DepthPoseRendererTest, DepthWaitsForLatePoseAndChoosesClosestCapture)
{
  Connect();
  Pose(60, "optical", true, 0.0f);
  m_images->publish(MakeFrame(100));
  m_executor.spin_all(1s);
  std::this_thread::sleep_for(15ms);
  Pose(105, "optical");
  ASSERT_TRUE(SpinUntil([this] { return m_rendered != nullptr; }));
  EXPECT_EQ(m_rendered->header.stamp.nanosec, 100000000u);
  const auto joint = 16 * m_rendered->step + 16 * 3;
  EXPECT_EQ(m_rendered->data.at(joint + 1), 138);
}

TEST_F(DepthPoseRendererTest, BriefMissDoesNotFlashAndDepartedPoseExpires)
{
  Connect();
  Pose(100, "optical");
  Pose(167, "optical", false);
  Frame(200, true);
  Frame(251, false);
  Pose(400, "optical");
  Frame(310, false);
}

TEST_F(DepthPoseRendererTest, InputsFollowReaderAndReconnectWithoutOldSkeleton)
{
  EXPECT_EQ(m_images->get_subscription_count(), 0u);
  EXPECT_EQ(m_poses->get_subscription_count(), 0u);
  Connect();
  Pose(100, "optical");
  Frame(101, true);
  m_output.reset();
  ASSERT_TRUE(SpinUntil(
      [this]
      {
        return m_images->get_subscription_count() == 0 && m_poses->get_subscription_count() == 0;
      }));
  Connect();
  Frame(105, false);
}

TEST_F(DepthPoseRendererTest, AnotherReaderRetainsOriginalViridisPixels)
{
  Connect();
  Image::ConstSharedPtr original;
  auto other = m_camera->create_subscription<Image>("image", rclcpp::QoS(1).best_effort(),
                                                    [&original](Image::ConstSharedPtr frame)
                                                    { original = std::move(frame); });
  Pose(100, "optical");
  Frame(101, true);
  ASSERT_TRUE(original);
  EXPECT_TRUE(
      std::all_of(original->data.begin(), original->data.end(), [](auto v) { return v == 23; }));
}

TEST_F(DepthPoseRendererTest, CompressedReaderAloneRequestsAndReceivesFrames)
{
  if (!ament_index_cpp::is_resource_available("packages", "compressed_image_transport"))
    GTEST_SKIP() << "Compressed transport plugin unavailable";
  using Compressed = sensor_msgs::msg::CompressedImage;
  Compressed::ConstSharedPtr result;
  auto reader = m_camera->create_subscription<Compressed>(
      "pose_image/compressed", 1,
      [&result](Compressed::ConstSharedPtr frame) { result = std::move(frame); });
  ASSERT_TRUE(SpinUntil([this] { return m_images->get_intra_process_subscription_count() == 1; }));
  m_images->publish(MakeFrame(10));
  ASSERT_TRUE(SpinUntil([&result] { return result != nullptr; }));
  EXPECT_EQ(result->header.frame_id, "optical");
  EXPECT_EQ(result->header.stamp.nanosec, 10000000u);
  EXPECT_FALSE(result->data.empty());
}
} // namespace
