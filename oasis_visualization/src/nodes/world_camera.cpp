/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "localization/exposure.hpp"
#include "localization/region.hpp"
#include "localization/station.hpp"
#include "localization/tilt.hpp"
#include "ros/falcon_zupt.hpp"
#include "ros/landmarks.hpp"
#include "ros/station_grid.hpp"
#include "train/falcon_view.hpp"
#include "train/hallway_view.hpp"
#include "train/references.hpp"
#include "train/tv.hpp"

#include <array>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <message_filters/subscriber.hpp>
#include <message_filters/time_synchronizer.hpp>
#include <oasis_msgs/msg/camera_tilt.hpp>
#include <oasis_room_msgs/msg/camera_state.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

namespace oasis_visualization
{
using namespace OASIS::LOCALIZATION;
using OASIS::TRAIN::Pose;
using OASIS::TRAIN::Query;
using OASIS::TRAIN::Scene;
using OASIS::TRAIN::StaticScene;
using OASIS::TRAIN::SurveyPath;
using OASIS::TRAIN::Transform;
using Detections = apriltag_msgs::msg::AprilTagDetectionArray;
using Info = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;
using Grid = oasis_msgs::msg::CheckerboardDetection;
using Gravity = geometry_msgs::msg::AccelWithCovarianceStamped;
using Imu = sensor_msgs::msg::Imu;
using Depression = oasis_msgs::msg::CameraTilt;
using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
using Speed = std_msgs::msg::Float64;

class WorldCamera final : public rclcpp::Node
{
public:
  explicit WorldCamera(const rclcpp::NodeOptions& options) : Node("world_camera", options)
  {
    const auto camera = declare_parameter<std::string>("camera", "");
    m_id = camera;
    m_hallway = camera == "hallway";
    m_laptop = camera == "desk" || camera == "satellite";
    if (camera == "satellite")
      m_grid = {1280, 720};
    if (!m_hallway && !m_laptop && camera != "falcon" && camera != "station")
      throw std::invalid_argument("Unknown camera survey");
    const auto prefix = "/oasis/" + camera + "/";
    m_localization = create_publisher<State>(prefix + "localization", 10);
    m_mapped.hallwayTags = m_scene.hallwayTags.clone();
    m_mapped.opticalTags = m_scene.opticalTags.clone();
    m_pose = create_publisher<Stamped>(prefix + "pose", 5);
    m_twist = create_publisher<Twist>(prefix + "twist", 5);
    m_body = create_publisher<Twist>(prefix + "optical_twist", 5);
    m_forward = create_publisher<Speed>(prefix + "forward_speed", 5);
    m_originSub = create_subscription<Stamped>(
        "/oasis/world/j1", MapQuality(), [this](Stamped::ConstSharedPtr msg) { m_origin = msg; });
    m_registration = create_publisher<std_msgs::msg::String>(prefix + "registration", 5);
    if (camera == "station")
    {
      m_imageRecovery = declare_parameter<bool>("station_image_recovery", true);
      m_station.emplace(m_scene);
      m_epoch = create_publisher<std_msgs::msg::String>(prefix + "mount_evidence", 5);
      cv::FileStorage survey(OASIS::TRAIN::SurveyPath(), cv::FileStorage::READ);
      m_track = survey["track_sha256"].string();
      m_alignment = create_publisher<std_msgs::msg::String>(prefix + "alignment", 5);
      m_prediction = create_publisher<Stamped>(prefix + "predicted_pose", 5);
      m_mountPose = create_publisher<Stamped>(prefix + "mount_pose", 5);
      m_boardSub =
          create_subscription<Stamped>("/oasis/world/checkerboard", MapQuality(),
                                       [this](Stamped::ConstSharedPtr msg) { m_board = msg; });
      m_frames.subscribe(this, prefix + "sd/image_raw", rclcpp::SensorDataQoS());
      m_grids.subscribe(this, prefix + "checkerboard_detection", rclcpp::SensorDataQoS());
      m_stationPair.emplace(5, m_frames, m_grids);
      m_stationPair->registerCallback(
          [this](const Image::ConstSharedPtr& image, const Grid::ConstSharedPtr& grid)
          { Frame(*image, *grid); });
    }
    else
    {
      m_regions =
          create_publisher<std_msgs::msg::String>(prefix + "tag_regions", rclcpp::SensorDataQoS());
      m_prediction = create_publisher<Stamped>(prefix + "predicted_pose", 5);
      m_tilt = create_publisher<Depression>(prefix + "tilt", 5);
      if (m_hallway)
        m_accel = create_subscription<Imu>(
            prefix + "imu", rclcpp::SensorDataQoS(),
            [this](Imu::ConstSharedPtr sample)
            {
              const auto& msg = *sample;
              // Preserve every intervening sample until the optical callback
              if (m_forces.size() >= 32 ||
                  (!m_forces.empty() &&
                   rclcpp::Time(msg.header.stamp) <= rclcpp::Time(m_forces.back()->header.stamp)))
              {
                m_forces.clear();
                m_kinect = {};
              }
              m_forces.push_back(sample);
              if (msg.header.frame_id != "kinect2_rgb_optical_frame")
                return;
              const auto& a = msg.linear_acceleration;
              m_gravity.Add(rclcpp::Time(msg.header.stamp).nanoseconds(), {a.x, a.y, a.z},
                            cv::Matx33d(msg.linear_acceleration_covariance.data()));
            });
      else if (!m_laptop)
      {
        m_zupt = create_subscription<Twist>(
            prefix + "zupt", rclcpp::QoS(100).reliable(),
            [this](const Twist& msg)
            {
              m_rest.Observe(std::chrono::nanoseconds(rclcpp::Time(msg.header.stamp).nanoseconds()),
                             OASIS::TRAIN::FalconStationary(msg));
            });
        m_down = create_subscription<Gravity>(
            prefix + "gravity", rclcpp::SensorDataQoS(),
            [this](const Gravity& msg)
            {
              if (msg.header.frame_id != "imu_link")
                return;
              // Pre-mount physical down. The boot-leveled base_link stream
              // has lost the fixed camera's inclination. Negate and convert
              // forward/left/up to right/down/forward, including covariance.
              const cv::Matx33d axes(0, 1, 0, 0, 0, 1, -1, 0, 0);
              const auto& a = msg.accel.accel.linear;
              const auto cov = Cov(msg.accel.covariance.data()).get_minor<3, 3>(0, 0);
              // One stationary reference (see camera-localization.md).
              // Retain both the survey marginal and the gravity direction
              // error of that reference as mounting uncertainty.
              constexpr double rad = CV_PI / 180;
              constexpr double offset = (5.8524 - 11.1111) * rad;
              constexpr double cameraSigma = 1.30 * rad;
              constexpr double gravitySigma = .08 / 9.558;
              m_gravity.Add(rclcpp::Time(msg.header.stamp).nanoseconds(),
                            axes * cv::Vec3d(a.x, a.y, a.z), axes * cov * axes.t(),
                            {offset, cameraSigma * cameraSigma + gravitySigma * gravitySigma});
            });
      }
      m_mapSub = create_subscription<Map>("/oasis/world/apriltags", MapQuality(),
                                          [this](Map::ConstSharedPtr msg)
                                          {
                                            m_factors = SurveyFactors(*msg);
                                            m_map = m_factors.empty() ? nullptr : msg;
                                          });
      if (m_hallway)
        m_quads = create_subscription<Detections>(prefix + "hd/apriltags", rclcpp::SensorDataQoS(),
                                                  [this](Detections::ConstSharedPtr msg)
                                                  { Detect(*msg); });
      else
      {
        // Pair both reliable metadata writers by exposure. Falcon uses
        // rectified pixels, the laptops use native distorted grids.
        constexpr size_t depth = 10;
        const auto metadata = rclcpp::QoS(depth).reliable();
        m_native.subscribe(this, prefix + (m_laptop ? "hd/apriltags" : "hd/apriltags_full"),
                           metadata);
        m_info.subscribe(this,
                         prefix + (m_laptop ? "hd/camera_info" : "hd/image_rect_full/camera_info"),
                         metadata);
        m_pair.emplace(depth, m_native, m_info);
        m_pair->registerCallback(
            [this](const Detections::ConstSharedPtr& tags, const Info::ConstSharedPtr& info)
            {
              if (tags->header != info->header ||
                  info->width != static_cast<unsigned>(m_grid.width) ||
                  info->height != static_cast<unsigned>(m_grid.height) ||
                  info->distortion_model != "plumb_bob" || info->d.size() != 5 ||
                  !cv::checkRange(cv::Mat(info->k)) || !cv::checkRange(cv::Mat(info->d)) ||
                  info->k[0] < 100 || info->k[4] < 100 || info->k[8] != 1 ||
                  (!m_laptop && cv::norm(info->d) != 0))
                return;
              Detect(*tags, info.get());
            });
      }
    }
  }

private:
  using Header = std_msgs::msg::Header;
  bool Ready(const Header& exposure, const Header& map)
  {
    if (!m_origin || m_origin->header != map || map.frame_id != OASIS::TRAIN::BASE_FRAME)
      return false;
    const int64_t t = rclcpp::Time(exposure.stamp).nanoseconds();
    const auto current = now().nanoseconds();
    if (current < m_clock)
    {
      m_last = 0;
      m_revision = builtin_interfaces::msg::Time{};
      m_forces.clear();
      m_rest = {};
      m_gravity = {};
    }
    m_clock = current;
    if (t <= m_last || t < rclcpp::Time(map.stamp).nanoseconds())
      return false;
    m_last = t;
    if (map.stamp != m_revision)
    {
      m_velocity = {};
      m_kinect = {};
      m_ship = {};
      m_cameraMount = {};
      if (m_station)
        m_station.emplace(m_scene);
      m_stationSeed = m_scene.stationFromBoard;
      m_nextGridSearch = 0;
      m_revision = map.stamp;
      m_generation = t;
    }
    return true;
  }

  // The shared survey covariance lives at the physical J1 underside in T0.
  // Changing the coordinate origin cannot change this lever arm.
  Cov Alignment(const cv::Affine3d& pose) const
  {
    const auto anchor = Read(m_origin->pose);
    return Transport(anchor.covariance, pose.translation() - anchor.pose.translation());
  }

  Estimate Independent(const Pose& pose) const
  {
    auto landmark = Read(pose);
    landmark.covariance -= Alignment(landmark.pose);
    return landmark;
  }

  void PublishStatus(const std::optional<Estimate>& fix,
                     const std::vector<std::string>& keys,
                     bool prediction,
                     bool ambiguous)
  {
    if (!m_registration->get_subscription_count() && !m_regions->get_subscription_count())
      return;
    ExposureEstimate snapshot;
    snapshot.id = m_id;
    snapshot.exposure = m_last;
    snapshot.support = m_cameraMount.LastFix();
    snapshot.revision = rclcpp::Time(m_revision).nanoseconds();
    snapshot.generation = m_generation;
    snapshot.innovation = m_cameraMount.InnovationPixels();
    snapshot.seen = keys.size();
    snapshot.movable = m_laptop;
    snapshot.predicted = prediction;
    snapshot.reset = m_generation == m_last;
    if (ambiguous)
      snapshot.state = "ambiguous";
    if (fix)
    {
      const auto state = m_cameraMount.State();
      snapshot.moving = state == Registration::Moving;
      snapshot.reset |= state == Registration::Observed || snapshot.moving;
      constexpr const char* names[] = {"unavailable", "observed", "filtered", "confirmed",
                                       "moving"};
      snapshot.state = prediction ? "predicted" : names[int(state)];
      snapshot.camera = *fix;
      snapshot.camera->covariance += Alignment(fix->pose);
      if (!prediction)
        for (size_t i : m_cameraMount.Accepted())
          snapshot.landmarks.push_back(keys.at(i));
    }
    snapshot.published = now().nanoseconds();
    if (m_registration->get_subscription_count())
    {
      std_msgs::msg::String msg;
      msg.data = snapshot.Encode();
      m_registration->publish(msg);
    }
    if (m_regions->get_subscription_count())
    {
      try
      {
        Regions(snapshot, fix);
      }
      catch (const cv::Exception& e)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Search projection skipped: %s",
                             e.what());
        Regions(snapshot, {});
      }
    }
  }

  void Regions(const ExposureEstimate& snapshot, const std::optional<Estimate>& camera)
  {
    std::ostringstream boxes;
    size_t count = 0;
    // Search all surveyed references, including missing ones. The camera
    // and the map have the common J1 transform removed on both sides.
    if (camera && !snapshot.moving && snapshot.support == m_last)
      for (const auto& entry : m_map->entries)
      {
        const auto slot = m_scene.Find(entry.family, entry.id);
        if (!slot || !m_scene.prints[*slot].reference || !entry.reference || !entry.initialized)
          continue;
        Print p{Independent(entry.pose), {}, {}};
        const auto transform = p.landmark.pose * Transform(m_nominal.tags[*slot].pose).inv();
        const auto& corners = m_hallway ? m_scene.hallwayTags : m_scene.opticalTags;
        for (int j = 0; j < 4; ++j)
          p.xyz.emplace_back(transform * cv::Vec3d(corners.ptr<double>(4 * *slot + j)));
        auto region = ProjectRegion(*camera, p, m_k, m_distortion, m_laptop);
        if (!region)
          continue;
        const auto r = region->bounds & cv::Rect(cv::Point{}, m_grid);
        if (r.empty())
          continue;
        boxes << ' ' << entry.family << ' ' << entry.id << ' ' << r.x << ' ' << r.y << ' '
              << r.br().x - 1 << ' ' << r.br().y - 1 << ' ' << region->sigma << ' '
              << region->growth;
        ++count;
      }
    std::ostringstream row;
    row << m_last << ' ' << snapshot.support << ' ' << m_generation << ' ' << m_grid.width << ' '
        << m_grid.height << ' ' << count << boxes.str();
    std_msgs::msg::String msg;
    msg.data = row.str();
    m_regions->publish(msg);
  }

  // One state per accepted exposure, including explicit loss. Independent
  // observations on /pose and the train registration gate remain separate.
  void StateAt(uint8_t status = State::UNAVAILABLE,
               const std::optional<Estimate>& camera = {},
               int64_t source = 0,
               int64_t inertial = 0)
  {
    State msg;
    msg.camera = m_id;
    msg.header.frame_id = OASIS::TRAIN::BASE_FRAME;
    msg.header.stamp = rclcpp::Time(m_last);
    msg.generation = rclcpp::Time(m_generation);
    msg.map_revision = m_revision;
    msg.published = now();
    // Never restart the optical deadline on a prediction or outlive the IMU
    const auto coverage = ProjectionCoverage(m_id, status == State::MEASURED);
    int64_t until = (status == State::PREDICTED ? source : m_last) + coverage;
    if (inertial)
      until = std::min(until, inertial + (m_hallway ? 200'000'000 : coverage));
    if (camera && source >= m_generation && source <= m_last && until >= m_last)
    {
      msg.status = status;
      msg.pose = Message(*camera);
      msg.observation = rclcpp::Time(source);
      msg.inertial = rclcpp::Time(inertial);
      msg.valid_until = rclcpp::Time(until);
    }
    m_localization->publish(msg);
  }

  void View(const Header& exposure,
            const OASIS::TRAIN::Corners& corners,
            bool conflict,
            const std::optional<Estimate>& fit = {})
  {
    const auto measured = fit ? std::optional{Read(Registered(exposure, *fit).pose)} : std::nullopt;
    if (m_laptop)
      return StateAt(State::MEASURED, measured, m_last);
    if (conflict)
    {
      m_ship = {};
      m_kinect = {};
      return StateAt();
    }
    if (m_hallway)
    {
      while (!m_forces.empty())
      {
        const auto& msg = *m_forces.front();
        const auto t = rclcpp::Time(msg.header.stamp).nanoseconds();
        if (t > m_last)
          break;
        const auto& a = msg.linear_acceleration;
        m_kinect.Force(t, {a.x, a.y, a.z},
                       msg.header.frame_id == "kinect2_rgb_optical_frame"
                           ? cv::Matx33d(msg.linear_acceleration_covariance.data())
                           : cv::Matx33d{});
        m_forces.pop_front();
      }
      m_kinect.Observe(m_mapped, m_last, corners, measured);
      if (const auto view = m_kinect.At(m_last))
      {
        if (view->source == m_last)
          return StateAt(State::MEASURED, view->camera, m_last);
        return StateAt(view->stationary ? State::STATIONARY : State::PREDICTED, view->camera,
                       view->source, view->stationary ? m_kinect.LastForce() : 0);
      }
    }
    else if (const auto view = m_ship.Observe(m_mapped, m_last, corners, measured,
                                              m_rest.At(std::chrono::nanoseconds(m_last))))
      return StateAt(view->inertial ? State::STATIONARY : State::MEASURED, view->camera,
                     view->source, view->inertial);
    StateAt();
  }

  void Detect(const Detections& detections, const Info* info = nullptr)
  {
    if (!m_map ||
        detections.header.frame_id != (m_laptop    ? m_id + "_camera_optical_frame"
                                       : m_hallway ? "kinect2_rgb_optical_frame"
                                                   : "camera_link") ||
        !Ready(detections.header, m_map->header))
      return;
    try
    {
      OASIS::TRAIN::Corners pixels(m_scene.prints.size());
      auto& mapped = m_hallway ? m_mapped.hallwayTags : m_mapped.opticalTags;
      std::vector<Print> prints;
      std::vector<std::string> keys;
      const OASIS::TRAIN::References refs(m_scene, detections.detections);
      bool rejected = false;
      for (const auto& d : detections.detections)
      {
        const auto slot = m_scene.Find(d.family, d.id);
        if (!slot || !m_scene.prints[*slot].reference)
          continue;
        if (refs.Duplicate(*slot) || refs.Screen(d))
        {
          rejected = true;
          continue;
        }
        if (d.hamming < 0 || d.hamming > 2)
          continue;
        const auto it = std::find_if(m_map->entries.begin(), m_map->entries.end(),
                                     [&](const auto& e)
                                     {
                                       return e.initialized && e.reference &&
                                              e.family == m_scene.prints[*slot].family &&
                                              e.id == d.id;
                                     });
        if (it == m_map->entries.end())
          continue;
        Print p{Independent(it->pose), {}, {}};
        const int start = 6 * int(it - m_map->entries.begin());
        for (int column = 0; column < m_factors.cols; ++column)
          p.landmark.shared.emplace_back(m_factors.ptr<double>(column) + start);
        // Apply the global change to each print's measured corner geometry.
        // Hallway's rail registration includes an optical residual per corner.
        const auto fromSurvey = p.landmark.pose * Transform(m_nominal.tags[*slot].pose).inv();
        const auto& corners = m_hallway ? m_scene.hallwayTags : m_scene.opticalTags;
        for (size_t i = 0; i < 4; ++i)
        {
          const double x = d.corners[i].x - .5, y = d.corners[i].y - .5;
          if (!(x >= 0 && x < m_grid.width && y >= 0 && y < m_grid.height))
            break;
          p.uv.emplace_back(x, y);
          p.xyz.emplace_back(fromSurvey * cv::Vec3d(corners.ptr<double>(4 * *slot + i)));
        }
        if (p.uv.size() == 4)
        {
          OASIS::TRAIN::Quad quad;
          for (size_t i = 0; i < 4; ++i)
          {
            quad[i] = p.uv[i];
            const cv::Vec3d xyz(p.xyz[i]);
            std::copy_n(xyz.val, 3, mapped.ptr<double>(4 * *slot + i));
          }
          pixels[*slot] = quad;
          keys.push_back(it->family + "/" + std::to_string(it->id));
          prints.push_back(std::move(p));
        }
        else
          rejected = true;
      }
      // Keep the native laptop pixel grid. Remove distortion only
      // at observed corners and keep the corresponding focal lengths.
      const auto k = info ? cv::Matx33d(info->k.data()) : m_scene.hallwayK;
      // K alone cannot identify a native lens calibration
      if (k != m_k || (info && info->d != m_distortion))
      {
        m_kinect = {};
        m_ship = {};
        m_cameraMount = {};
        m_velocity = {};
        m_generation = m_last;
        m_k = k;
        if (info)
          m_distortion = info->d;
      }
      if (m_laptop)
        for (auto& print : prints)
          cv::undistortPoints(print.uv, print.uv, k, info->d, cv::noArray(), k);
      // Keep the existing 3 px pinhole gate and 5 px full Falcon gate
      const double limit = m_hallway || m_laptop ? 3. : 5.;
      m_mapped.falconK = k;
      const auto sample = m_gravity.At(m_last);
      const auto gravity = sample ? std::optional{sample->angle} : std::nullopt;
      // Visible faces need not be on the same surface. Test the camera
      // centre against room half-spaces, never against an ID or tag span.
      std::vector<cv::Vec4d> walls{{0, 1, 0, 0}};
      if (cv::norm(m_scene.w1Plane) > 0)
        walls.push_back(m_scene.w1Plane);
      auto camera = m_cameraMount.Observe(prints, k, limit, gravity, m_last, m_laptop, walls);
      const auto prediction = prints.empty() && !rejected
                                  ? m_cameraMount.Predict(m_last, m_laptop, gravity)
                                  : std::nullopt;
      if (!camera)
      {
        View(detections.header, pixels, rejected && prints.size() < 2);
        PublishStatus(prediction, keys, prediction.has_value(),
                      m_cameraMount.Report().ambiguous || rejected);
        if (prediction)
          m_prediction->publish(Registered(detections.header, *prediction));
        return;
      }

      if (m_cameraMount.State() == Registration::Confirmed)
      {
        // Do not differentiate a conditional hold or publish it as
        // an independent exposure.
        View(detections.header, pixels, rejected);
        PublishStatus(camera, keys, false, false);
        m_prediction->publish(Registered(detections.header, *camera));
        return;
      }
      // Both estimates share the J1 datum. Condition the independent fit,
      // then add that common covariance once, as for Publish below.
      auto inclination = [&]()
      { return CameraTilt({camera->pose, camera->covariance + Alignment(camera->pose)}); };
      const auto visual = inclination();
      const bool fused = sample && FuseTilt(*camera, sample->angle, prints, k, limit);
      const auto angle = inclination();
      if (visual && angle)
      {
        Depression msg;
        msg.header = detections.header;
        msg.visual_rad = visual->radians;
        msg.visual_variance_rad2 = visual->variance;
        msg.downward_rad = angle->radians;
        msg.variance_rad2 = angle->variance;
        msg.gravity_used = fused;
        msg.gravity_rad = msg.gravity_variance_rad2 = std::numeric_limits<double>::quiet_NaN();
        if (fused)
        {
          msg.gravity_header.frame_id = m_hallway ? detections.header.frame_id : "imu_link";
          msg.gravity_header.stamp = rclcpp::Time(sample->ns);
          msg.gravity_rad = sample->angle.radians;
          msg.gravity_variance_rad2 = sample->angle.variance;
        }
        m_tilt->publish(msg);
      }
      View(detections.header, pixels, rejected && prints.size() < 2, camera);
      Publish(detections.header, *camera);
      PublishStatus(camera, keys, false, false);
    }
    catch (const cv::Exception& e)
    {
      m_ship = {};
      m_kinect = {};
      StateAt();
      PublishStatus({}, {}, false, false);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Tag solve skipped: %s", e.what());
    }
  }

  // Signed nanoseconds on the ROS clock. The process generation, map
  // revision and local mount interval together identify a pose. Source
  // time alone cannot distinguish a restarted worker or a new map.
  void Evidence(int64_t entry, const char* mode, size_t corners, const StationFit* fit = nullptr)
  {
    if (!m_epoch->get_subscription_count())
      return;
    std::ostringstream out;
    out << std::setprecision(17) << "v1 " << m_last << ' ' << entry << ' ' << now().nanoseconds()
        << ' ' << m_generation << ' ' << rclcpp::Time(m_revision).nanoseconds() << ' '
        << m_station->Revision() << ' ' << m_station->Changing() << ' ' << mode << ' ' << corners
        << ' ' << m_station->Observed() << ' ' << m_station->Refined() << ' '
        << (m_track.empty() ? "unknown" : m_track) << " 640 480";
    for (double v : m_scene.stationK.val)
      out << ' ' << v;
    for (int i = 0; i < 5; ++i)
      out << ' ' << m_scene.stationD.at<double>(i);
    out << ' ' << m_station->RailStatus();
    const auto& lines = m_station->Visible();
    for (const auto* line : {&lines.near, &lines.far})
      if (*line)
        out << ' ' << (*line)->uv[0].x << ' ' << (*line)->uv[1].x;
      else
        out << " nan nan";
    out << ' ' << (fit && m_station->Confirmed(m_last, *fit));
    std_msgs::msg::String msg;
    msg.data = out.str();
    m_epoch->publish(msg);
  }

  void Frame(const Image& msg, const Grid& grid)
  {
    const auto entry = now().nanoseconds();
    if (!m_board || msg.header != grid.header ||
        !(StationDetection(grid) || (m_imageRecovery && StationImageSearch(grid))) ||
        msg.width != 640 || msg.height != 480 || msg.encoding != "bgr8" ||
        msg.step < 3 * msg.width || msg.data.size() < size_t(msg.step) * msg.height ||
        !Ready(msg.header, m_board->header))
      return;
    try
    {
      auto board = Independent(m_board->pose);
      const auto calibrated = m_scene.StationBoard(board.pose);
      board.covariance =
          Transport(board.covariance, calibrated.translation() - board.pose.translation());
      board.pose = calibrated;
      std::optional<StationFit> fit;
      cv::Mat bgr(msg.height, msg.width, CV_8UC3, const_cast<uint8_t*>(msg.data.data()), msg.step);
      if (grid.found)
        fit = StationGrid(StationPixels(grid), m_scene.stationK, m_scene.stationD, board,
                          m_imageRecovery ? bgr : cv::Mat{});
      else
      {
        // No detector pixels enter this fit. Search for visible corners
        // near the last accepted print projection.
        cv::Mat gray;
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
        fit = Station(gray, m_scene.stationK, m_scene.stationD, board, m_stationSeed,
                      m_imageRecovery);
        // Bound the wider partial-board search to one attempt per
        // second of camera time while the local search has no support.
        if (!fit && m_last >= m_nextGridSearch)
        {
          m_nextGridSearch = m_last + 1000000000;
          if (m_imageRecovery)
            fit = StationInnerGrid(gray, m_scene.stationK, m_scene.stationD, board);
          if (!fit)
            fit =
                StationUpperGrid(gray, m_scene.stationK, m_scene.stationD, board, m_imageRecovery);
        }
      }
      // A rejected full grid is evidence against a stale mount. Only a
      // valid detector miss may use rail-only display support.
      if (!fit && (grid.found || !grid.valid))
      {
        m_station->Interrupt();
        StateAt();
        Evidence(entry, "rejected", 0);
        return;
      }
      const auto mount = m_station->Update(m_last, bgr, fit);
      Evidence(entry,
               !mount      ? "missing"
               : !fit      ? "predicted"
               : fit->full ? "full"
                           : "partial",
               fit ? fit->support.uv.size() : 0, fit ? &*fit : nullptr);
      if (m_alignment->get_subscription_count())
      {
        // Keep the independent board registration and its schema intact.
        const auto& lines = m_station->Visible();
        std::ostringstream row;
        row << m_last << ' '
            << (!mount      ? "missing"
                : !fit      ? "predicted"
                : fit->full ? "full"
                            : "partial")
            << ' ' << m_station->Observed() << ' ' << m_station->Refined() << ' '
            << m_station->Quality() << ' ' << lines.conflict;
        for (const auto* line : {&lines.near, &lines.far})
          if (*line)
            row << ' ' << (*line)->offset << ' ' << (*line)->slope;
          else
            row << " nan nan";
        std_msgs::msg::String diagnostics;
        diagnostics.data = row.str();
        m_alignment->publish(diagnostics);
      }
      if (!mount)
        return StateAt();
      StateAt(fit ? State::MOUNT : State::PREDICTED, Read(Registered(msg.header, *mount).pose),
              m_station->Observed());
      if (!fit)
      {
        m_prediction->publish(Registered(msg.header, *mount));
        return;
      }
      // Seed only the next image search. A held mount can disagree with
      // the current print after partial reacquisition. The observed
      // pixels must still pass Station and the independent mount checks.
      m_stationSeed = fit->camera.pose.inv() * board.pose;
      m_mountPose->publish(Registered(msg.header, *mount));
      Publish(msg.header, fit->camera);
      if (m_registration->get_subscription_count())
      {
        const auto optical = fit->camera.pose.inv();
        std::vector<cv::Point2d> projected;
        cv::projectPoints(fit->support.xyz, optical.rvec(), optical.translation(), m_scene.stationK,
                          m_scene.stationD, projected);
        const double rms = cv::norm(projected, fit->support.uv) / std::sqrt(projected.size());
        std::ostringstream row;
        row << m_last << ' ' << (fit->full ? "full" : "partial") << ' ' << projected.size() << ' '
            << rms << ' ' << now().nanoseconds();
        std_msgs::msg::String diagnostics;
        diagnostics.data = row.str();
        m_registration->publish(diagnostics);
      }
    }
    catch (const cv::Exception& e)
    {
      StateAt();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Grid solve skipped: %s", e.what());
    }
  }

  Stamped Registered(const Header& exposure, Estimate pose) const
  {
    pose.covariance += Alignment(pose.pose);
    Stamped msg;
    msg.header = exposure;
    msg.header.frame_id = OASIS::TRAIN::BASE_FRAME;
    msg.pose = Message(pose);
    return msg;
  }

  void Publish(const Header& exposure, const Estimate& pose)
  {
    // Static common translation cannot produce a velocity
    const auto motion = m_velocity.Update(m_last, pose);
    const auto msg = Registered(exposure, pose);
    m_pose->publish(msg);
    if (!motion)
      return;
    auto publish = [](auto& publisher, const Header& header, const Vector& v, const Cov& cov)
    {
      Twist t;
      t.header = header;
      auto& l = t.twist.twist.linear;
      auto& a = t.twist.twist.angular;
      l.x = v[0];
      l.y = v[1];
      l.z = v[2];
      a.x = v[3];
      a.y = v[4];
      a.z = v[5];
      std::copy_n(cov.val, 36, t.twist.covariance.begin());
      publisher->publish(t);
    };
    const auto axes = Axes(pose.pose.rotation().t());
    const auto local = axes * motion->rate;
    publish(m_twist, msg.header, motion->rate, motion->covariance);
    publish(m_body, exposure, local, axes * motion->covariance * axes.t());
    Speed speed;
    speed.data = local[2];
    m_forward->publish(speed);
  }

  using State = oasis_room_msgs::msg::CameraState;
  rclcpp::Publisher<State>::SharedPtr m_localization;
  int64_t m_clock{};
  rclcpp::Subscription<Twist>::SharedPtr m_zupt;
  std::deque<Imu::ConstSharedPtr> m_forces;
  OASIS::TRAIN::StationaryInterval m_rest;
  OASIS::TRAIN::FalconView m_ship;
  OASIS::TRAIN::HallwayView m_kinect;
  const Scene m_scene{SurveyPath()};
  Scene m_mapped{m_scene};
  const Query::Response m_nominal = StaticScene(m_scene);
  cv::Size m_grid{1920, 1080};
  bool m_hallway = false, m_laptop = false;
  message_filters::Subscriber<Detections> m_native;
  message_filters::Subscriber<Info> m_info;
  std::optional<message_filters::TimeSynchronizer<Detections, Info>> m_pair;
  int64_t m_last = 0;
  Velocity m_velocity;
  TiltHistory m_gravity;
  rclcpp::Subscription<Imu>::SharedPtr m_accel;
  rclcpp::Subscription<Gravity>::SharedPtr m_down;
  rclcpp::Publisher<Depression>::SharedPtr m_tilt;
  builtin_interfaces::msg::Time m_revision;
  Stamped::ConstSharedPtr m_origin, m_board;
  Map::ConstSharedPtr m_map;
  cv::Mat m_factors;
  rclcpp::Subscription<Map>::SharedPtr m_mapSub;
  rclcpp::Subscription<Stamped>::SharedPtr m_originSub, m_boardSub;
  bool m_imageRecovery = false;
  std::optional<StationCalibration> m_station;
  std::string m_track;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_epoch;
  std::string m_id;
  int64_t m_generation = 0;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_regions;
  cv::Matx33d m_k{};
  std::vector<double> m_distortion;
  CameraMount m_cameraMount;
  int64_t m_nextGridSearch = 0;
  cv::Affine3d m_stationSeed{m_scene.stationFromBoard};
  message_filters::Subscriber<Image> m_frames;
  message_filters::Subscriber<Grid> m_grids;
  std::optional<message_filters::TimeSynchronizer<Image, Grid>> m_stationPair;
  rclcpp::Subscription<Detections>::SharedPtr m_quads;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_registration, m_alignment;
  rclcpp::Publisher<Stamped>::SharedPtr m_pose, m_mountPose, m_prediction;
  rclcpp::Publisher<Twist>::SharedPtr m_twist, m_body;
  rclcpp::Publisher<Speed>::SharedPtr m_forward;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::WorldCamera)
