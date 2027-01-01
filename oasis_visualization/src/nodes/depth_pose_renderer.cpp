/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "apriltag/tag_overlay.hpp"
#include "cone_pipeline.hpp"
#include "localization/station.hpp"
#include "pose/pose_overlay.hpp"
#include "render/render_stage.hpp"
#include "ros/camera_history.hpp"
#include "ros/guide_calibration.hpp"
#include "ros/landmarks.hpp"
#include "ros/station_grid.hpp"
#include "ros/wall_prints.hpp"
#include "train/desk_camera.hpp"
#include "train/overlay.hpp"
#include "train/references.hpp"
#include "train/registration.hpp"
#include "train/station_rim.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <oasis_msgs/msg/camera_tilt.hpp>
#include <oasis_msgs/msg/combined_pose_array.hpp>
#include <oasis_msgs/msg/laptop_state.hpp>
#include <oasis_msgs/msg/pose_landmarks_array.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

using namespace std::chrono_literals;

namespace
{
// Bound retained HD buffers even if the source overruns the render thread
constexpr size_t MAX_BUFFERED_IMAGES = 10;
// Cover the display delay and the grace period at up to 30 pose results/s
constexpr size_t OVERLAY_HISTORY = 16;
// Half of one 15 Hz color interval, for matching independent depth and RGB
constexpr auto MAX_COLOR_LEAD = 34ms;
// Allow a late Station fit half a 15 Hz frame, leaving the other half
// for drawing before the next exposure is due.
constexpr auto STATION_FIT_GRACE = 34ms;
// Allow two missed 15 Hz color samples before dropping a tag outline
constexpr auto MAX_TAG_AGE = 150ms;
// Same as OpticalInput for fixed Kinect depth. Allow one lost 15 Hz
// registration and rounding of the two color intervals to 135 ms.
constexpr auto MAX_HALLWAY_POSE_AGE = 135ms;
constexpr auto DEMAND_INTERVAL = 200ms;

std::chrono::nanoseconds CaptureTime(const builtin_interfaces::msg::Time& stamp)
{
  return std::chrono::seconds{stamp.sec} + std::chrono::nanoseconds{stamp.nanosec};
}
} // namespace

namespace oasis_visualization
{
class ImageAnnotator : public rclcpp::Node
{
public:
  explicit ImageAnnotator(const rclcpp::NodeOptions& options) : ImageAnnotator(options, true) {}

protected:
  ImageAnnotator(const rclcpp::NodeOptions& options, bool includeTags)
    : Node(includeTags ? "image_annotator" : "depth_pose_renderer", options),
      m_includeTags(includeTags)
  {
    m_confirm = declare_parameter<bool>("confirm_new_pose", false);
    m_maxAge = std::chrono::milliseconds{declare_parameter<int>("max_pose_age_ms", 150)};
    if (m_maxAge < 0ms)
      throw std::invalid_argument("max_pose_age_ms must be nonnegative");
    m_delay = std::chrono::milliseconds{declare_parameter<int>("presentation_delay_ms", 85)};
    if (m_delay < 0ms || m_delay > 250ms)
      throw std::invalid_argument("presentation_delay_ms must be between 0 and 250");
    const std::string view = declare_parameter<std::string>("scene_view", "");
    if (!view.empty())
    {
      m_satellite = view == "satellite";
      m_laptop = view == "desk" || m_satellite;
      if (!includeTags || (!m_laptop && view != "hallway" && view != "falcon" && view != "station"))
        throw std::invalid_argument("Unknown scene view");
      m_hallway = view == "hallway";
      m_falcon = view == "falcon";
      m_station = view == "station";
      using View = OASIS::TRAIN::Overlay::View;
      std::shared_ptr<OASIS::TRAIN::HallwayGpu> gpu;
      if (m_hallway && declare_parameter<bool>("hallway_gpu", true))
        gpu = OASIS::TRAIN::HallwayGpu::Create(
            [logger = get_logger()](bool success, const std::string& detail)
            {
              if (success)
                RCLCPP_INFO(logger, "Hallway OpenCL active: %s", detail.c_str());
              else
                RCLCPP_WARN(logger, "Hallway OpenCL using CPU fallback: %s", detail.c_str());
            });
      m_scene.emplace(m_laptop    ? View::Desk
                      : m_station ? View::Station
                      : m_hallway ? View::Hallway
                                  : View::Falcon,
                      std::move(gpu));
      if (!m_scene->AssetWarnings().empty())
        RCLCPP_WARN(get_logger(), "%s", m_scene->AssetWarnings().c_str());
      const auto& survey = m_scene->Survey();
      m_cones.emplace(*this, view, m_hallway ? survey.hallwayK : survey.falconK);
      m_query = create_client<Query>("/oasis/scene_at");
      if (m_station)
        m_gridMap = create_subscription<Camera>(
            "/oasis/world/checkerboard", OASIS::LOCALIZATION::MapQuality(),
            [this](const Camera& map)
            {
              std::lock_guard lock(m_mutex);
              m_boardInT0 = map.header.frame_id == OASIS::TRAIN::BASE_FRAME
                                ? OASIS::LOCALIZATION::ReadPose(map.pose.pose)
                                : std::nullopt;
              m_stationMapNs = CaptureTime(map.header.stamp).count();
              // Never project a buffered fix against a replacement landmark
              m_cameras.clear();
              m_stationPredictions.clear();
              m_support.clear();
            });
      if (!m_laptop)
      {
        m_tagMap = create_subscription<OASIS::LOCALIZATION::Map>(
            "/oasis/world/apriltags", OASIS::LOCALIZATION::MapQuality(),
            [this](const OASIS::LOCALIZATION::Map& msg)
            {
              auto poses = OASIS::LOCALIZATION::ReadTags(msg);
              if (!poses)
              {
                RCLCPP_WARN(get_logger(), "Ignoring invalid T0 AprilTag map");
                return;
              }
              std::lock_guard lock(m_mutex);
              if (msg.header.stamp != m_tagRevision)
              {
                m_deskInput.Reset(CaptureTime(msg.header.stamp));
                m_satelliteInput.Reset(CaptureTime(msg.header.stamp));
                m_room.Map(msg.header.stamp);
              }
              if (m_hallway)
                m_pendingTags = *poses;
              m_tagRevision = msg.header.stamp;
            });
      }
      if (m_hallway)
      {
        declare_parameter<bool>("follow_boxcar", true);
        m_articulated = declare_parameter<bool>("articulated_laptops", false);
        if (m_articulated)
          m_laptopStatus =
              create_publisher<std_msgs::msg::String>("~/view/macbook", rclcpp::SensorDataQoS());
        const auto qos = rclcpp::SensorDataQoS();
        m_wallPrints = create_publisher<std_msgs::msg::String>("~/view/wall_prints", qos);
        m_eye = create_publisher<ViewPose>("~/view/pose", qos);
        m_eyeInfo = create_publisher<Info>("~/view/camera_info", qos);
        m_panel = create_publisher<ViewPose>("~/view/desk_pose", qos);
        m_ship = create_publisher<ViewPose>("~/view/falcon_pose", qos);
        m_tv = create_subscription<geometry_msgs::msg::PoseStamped>(
            "/oasis/world/tv", OASIS::LOCALIZATION::MapQuality(),
            [this](const geometry_msgs::msg::PoseStamped& msg)
            {
              const auto pose = OASIS::LOCALIZATION::ReadPose(msg.pose);
              if (msg.header.frame_id != OASIS::TRAIN::BASE_FRAME || !pose)
                return;
              std::lock_guard lock(m_mutex);
              m_tvPose = *pose;
            });
        m_screen = image_transport::create_subscription(
            *this, "train_hud",
            [this](Image::ConstSharedPtr image)
            {
              if (image->header.frame_id != "train_hud" || image->encoding != "bgr8" ||
                  image->width != 1280 || image->height != 720 || image->step < image->width * 3 ||
                  image->data.size() != size_t(image->step) * image->height)
                return;
              std::lock_guard lock(m_mutex);
              m_screenFrame = std::move(image);
              m_screenTime = Clock::now();
            },
            "h265", rclcpp::QoS(3));
        m_turn = create_service<Trigger>(
            "~/orbit",
            [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
            {
              std::lock_guard lock(m_mutex);
              const auto now = Clock::now();
              if (m_playback.Running())
                response->message = "Hallway orbit already in progress";
              // Require a live reader and a camera fix within the last second
              else if (!m_deskPoses || !m_images || now - m_lastFix > 1s)
                response->message = "Waiting for a registered Hallway view and three desks";
              else
              {
                m_playback.Start(now);
                response->success = true;
                response->message = "Started one Hallway orbit";
              }
            });
      }
      m_desks = create_subscription<OASIS::LOCALIZATION::DeskMap>(
          "/oasis/world/desks", OASIS::LOCALIZATION::MapQuality(),
          [this](const OASIS::LOCALIZATION::DeskMap& msg)
          {
            auto poses = OASIS::LOCALIZATION::ReadDesks(msg);
            if (!poses)
            {
              RCLCPP_WARN(get_logger(), "Ignoring invalid T0 desk map");
              return;
            }
            if (!m_station)
              m_cones->SetDesks(*poses);
            std::lock_guard lock(m_mutex);
            // Before the first tag revision the installed survey is usable
            if (!m_hallway || !m_deskPoses)
              m_deskPoses = *poses;
            if (!m_hallway)
              return;
            m_pendingDesks = *poses;
            m_deskRevision = msg.header.stamp;
          });
    }
    const std::string output = (m_falcon || m_station || view == "desk") ? "train_image"
                               : includeTags                             ? "annotated"
                                                                         : "pose_image";
    m_output = image_transport::create_publisher(*this, output, rclcpp::QoS(1));
    if ((view == "desk" || m_falcon) && declare_parameter("hud_visibility", false))
    {
      m_visible = create_subscription<std_msgs::msg::String>(
          "/oasis/train_hud/visible", 1,
          [this](const std_msgs::msg::String& msg)
          {
            const bool hidden =
                m_falcon ? msg.data == "desk" : msg.data == "falcon" || msg.data == "slam";
            const auto now = Clock::now();
            if (!hidden)
            {
              m_hideAfter = {};
              if (!m_images)
                UpdateSubscriptions();
            }
            else if (m_hideAfter == Clock::time_point{})
              // Keep rendering through the skin's VisibleChange animation
              m_hideAfter = now + 1500ms;
            m_expires = now + 1s;
          });
      m_timing = create_publisher<std_msgs::msg::String>("train_image/timing", 4);
    }
    m_demand = create_wall_timer(DEMAND_INTERVAL, [this] { UpdateSubscriptions(); });
    if (m_hallway)
    {
      auto failed = [this](const std::exception& e)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Hallway frame skipped: %s",
                             e.what());
      };
      m_delivery.emplace(failed);
      m_projection.emplace(failed);
    }
    m_worker = std::thread([this] { RenderFrames(); });
  }

public:
  ~ImageAnnotator() override
  {
    {
      std::lock_guard lock(m_mutex);
      m_stopping = true;
    }
    m_ready.notify_one();
    m_worker.join();
    m_projection.reset();
    m_delivery.reset();
  }

private:
  using Query = OASIS::TRAIN::Query;
  using Tilt = oasis_msgs::msg::CameraTilt;
  using Board = oasis_msgs::msg::CheckerboardDetection;
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
  using Image = sensor_msgs::msg::Image;
  using Info = sensor_msgs::msg::CameraInfo;
  using ViewPose = geometry_msgs::msg::PoseStamped;
  using ViewPublisher = rclcpp::Publisher<ViewPose>::SharedPtr;

  // Display diagnostics only. Match the annotated exposure, including
  // virtual motion, without publishing a physical camera or TF update.
  void PublishView(const Image& image,
                   const Query::Response* scene,
                   const std::optional<OASIS::TRAIN::DeskHistory::Sample>& desk,
                   const std::optional<OASIS::TRAIN::HudView>& view,
                   bool orbiting)
  {
    if (!view)
      return;
    auto publish = [&](const ViewPublisher& publisher, const cv::Affine3d& pose)
    {
      ViewPose msg;
      msg.header.stamp = image.header.stamp;
      msg.header.frame_id = OASIS::TRAIN::BASE_FRAME;
      msg.pose = OASIS::TRAIN::Distribution(pose, cv::Matx33d::zeros(), 0.).pose;
      publisher->publish(msg);
    };
    if (view->orbit && m_wallPrints->get_subscription_count())
      m_wallPrints->publish(OASIS::TRAIN::WallPrintTrace(
          CaptureTime(image.header.stamp).count(),
          scene && scene->hallway_valid ? CaptureTime(scene->hallway_observation.stamp).count() : 0,
          *view->orbit));
    if (m_eye->get_subscription_count())
      publish(m_eye, view->fromT0.inv());
    if (desk && m_panel->get_subscription_count())
      publish(m_panel, desk->optical);
    if (scene && scene->falcon_valid && m_ship->get_subscription_count())
      if (auto pose = OASIS::LOCALIZATION::ReadPose(scene->falcon.pose))
        publish(m_ship, *pose);
    if (m_eyeInfo->get_subscription_count())
    {
      Info info;
      info.header.stamp = image.header.stamp;
      info.header.frame_id = orbiting ? "hallway_orbit_optical" : "hallway_view_optical";
      info.width = image.width;
      info.height = image.height;
      info.r[0] = info.r[4] = info.r[8] = 1.;
      for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col)
          info.k[3 * row + col] = info.p[4 * row + col] = view->lens.k(row, col);
      m_eyeInfo->publish(info);
    }
  }
  using Camera = OASIS::LOCALIZATION::Stamped;
  using Combined = oasis_msgs::msg::CombinedPoseArray;
  using Poses = oasis_msgs::msg::PoseLandmarksArray;

  using Clock = std::chrono::steady_clock;
  using Trigger = std_srvs::srv::Trigger;

  struct LaptopInput
  {
    using History = OASIS::TRAIN::DeskHistory;
    rclcpp::Subscription<Info>::SharedPtr info;
    OASIS::TRAIN::LaptopHistory articulated;
    std::map<History::Time, cv::Affine3d> bases;
    std::map<History::Time, double> angles;
    std::map<History::Time, cv::Matx33d> attitudes;
    std::deque<Info::ConstSharedPtr> calibrations;

    void Reset(History::Time revision = {})
    {
      (void)revision;
      articulated = {};
      bases.clear();
      angles.clear();
      attitudes.clear();
      calibrations.clear();
    }

    std::pair<std::optional<History::Sample>, Info::ConstSharedPtr> At(
        const OASIS::ROOM::State& row) const
    {
      std::optional<History::Sample> sample;
      if (row.status != OASIS::ROOM::State::UNAVAILABLE)
        if (auto pose = OASIS::LOCALIZATION::ReadPose(row.pose.pose))
          sample = History::Sample{CaptureTime(row.observation), *pose};
      if (sample)
        for (const auto& cal : calibrations)
          if (CaptureTime(cal->header.stamp) == sample->source)
            return {sample, cal};
      return {sample, nullptr};
    }
  };

  struct BufferedImage
  {
    Clock::time_point due;
    Image::UniquePtr image;
  };

  struct Overlay
  {
    std_msgs::msg::Header header;
    std::vector<OASIS::POSE::Person> people;
  };

  bool Requested() const
  {
    const auto readers = m_output.getNumSubscribers();
    if (readers == 0)
      return false;
    const auto now = Clock::now();
    if (readers > 1 || m_hideAfter == Clock::time_point{} || now < m_hideAfter || now >= m_expires)
      return true;

    // Kodi keeps a reader on each HEVC topic. Only suppress a known hidden
    // singleton. Other transports, recordings and ambiguous graphs stay live.
    const auto clients = get_subscriptions_info_by_topic(m_output.getTopic() + "/h265");
    return clients.size() != 1 || clients.front().node_name() != "kodi_megapegasus";
  }

  void SubscribeLaptops()
  {
    m_attitudeSub = create_subscription<Attitude>(
        "/oasis/macbook/imu/relative", rclcpp::SensorDataQoS(),
        [this](const Attitude& m)
        {
          if (m.header.frame_id != "macbook_base" || m.orientation_covariance[0] < 0)
            return;
          geometry_msgs::msg::Pose p;
          p.orientation = m.orientation;
          if (auto transform = OASIS::LOCALIZATION::ReadPose(p))
          {
            std::lock_guard lock(m_mutex);
            auto& rows = m_deskInput.attitudes;
            rows.insert_or_assign(CaptureTime(m.header.stamp), transform->rotation());
            while (rows.size() > 128)
              rows.erase(rows.begin());
          }
        });
    m_lidSub = create_subscription<Joint>(
        "/oasis/macbook/lid", rclcpp::SensorDataQoS(),
        [this](const Joint& msg)
        {
          if (msg.header.frame_id != "macbook_base" || msg.name.size() != 1 ||
              msg.name.front() != "macbook_hinge" || msg.position.size() != 1)
            return;
          std::lock_guard lock(m_mutex);
          auto& history = m_deskInput.angles;
          const auto t = CaptureTime(msg.header.stamp);
          if (t >= CaptureTime(m_tagRevision))
            history.insert_or_assign(t, msg.position.front());
          while (history.size() > 128)
            history.erase(history.begin());
        });
    m_stateSub = create_subscription<State>(
        "/oasis/macbook/laptop_state", rclcpp::SensorDataQoS(),
        [this](const State& s)
        {
          auto base = OASIS::LOCALIZATION::ReadPose(s.base.pose);
          auto optical = OASIS::LOCALIZATION::ReadPose(s.optical.pose);
          auto panel = OASIS::LOCALIZATION::ReadPose(s.panel);
          if (!base || !optical || !panel || s.header.frame_id != OASIS::TRAIN::BASE_FRAME ||
              !OASIS::TRAIN::ValidCovariance(cv::Matx<double, 6, 6>(s.base.covariance.data())) ||
              !OASIS::TRAIN::ValidCovariance(cv::Matx<double, 6, 6>(s.optical.covariance.data())))
            return;
          OASIS::TRAIN::Laptop sample{CaptureTime(s.header.stamp),
                                      CaptureTime(s.visual_stamp),
                                      CaptureTime(s.lid_stamp),
                                      s.generation,
                                      s.calibration,
                                      *base,
                                      *optical,
                                      s.opening};
          if (!sample.Valid() || cv::norm(sample.Panel().matrix - panel->matrix) > 1e-6)
            return;
          std::lock_guard lock(m_mutex);
          if (sample.visual >= CaptureTime(m_tagRevision))
            m_deskInput.articulated.Add(sample);
        });
    m_baseSub = create_subscription<Camera>(
        "/oasis/satellite/independent_base_pose", rclcpp::SensorDataQoS(),
        [this](const Camera& s)
        {
          auto base = OASIS::LOCALIZATION::ReadPose(s.pose.pose);
          if (!base || s.header.frame_id != OASIS::TRAIN::BASE_FRAME ||
              !OASIS::TRAIN::ValidCovariance(cv::Matx<double, 6, 6>(s.pose.covariance.data())))
            return;
          std::lock_guard lock(m_mutex);
          auto& history = m_satelliteInput.bases;
          if (CaptureTime(s.header.stamp) >= CaptureTime(m_tagRevision))
            history.insert_or_assign(CaptureTime(s.header.stamp), *base);
          while (history.size() > 32)
            history.erase(history.begin());
        });
  }

  void UpdateSubscriptions()
  {
    if (!Requested())
    {
      if (m_images)
      {
        m_images.reset();
        m_poses.reset();
        m_combined.reset();
        m_tags.reset();
        m_camera.reset();
        m_stationPrediction.reset();
        m_stationEvidence.reset();
        m_info.reset();
        m_lidSub.reset();
        m_attitudeSub.reset();
        m_stateSub.reset();
        m_baseSub.reset();
        m_deskInput.info.reset();
        m_satelliteInput.info.reset();
        m_roomSub.reset();
        m_rgbInfo.reset();
        m_falconInfo.reset();
        m_deskCar.reset();
        m_board.reset();
        m_depth.reset();
        m_color.reset();
        m_tilt.reset();
        std::lock_guard lock(m_mutex);
        m_playback = {};
        m_room.Clear();
        m_lastFix = {};
        m_imagesByDeadline.clear();
        m_overlays.clear();
        m_detections.clear();
        m_cameras.clear();
        m_stationPredictions.clear();
        m_support.clear();
        m_calibrations.clear();
        m_deskInput.Reset(CaptureTime(m_tagRevision));
        m_satelliteInput.Reset(CaptureTime(m_tagRevision));
        m_lastImage = {};
        m_rgbCalibrations.clear();
        m_falconCalibrations.clear();
        m_deskCars.clear();
        m_poseResults.clear();
        m_boards.clear();
        m_ranges.clear();
        m_colors.clear();
        m_tilts.clear();
        m_pending.reset();
      }
    }
    else if (!m_images)
    {
      const auto qos = rclcpp::QoS(1).best_effort();
      if (m_scene)
      {
        auto subscribe = [this, &qos](const char* topic, auto& history)
        {
          return create_subscription<Info>(topic, qos,
                                           [this, &history](Info::ConstSharedPtr info)
                                           {
                                             std::lock_guard lock(m_mutex);
                                             history.push_front(std::move(info));
                                             if (history.size() > OVERLAY_HISTORY)
                                               history.pop_back();
                                           });
        };
        m_rgbInfo = subscribe("/oasis/hallway/hd/camera_info", m_rgbCalibrations);
        if (!m_falcon)
          m_falconInfo = subscribe("/oasis/falcon/hd/camera_info", m_falconCalibrations);
        if (!m_laptop)
        {
          m_roomSub = create_subscription<OASIS::ROOM::State>(
              "/oasis/world/cameras", rclcpp::QoS(100).reliable(),
              [this](const OASIS::ROOM::State& row)
              {
                std::lock_guard lock(m_mutex);
                if (!m_room.Add(row) && row.camera == "station")
                  m_room.Annotate(row);
              });
          m_deskInput.info = subscribe("/oasis/desk/hd/camera_info", m_deskInput.calibrations);
        }
        if (m_hallway)
          m_satelliteInput.info =
              subscribe("/oasis/satellite/hd/camera_info", m_satelliteInput.calibrations);
        if (m_hallway && m_articulated)
          SubscribeLaptops();
      }
      if (m_hallway)
      {
        m_tilt = create_subscription<Tilt>("/oasis/hallway/tilt", rclcpp::QoS(4).best_effort(),
                                           [this](Tilt::ConstSharedPtr tilt)
                                           {
                                             std::lock_guard lock(m_mutex);
                                             m_tilts.push_front(std::move(tilt));
                                             if (m_tilts.size() > OVERLAY_HISTORY)
                                               m_tilts.pop_back();
                                           });
        // Color uses the same rectified grid but has its own 15 Hz clock
        m_color = create_subscription<Image>(
            "image_color_rect", rclcpp::QoS(4).best_effort(),
            [this](Image::ConstSharedPtr color)
            {
              if ((color->encoding != sensor_msgs::image_encodings::BGR8 &&
                   color->encoding != sensor_msgs::image_encodings::RGB8) ||
                  color->width != 1920 || color->height != 1080 || color->step < 5760 ||
                  color->data.size() != static_cast<size_t>(color->step) * color->height)
                return;
              std::lock_guard lock(m_mutex);
              m_colors.push_front(std::move(color));
              if (m_colors.size() > MAX_BUFFERED_IMAGES)
                m_colors.pop_back();
            });
        // The registered 16UC1 stream shares Viridis exposures and pixels
        m_depth = create_subscription<Image>(
            "image_depth_rect", rclcpp::QoS(4).best_effort(),
            [this](Image::ConstSharedPtr depth)
            {
              if (depth->encoding != "16UC1" || depth->is_bigendian || depth->width != 1920 ||
                  depth->height != 1080 || depth->step < 3840 || depth->step % 2 ||
                  depth->data.size() != static_cast<size_t>(depth->step) * depth->height)
                return;
              std::lock_guard lock(m_mutex);
              m_ranges.push_front(std::move(depth));
              if (m_ranges.size() > MAX_BUFFERED_IMAGES)
                m_ranges.pop_back();
            });
      }
      if (m_laptop || m_station)
      {
        const auto topic = m_station     ? "/oasis/station/mount_pose"
                           : m_satellite ? "/oasis/satellite/pose"
                                         : "/oasis/desk/pose";
        const auto receive = [this](bool predicted)
        {
          return [this, predicted](Camera::ConstSharedPtr pose)
          {
            if (pose->header.frame_id != OASIS::TRAIN::BASE_FRAME)
              return;
            std::lock_guard lock(m_mutex);
            auto& history = predicted ? m_stationPredictions : m_cameras;
            history.push_front(std::move(pose));
            if (history.size() > OVERLAY_HISTORY)
              history.pop_back();
            if (m_station)
              m_ready.notify_one();
          };
        };
        m_camera = create_subscription<Camera>(topic, rclcpp::SensorDataQoS(), receive(false));
        // A prediction can only be used on its own exposure
        if (m_station)
        {
          m_stationEvidence = create_subscription<std_msgs::msg::String>(
              "/oasis/station/mount_evidence", 5,
              [this](const std_msgs::msg::String& message)
              {
                if (auto support = OASIS::TRAIN::ReadStationSupport(message.data))
                {
                  std::lock_guard lock(m_mutex);
                  m_support.push_front(*support);
                  if (m_support.size() > OVERLAY_HISTORY)
                    m_support.pop_back();
                  m_ready.notify_one();
                }
              });
          m_stationPrediction = create_subscription<Camera>("/oasis/station/predicted_pose",
                                                            rclcpp::SensorDataQoS(), receive(true));
        }
      }
      if (m_laptop)
      {
        if (!m_satellite)
          m_deskCar =
              create_subscription<Camera>("/oasis/desk/boxcar_pose", rclcpp::SensorDataQoS(),
                                          [this](Camera::ConstSharedPtr car)
                                          {
                                            std::lock_guard lock(m_mutex);
                                            m_deskCars.push_front(std::move(car));
                                            if (m_deskCars.size() > OVERLAY_HISTORY)
                                              m_deskCars.pop_back();
                                          });
        m_info = create_subscription<Info>("camera_info", rclcpp::QoS(10),
                                           [this](Info::ConstSharedPtr info)
                                           {
                                             std::lock_guard lock(m_mutex);
                                             m_calibrations.push_front(std::move(info));
                                             if (m_calibrations.size() > OVERLAY_HISTORY)
                                               m_calibrations.pop_back();
                                           });
      }
      else if (m_scene)
      {
        m_board = create_subscription<Board>("/oasis/station/checkerboard_detection",
                                             rclcpp::SensorDataQoS(),
                                             [this](Board::ConstSharedPtr msg)
                                             {
                                               // Save misses too. A failed observation cancels the previous
                                               // colored pattern even on cameras with independent frame clocks.
                                               std::lock_guard lock(m_mutex);
                                               m_boards.push_front(std::move(msg));
                                               if (m_boards.size() > OVERLAY_HISTORY)
                                                 m_boards.pop_back();
                                               if (m_station)
                                                 m_ready.notify_one();
                                             });
      }
      if (!m_station && m_includeTags)
      {
        m_tags = create_subscription<Tags>(
            "apriltags",
            m_laptop    ? rclcpp::QoS(10)
            : m_hallway ? rclcpp::SensorDataQoS()
                        : qos,
            [this](Tags::ConstSharedPtr msg)
            {
              std::lock_guard lock(m_mutex);
              if (msg->header.frame_id.empty() ||
                  (!m_hallway && !m_falcon && !m_laptop && msg->detections.empty()))
                return;
              m_detections.push_front(std::move(msg));
              if (m_detections.size() > OVERLAY_HISTORY)
                m_detections.pop_back();
            });
      }
      if (!m_station)
        m_combined = create_subscription<Combined>(
            "combined_pose", qos, [this](Combined::ConstSharedPtr msg) { SavePose(*msg); });
      m_images = create_subscription<Image>(
          "image", qos,
          [this](Image::UniquePtr image)
          {
            {
              std::lock_guard lock(m_mutex);
              // Preserve the oldest deadline under overload
              if (m_imagesByDeadline.size() == MAX_BUFFERED_IMAGES)
                m_imagesByDeadline.pop_back();
              m_imagesByDeadline.push_back({Clock::now() + m_delay, std::move(image)});
            }
            m_ready.notify_one();
          });
    }

    if (m_hallway && m_images)
    {
      // The Hallway HUD uses Cinder's raw stream. Other readers can stay
      // connected across HUD visits or join during a turn to record it.
      const auto readers = get_subscriptions_info_by_topic(m_output.getTopic());
      const bool open = std::ranges::any_of(
          readers, [](const auto& reader)
          { return reader.node_namespace() == "/oasis" && reader.node_name() == "kodi_cinder"; });
      std::lock_guard lock(m_mutex);
      m_playback.SetHudOpen(open);
    }

    // A native worker publishes both topics with the same stamp. Use the body
    // topic only with the Python worker, which has no combined output.
    if (m_combined && m_combined->get_publisher_count() == 0)
    {
      if (!m_poses)
        m_poses = create_subscription<Poses>("pose_landmarks", rclcpp::QoS(1).best_effort(),
                                             [this](Poses::ConstSharedPtr msg) { SavePose(*msg); });
    }
    else
      m_poses.reset();
  }

  template<typename Message>
  void SavePose(const Message& message)
  {
    if (message.header.frame_id.empty())
      return;

    if (m_laptop)
    {
      std::lock_guard lock(m_mutex);
      m_poseResults.push_front(message.header);
      if (m_poseResults.size() > OVERLAY_HISTORY)
        m_poseResults.pop_back();
    }

    // A miss cancels a tentative detection but leaves confirmed poses to
    // expire in capture time. This avoids flashes at both ends of a track.
    if (message.poses.empty())
    {
      std::lock_guard lock(m_mutex);
      m_pending.reset();
      return;
    }
    auto overlay = std::make_shared<Overlay>();
    overlay->header = message.header;
    auto points = [](const auto& group)
    {
      std::vector<cv::Point3f> result;
      result.reserve(group.size());
      for (const auto& landmark : group)
        result.emplace_back(landmark.x, landmark.y, landmark.z);
      return result;
    };
    for (const auto& pose : message.poses)
    {
      auto& person = overlay->people.emplace_back();
      if constexpr (std::is_same_v<Message, Combined>)
      {
        person.body = points(pose.body);
        person.face = points(pose.face);
        person.leftHand = points(pose.left_hand);
        person.rightHand = points(pose.right_hand);
      }
      else
        person.body = points(pose.landmarks);
    }
    std::lock_guard lock(m_mutex);
    if (m_confirm && !Closest(m_overlays, message.header, m_maxAge))
    {
      // Require consecutive, distinct captures before drawing a new overlay
      const auto stamp = CaptureTime(message.header.stamp);
      if (!m_pending || m_pending->frame_id != message.header.frame_id ||
          stamp <= CaptureTime(m_pending->stamp) ||
          stamp - CaptureTime(m_pending->stamp) > m_maxAge)
      {
        m_pending = message.header;
        return;
      }
    }
    m_pending.reset();
    m_overlays.push_front(std::move(overlay));
    if (m_overlays.size() > OVERLAY_HISTORY)
      m_overlays.pop_back();
  }

  template<typename Ptr>
  static Ptr Closest(const std::deque<Ptr>& history,
                     const std_msgs::msg::Header& header,
                     std::chrono::milliseconds maxAge,
                     std::chrono::milliseconds maxLead = MAX_COLOR_LEAD)
  {
    const auto stamp = CaptureTime(header.stamp);
    Ptr closest;
    auto distance = std::chrono::nanoseconds::max();
    for (const auto& entry : history)
    {
      const auto age = stamp - CaptureTime(entry->header.stamp);
      if (entry->header.frame_id != header.frame_id || age < -maxLead || age > maxAge)
        continue;
      if (std::chrono::abs(age) < distance)
      {
        closest = entry;
        distance = std::chrono::abs(age);
      }
    }
    return closest;
  }

  // A successful body result can still lack the detailed face crop. Bridge
  // brief losses only for a single, nearby head. Never feed a carried face
  // back into history or alter the published measurements.
  std::shared_ptr<const Overlay> DisplayPose(const std_msgs::msg::Header& header) const
  {
    auto current = Closest(m_overlays, header, m_maxAge, m_satellite ? 0ms : MAX_COLOR_LEAD);
    if (!m_satellite || !current || current->people.size() != 1)
      return current;
    const auto& person = current->people.front();
    if (!person.face.empty() || person.body.size() != 33)
      return current;
    const auto stamp = CaptureTime(header.stamp);
    for (const auto& old : m_overlays)
    {
      const auto age = stamp - CaptureTime(old->header.stamp);
      if (age < 0ms || age > std::min(m_maxAge, 200ms))
        continue;
      if (old->header.frame_id != header.frame_id || old->people.size() != 1)
        break;
      const auto& prior = old->people.front();
      if (prior.body.size() != 33)
        break;
      const auto delta = person.body.front() - prior.body.front();
      // Gate by displacement of the nose and both shoulders on the 720p grid.
      for (const int i : {0, 11, 12})
      {
        const auto d = person.body[i] - prior.body[i];
        if (!(std::hypot(d.x * 1280, d.y * 720) <= 36))
          return current;
      }
      if (prior.face.size() != 478)
        continue;
      auto display = std::make_shared<Overlay>(*current);
      auto& face = display->people.front().face;
      face = prior.face;
      for (auto& point : face)
      {
        point.x += delta.x;
        point.y += delta.y;
      }
      return display;
    }
    return current;
  }

  Query::Response::SharedPtr SampleScene(const std_msgs::msg::Header& header,
                                         bool* timedOut = nullptr)
  {
    if (!m_query->service_is_ready())
      return {};
    auto request = std::make_shared<Query::Request>();
    request->exposure = header;
    const auto start = Clock::now();
    auto future = m_query->async_send_request(request);
    // Only the worker waits. Neither executor callbacks nor the camera
    // queue are locked. Remove pending RPCs on loss of MegaPegasus.
    if (future.wait_for(40ms) != std::future_status::ready)
    {
      m_queryTime = Clock::now() - start;
      m_query->remove_pending_request(future);
      if (timedOut)
        *timedOut = true;
      return {};
    }
    m_queryTime = Clock::now() - start;
    auto response = future.get();
    if (response->header.frame_id != OASIS::TRAIN::BASE_FRAME ||
        response->header.stamp != header.stamp)
      return {};
    return response;
  }

  // Only use MP's relayed camera state on a timeout. A negative reply
  // takes precedence. The fallback contains no train or moving objects.
  Query::Response::SharedPtr RoomScene(const std_msgs::msg::Header& exposure)
  {
    if (auto scene = SampleScene(exposure))
    {
      std::lock_guard lock(m_mutex);
      m_room.Denied(*scene);
      return scene;
    }
    std::lock_guard lock(m_mutex);
    auto scene = std::make_shared<Query::Response>();
    scene->header = exposure;
    scene->header.frame_id = OASIS::TRAIN::BASE_FRAME;
    m_room.Apply(*scene);
    return scene;
  }

  void DrawLaptop(cv::Mat& pixels,
                  const std_msgs::msg::Header& header,
                  const Camera::ConstSharedPtr& pose,
                  const Info::ConstSharedPtr& info,
                  const Tags::ConstSharedPtr& tags,
                  std::span<const cv::Affine3d> desks)
  {
    if (!info || info->header != header || pixels.cols != static_cast<int>(info->width) ||
        pixels.rows != static_cast<int>(info->height))
      return;
    const auto calibration = OASIS::TRAIN::ReadLaptopLens(*info, m_satellite);
    if (!calibration || calibration->k(0, 0) < 100 || calibration->k(1, 1) < 100)
      return;
    const auto& lens = *calibration;
    std::optional<cv::Affine3d> optical;
    if (pose)
    {
      const auto camera = OASIS::LOCALIZATION::ReadPose(pose->pose.pose);
      if (!camera)
        return;
      optical = camera->inv();
    }
    // Satellite contributes through the tracker, never Desk projection history.
    // Use only its own exact-exposure fix and the shared scene at that stamp.
    if (m_satellite)
    {
      if (optical)
        m_scene->DrawTrack(pixels, *optical, lens, SampleScene(header).get(), desks);
      return;
    }
    const auto& survey = m_scene->Survey();
    OASIS::TRAIN::Corners corners;
    if (tags)
    {
      const OASIS::TRAIN::References refs(survey, tags->detections);
      corners.resize(survey.prints.size());
      for (const auto& tag : tags->detections)
      {
        const auto slot = survey.Find(tag.family, tag.id);
        if (!slot || !survey.prints[*slot].reference || !survey.prints[*slot].valid ||
            tag.hamming < 0 || tag.hamming > 2)
          continue;
        if (refs.Duplicate(*slot) || refs.Screen(tag))
          continue;
        auto& q = corners[*slot].emplace();
        for (size_t j = 0; j < q.size(); ++j)
          q[j] = {tag.corners[j].x - .5, tag.corners[j].y - .5};
      }
    }
    const auto projection = m_deskProjection.At(survey, CaptureTime(header.stamp).count(), lens,
                                                tags ? &corners : nullptr, optical, pixels);
    if (!projection)
      return;
    bool timedOut = false;
    auto scene = SampleScene(header, &timedOut);
    // Only a timeout may use the earlier snapshot. A negative or
    // mismatched reply must never resurrect the car.
    if (timedOut)
    {
      auto world = header;
      world.frame_id = OASIS::TRAIN::BASE_FRAME;
      Camera::ConstSharedPtr car;
      {
        std::lock_guard lock(m_mutex);
        car = Closest(m_deskCars, world, 0ms, 0ms);
      }
      if (car && OASIS::LOCALIZATION::ReadPose(car->pose.pose) &&
          OASIS::TRAIN::ValidCovariance(cv::Matx<double, 6, 6>(car->pose.covariance.data())))
      {
        scene = std::make_shared<Query::Response>();
        scene->boxcar_valid = true;
        scene->header = world;
        scene->boxcar = car->pose;
      }
    }
    m_scene->DrawTrack(pixels, *projection, lens, scene.get(), desks);
  }

  // A complete exposure can leave before the fallback deadline. Allow one
  // frame interval plus a tracker collection cycle and transport margin.
  bool DeskReady(const std_msgs::msg::Header& header) const
  {
    auto world = header;
    world.frame_id = OASIS::TRAIN::BASE_FRAME;
    return Closest(m_detections, header, 0ms, 0ms) && Closest(m_calibrations, header, 0ms, 0ms) &&
           Closest(m_cameras, world, 0ms, 0ms) && Closest(m_deskCars, world, 0ms, 0ms) &&
           std::ranges::find(m_poseResults, header) != m_poseResults.end();
  }

  void RenderFrames()
  {
    // Optional, single-use local audit. Measure the existing image path
    // without creating a second subscriber or persisting camera pixels.
    const char* path = m_station ? std::getenv("OASIS_STATION_RENDER_TRACE") : nullptr;
    std::unique_ptr<std::FILE, decltype(&std::fclose)> audit(
        path ? std::fopen(path, "wx") : nullptr, &std::fclose);
    // Stop collecting after five minutes even if supervision disconnects
    const auto auditEnd = Clock::now() + 5min;
    std::deque<int64_t> publishedStamps;
    while (true)
    {
      Image::UniquePtr image;
      Clock::time_point queued, started;
      size_t pending = 0;
      std::shared_ptr<const Overlay> overlay;
      Tags::ConstSharedPtr tags;
      Camera::ConstSharedPtr camera, candidate;
      bool measuredMount = false;
      std::string stationTrace;
      Info::ConstSharedPtr info, rgbInfo, falconInfo, lidInfo, satelliteInfo;
      std::optional<OASIS::TRAIN::DeskHistory::Sample> lidPose, satellitePose;
      std::optional<OASIS::TRAIN::Laptop> articulated;
      std::optional<cv::Matx33d> relative;
      double relativeAngle{};
      std::chrono::nanoseconds relativeStamp{}, relativeLid{};
      std::optional<OASIS::TRAIN::BaseReference> satelliteBase;
      Board::ConstSharedPtr board;
      std::optional<cv::Affine3d> boardInT0;
      int64_t stationMapNs{};
      Image::ConstSharedPtr depth, color;
      std::optional<double> downward;
      std::optional<OASIS::LOCALIZATION::DeskPoses> desks;
      std::optional<OASIS::LOCALIZATION::TagPoses> mappedTags;
      {
        std::unique_lock lock(m_mutex);
        m_ready.wait(lock, [this] { return m_stopping || !m_imagesByDeadline.empty(); });
        if (m_stopping)
          return;
        const auto now = Clock::now();
        const auto due = m_imagesByDeadline.front().due;
        if (now < due)
        {
          const auto early = due - m_delay + 75ms;
          if (!m_visible || !m_laptop || early >= due)
          {
            m_ready.wait_until(lock, due);
            continue;
          }
          if (now < early || !DeskReady(m_imagesByDeadline.front().image->header))
          {
            m_ready.wait_until(lock, now < early ? early : due);
            continue;
          }
        }
        // The mount and detector result can arrive in either order.
        // Give both exact-exposure inputs the same bounded grace.
        if (m_station && m_boardInT0 && now < due + STATION_FIT_GRACE)
        {
          const auto until = m_imagesByDeadline.size() > 1
                                 ? std::min(due + STATION_FIT_GRACE, m_imagesByDeadline[1].due)
                                 : due + STATION_FIT_GRACE;
          const auto& exposure = m_imagesByDeadline.front().image->header;
          auto world = exposure;
          world.frame_id = OASIS::TRAIN::BASE_FRAME;
          const auto support = OASIS::TRAIN::StationSupportAt(
              m_support, CaptureTime(exposure.stamp).count(), m_stationMapNs);
          const bool measured = Closest(m_cameras, world, 0ms, 0ms) != nullptr;
          if (now < until &&
              OASIS::TRAIN::AwaitStationEvidence(
                  measured, Closest(m_stationPredictions, world, 0ms, 0ms) != nullptr,
                  Closest(m_boards, exposure, 0ms, 0ms) != nullptr, support))
          {
            m_ready.wait_until(lock, until);
            continue;
          }
        }
        pending = m_imagesByDeadline.size();
        started = now;

        // After a slow render, submit only the freshest frame that is due
        do
        {
          queued = m_imagesByDeadline.front().due - m_delay;
          image = std::move(m_imagesByDeadline.front().image);
          m_imagesByDeadline.pop_front();
        } while (!m_imagesByDeadline.empty() && m_imagesByDeadline.front().due <= now);
        // Both retained topics come from a single landmark-map revision.
        // Keep the last pair until the new one arrives in either order.
        if (m_pendingTags && m_pendingDesks && m_tagRevision == m_deskRevision)
        {
          m_deskPoses = m_pendingDesks;
          mappedTags.swap(m_pendingTags);
        }
        desks = m_deskPoses;
        overlay = DisplayPose(image->header);
        if (m_laptop || m_station)
        {
          // Either camera can move between consecutive exposures
          if (m_laptop)
          {
            tags = Closest(m_detections, image->header, 0ms, 0ms);
            info = Closest(m_calibrations, image->header, 0ms, 0ms);
          }
          auto world = image->header;
          world.frame_id = OASIS::TRAIN::BASE_FRAME;
          camera = Closest(m_cameras, world, 0ms, 0ms);
        }
        else
          tags = m_falcon    ? Closest(m_detections, image->header, 0ms, 0ms)
                 : m_hallway ? Closest(m_detections, image->header, MAX_TAG_AGE, 0ms)
                             : Closest(m_detections, image->header, MAX_TAG_AGE);
        if (m_station)
        {
          board = Closest(m_boards, image->header, 0ms, 0ms);
          boardInT0 = m_boardInT0;
          stationMapNs = m_stationMapNs;
          measuredMount = camera != nullptr;
          if (!camera)
          {
            auto world = image->header;
            world.frame_id = OASIS::TRAIN::BASE_FRAME;
            camera = Closest(m_stationPredictions, world, 0ms, 0ms);
            // The detector keeps only its newest waiting image. If it
            // skipped this exposure entirely, try one measured mount
            // within a single 15 Hz period. Respect any explicit result.
            if (!camera && !board)
              candidate = Closest(m_cameras, world, 67ms, 0ms);
          }
        }
        else
        {
          // Hallway depth can arrive well before the corresponding Station
          // video has even decoded. Hold the fixed print across transport
          // gaps, but always let a newer miss clear the marks immediately.
          const auto maxBoardAge = m_hallway ? 2s : 150ms;
          auto best = std::chrono::nanoseconds::max();
          for (const auto& sample : m_boards)
          {
            const auto age = CaptureTime(image->header.stamp) - CaptureTime(sample->header.stamp);
            if (age >= 0ms && age <= maxBoardAge && age < best)
            {
              board = sample;
              best = age;
            }
          }
        }
        if (m_scene)
        {
          // Apply calibration revisions only after their source stamp.
          // Static lens geometry persists between camera packets.
          auto exposure = image->header;
          exposure.frame_id = "kinect2_rgb_optical_frame";
          rgbInfo = Closest(m_rgbCalibrations, exposure, MAX_HALLWAY_POSE_AGE, 0ms);
          exposure.frame_id = "camera_link";
          falconInfo = Closest(m_falconCalibrations, exposure, 750ms, 0ms);
          const auto now = CaptureTime(image->header.stamp);
          // Reset after a new clock epoch, tolerating ordinary reordering
          if (now + 750ms < m_lastImage)
          {
            m_deskInput.Reset();
            m_satelliteInput.Reset();
            m_room.Clear();
          }
          m_lastImage = now;
          std::tie(lidPose, lidInfo) = m_deskInput.At(m_room.At("desk", now.count()));
          if (m_hallway)
          {
            std::tie(satellitePose, satelliteInfo) =
                m_satelliteInput.At(m_room.At("satellite", now.count()));
            if (m_articulated)
            {
              // The room owner can withdraw a camera between two inertial
              // samples. Require current coverage and its original visual
              // exposure from the same retained camera generation.
              auto measured = [this](const char* name, std::chrono::nanoseconds source)
              {
                const auto row = m_room.At(name, source.count());
                return row.status == OASIS::ROOM::State::MEASURED &&
                       CaptureTime(row.header.stamp) == source &&
                       CaptureTime(row.observation) == source;
              };
              if (lidPose && lidInfo && OASIS::TRAIN::ReadDeskLens(*lidInfo) &&
                  measured("desk", lidPose->source))
              {
                if (auto sample = m_deskInput.articulated.At(now);
                    sample && sample->visual == lidPose->source)
                {
                  articulated = sample;
                  lidPose->optical = sample->optical;
                }
                else if (now - lidPose->source <= 67ms)
                {
                  auto it = m_deskInput.angles.upper_bound(lidPose->source);
                  if (it != m_deskInput.angles.begin())
                  {
                    const auto& [stamp, angle] = *std::prev(it);
                    if (now - stamp <= 100ms)
                      if (auto exact =
                              m_deskInput.At(m_room.At("desk", lidPose->source.count())).first)
                      {
                        articulated = m_scene->DeskFromAngle(*exact, stamp, angle);
                        if (articulated)
                          lidPose = exact;
                      }
                  }
                }
              }
              // No room transform is inferred from an IMU. In an optical
              // outage display the two measured bodies in an isolated inset.
              if (!articulated && !lidPose)
              {
                auto a = m_deskInput.angles.upper_bound(now);
                auto b = m_deskInput.attitudes.upper_bound(now);
                if (a != m_deskInput.angles.begin() && b != m_deskInput.attitudes.begin())
                {
                  --a;
                  --b;
                  if (now - a->first <= 100ms && now - b->first <= 40ms)
                  {
                    relative = b->second;
                    relativeStamp = b->first;
                    relativeAngle = a->second;
                    relativeLid = a->first;
                  }
                }
              }
              if (satellitePose && satelliteInfo &&
                  OASIS::TRAIN::ReadLaptopLens(*satelliteInfo, true) &&
                  now - satellitePose->source <= 67ms &&
                  measured("satellite", satellitePose->source))
              {
                auto found = m_satelliteInput.bases.find(satellitePose->source);
                if (found != m_satelliteInput.bases.end())
                {
                  satelliteBase = OASIS::TRAIN::BaseReference{found->first, found->second};
                  satellitePose =
                      m_satelliteInput.At(m_room.At("satellite", satellitePose->source.count()))
                          .first;
                }
              }
            }
          }
        }
        if (m_hallway)
        {
          depth = Closest(m_ranges, image->header, 0ms);
          color = Closest(m_colors, image->header, MAX_COLOR_LEAD);
          // Keep at most three 15 Hz frames of pose support, never future
          const auto tilt = Closest(m_tilts, image->header, 200ms, 0ms);
          if (tilt && std::isfinite(tilt->variance_rad2) && tilt->variance_rad2 > 0)
            downward = tilt->downward_rad;
        }
      }

      try
      {
        m_queryTime = {};
        if (m_output.getNumSubscribers() == 0)
          continue;
        const bool rgb = image->encoding == sensor_msgs::image_encodings::RGB8;
        if ((!rgb && image->encoding != sensor_msgs::image_encodings::BGR8) || image->width == 0 ||
            image->height == 0 || image->width > std::numeric_limits<int>::max() ||
            image->height > std::numeric_limits<int>::max() ||
            image->step < uint64_t{image->width} * 3 ||
            image->data.size() != uint64_t{image->height} * image->step)
          throw std::invalid_argument("expected a valid RGB8 or BGR8 image");

        cv::Mat pixels(static_cast<int>(image->height), static_cast<int>(image->width), CV_8UC3,
                       image->data.data(), image->step);
        if (rgb)
        {
          cv::cvtColor(pixels, pixels, cv::COLOR_RGB2BGR);
          image->encoding = sensor_msgs::image_encodings::BGR8;
        }
        if (candidate && boardInT0 && image->header.frame_id == "camera")
        {
          const auto pose = OASIS::LOCALIZATION::ReadPose(candidate->pose.pose);
          if (pose && OASIS::LOCALIZATION::VerifyStationProjection(m_scene->Survey(), pixels,
                                                                   *boardInT0, pose->inv()))
            camera = candidate;
        }
        // Pass only measured Z. Overlay owns any appearance-only palette
        // fallback and must know when registered depth is unavailable.
        cv::Mat ranges;
        if (depth && depth->header.stamp == image->header.stamp)
          ranges = cv::Mat(depth->height, depth->width, CV_16U,
                           const_cast<unsigned char*>(depth->data.data()), depth->step);
        const auto drawPeople = [&]()
        {
          if (overlay)
            for (const auto& person : overlay->people)
              OASIS::POSE::DrawPose(pixels, person);
        };
        if (m_scene)
        {
          m_scene->SetCones(m_cones->At(CaptureTime(image->header.stamp).count()));
          if (rgbInfo)
            if (const auto d = OASIS::TRAIN::ReadHallwayDistortion(*rgbInfo))
              m_scene->SetHallwayDistortion(*d);
          if (falconInfo)
            m_scene->SetFalconLens(OASIS::TRAIN::ReadFalconLens(*falconInfo));
          if (m_hallway)
          {
            const auto calibration =
                satelliteInfo ? OASIS::TRAIN::ReadLaptopLens(*satelliteInfo, true) : std::nullopt;
            m_scene->SetSatelliteCamera(satellitePose ? std::optional(satellitePose->optical)
                                                      : std::nullopt,
                                        calibration.value_or(OASIS::TRAIN::Lens{}), satelliteBase);
          }
          const auto lens = lidInfo ? OASIS::TRAIN::ReadDeskLens(*lidInfo) : std::nullopt;
          m_scene->SetDeskCamera(lidPose ? std::optional(lidPose->optical) : std::nullopt,
                                 lens.value_or(OASIS::TRAIN::Lens{}), articulated);
        }
        if (!m_scene)
          drawPeople();
        const auto poses =
            desks ? std::span<const cv::Affine3d>(*desks) : std::span<const cv::Affine3d>{};
        if (m_laptop)
          DrawLaptop(pixels, image->header, camera, info, tags, poses);
        else if (m_station)
        {
          const auto ns = CaptureTime(image->header.stamp).count();
          auto sight = m_observer.Observe(pixels, ns);
          drawPeople();
          using OASIS::TRAIN::Localization;
          bool invalidMount = false;
          Query::Response::SharedPtr stationScene;
          cv::Mat projection;
          if (image->header.frame_id == "camera" && boardInT0 && camera)
          {
            const auto pose = OASIS::LOCALIZATION::ReadPose(camera->pose.pose);
            if (pose && OASIS::TRAIN::ValidCovariance(
                            cv::Matx<double, 6, 6>(camera->pose.covariance.data())))
            {
              stationScene = SampleScene(image->header);
              const auto& reply = stationScene;
              m_scene->DrawStation(
                  pixels, pose->inv(), m_scene->Survey().StationBoard(*boardInT0), reply.get(),
                  board ? OASIS::LOCALIZATION::StationPixels(*board) : std::vector<cv::Point2f>{},
                  poses, &projection);
            }
            else
              invalidMount = true;
          }
          std::optional<Localization> support;
          {
            std::lock_guard lock(m_mutex);
            if (stationMapNs == m_stationMapNs)
              support = OASIS::TRAIN::StationSupportAt(m_support, ns, stationMapNs);
          }
          const auto& scene = stationScene;
          const bool validScene = scene && scene->boxcar_valid &&
                                  OASIS::LOCALIZATION::ReadPose(scene->boxcar.pose) &&
                                  OASIS::TRAIN::ValidCovariance(
                                      cv::Matx<double, 6, 6>(scene->boxcar.covariance.data()));
          const auto location =
              invalidMount ? Localization::Conflict
                           : OASIS::TRAIN::StationLocation(
                                 ns, measuredMount, validScene,
                                 scene ? CaptureTime(scene->boxcar_observation.stamp).count() : 0,
                                 scene ? CaptureTime(scene->track.header.stamp).count() : 0,
                                 scene && (scene->track.cameras & scene->track.STATION), support);
          const auto paint =
              OASIS::TRAIN::DrawStationSight(pixels, sight, ns, location, projection);
          if (audit)
          {
            const auto bounds =
                sight.silhouette.empty() ? cv::Rect{} : cv::boundingRect(sight.silhouette);
            // Input stamp and direct support stamp (ns), sight and output
            // enums, visible rectangle (px), measured mount, mount support
            // enum (-1 missing), scene validity and contributing view mask
            stationTrace = std::to_string(ns) + " " + std::to_string(sight.observedNs) + " " +
                           std::to_string(int(sight.kind)) + " " + std::to_string(int(paint)) +
                           " " + std::to_string(bounds.x) + " " + std::to_string(bounds.y) + " " +
                           std::to_string(bounds.width) + " " + std::to_string(bounds.height) +
                           " " + std::to_string(measuredMount) + " " +
                           std::to_string(support ? int(*support) : -1) + " " +
                           std::to_string(validScene) + " " +
                           std::to_string(scene ? scene->track.cameras : 0);
            // Map, board, camera and scene present, last observation and
            // track stamps (ns), end-only flag and later evidence check.
            // Recheck a previous stamp in the existing short histories
            // to distinguish a late arrival from a display decision.
            // Nothing read here can change the current or prior paint.
            int64_t previous = 0;
            bool exactPose = false;
            std::optional<Localization> later;
            publishedStamps.push_back(ns);
            if (publishedStamps.size() > OVERLAY_HISTORY / 4)
            {
              previous = publishedStamps.front();
              publishedStamps.pop_front();
              std::lock_guard lock(m_mutex);
              if (stationMapNs == m_stationMapNs)
              {
                later = OASIS::TRAIN::StationSupportAt(m_support, previous, stationMapNs);
                for (const auto& measured : m_cameras)
                  if (CaptureTime(measured->header.stamp).count() == previous)
                    exactPose = true;
              }
            }
            stationTrace +=
                " " + std::to_string(bool(boardInT0)) + " " + std::to_string(bool(board)) + " " +
                std::to_string(bool(camera)) + " " + std::to_string(bool(scene)) + " " +
                std::to_string(scene ? CaptureTime(scene->boxcar_observation.stamp).count() : 0) +
                " " + std::to_string(scene ? CaptureTime(scene->track.header.stamp).count() : 0) +
                " " + std::to_string(sight.endOnly) + " " + std::to_string(previous) + " " +
                std::to_string(exactPose) + " " + std::to_string(later ? int(*later) : -1);
          }
        }
        else if (m_scene)
        {
          if (mappedTags)
            m_scene->SetHallwayTags(*mappedTags);
          auto scene = RoomScene(image->header);
          std::vector<cv::Point2f> points;
          if (board)
            points = OASIS::LOCALIZATION::StationPixels(*board);
          cv::Mat bgr;
          if (color)
          {
            cv::Mat source(color->height, color->width, CV_8UC3,
                           const_cast<unsigned char*>(color->data.data()), color->step);
            if (color->encoding == sensor_msgs::image_encodings::RGB8)
              cv::cvtColor(source, bgr, cv::COLOR_RGB2BGR);
            else
              bgr = source;
          }
          OASIS::TRAIN::Display display;
          Image::ConstSharedPtr screen;
          std::optional<double> orbitSeconds;
          std::optional<OASIS::TRAIN::OrbitFocus> focus;
          if (m_hallway)
          {
            const bool followBoxcar = get_parameter("follow_boxcar").as_bool();
            std::lock_guard lock(m_mutex);
            const auto now = Clock::now();
            // The paper below the bezel stays attached without a video frame
            display.inT0 = m_tvPose;
            // Never hold a frozen HUD through a lost stream. Retain the
            // decoded message while the renderer uses its BGR memory.
            if (m_tvPose && m_screenFrame &&
                OASIS::TRAIN::Display::Fresh(now - m_screenTime,
                                             CaptureTime(image->header.stamp) -
                                                 CaptureTime(m_screenFrame->header.stamp)))
            {
              screen = m_screenFrame;
              display.bgr = cv::Mat(screen->height, screen->width, CV_8UC3,
                                    const_cast<uint8_t*>(screen->data.data()), screen->step);
            }
            if (!scene || !scene->hallway_valid)
            {
              m_playback.Live(now);
              m_lastFix = {};
            }
            if (scene && scene->hallway_valid)
              m_lastFix = now;
            std::optional<OASIS::TRAIN::OrbitSample> train;
            if (scene && scene->boxcar_valid)
              train = OASIS::TRAIN::OrbitSample{scene->track.position_m, scene->track.velocity_mps,
                                                CaptureTime(scene->boxcar_observation.stamp)};
            orbitSeconds =
                m_playback.Update(now, scene && scene->hallway_valid && desks, m_scene->Survey(),
                                  CaptureTime(image->header.stamp), train, followBoxcar);
            focus = m_playback.Focus();
          }
          OASIS::TRAIN::Overlay::Finish finish;
          m_scene->Draw(pixels, scene.get(), tags.get(),
                        rclcpp::Time(image->header.stamp).seconds(), points, ranges, poses, bgr,
                        orbitSeconds,
                        overlay && m_hallway ? std::span<const OASIS::POSE::Person>(overlay->people)
                                             : std::span<const OASIS::POSE::Person>{},
                        display, downward, focus, m_hallway ? &finish : nullptr);
          if (m_hallway)
          {
            // Keep the borrowed depth, TV and people buffers attached to
            // this image until projection ends. The view travels with the
            // pixels through synchronous image_transport publication.
            cv::Mat detail;
            if (relative)
              detail = m_scene->DeskDetail(*relative, relativeAngle);
            std::string status;
            if (m_laptopStatus && m_laptopStatus->get_subscription_count())
            {
              status = std::to_string(CaptureTime(image->header.stamp).count()) + " ";
              if (articulated)
                status += (articulated->generation ? "fused " : "encoder ") +
                          std::to_string(articulated->visual.count()) + " " +
                          std::to_string(articulated->lid.count()) + " " +
                          std::to_string(articulated->opening);
              else if (!detail.empty())
                status += "relative " + std::to_string(relativeStamp.count()) + " " +
                          std::to_string(relativeLid.count()) + " " + std::to_string(relativeAngle);
              else
                status += lidPose ? "camera" : "withdrawn";
            }
            m_projection->Submit(
                [this, finish = std::move(finish), image = std::move(image), depth, screen, overlay,
                 scene, lidPose, detail, status, rgb, orbiting = m_scene->Orbiting()]() mutable
                {
                  const auto view = finish ? finish() : std::optional<OASIS::TRAIN::HudView>{};
                  if (!detail.empty() && image->width >= 640 && image->height >= 480)
                  {
                    cv::Mat dst(image->height, image->width, CV_8UC3, image->data.data(),
                                image->step);
                    auto region =
                        dst(cv::Rect(dst.cols - detail.cols - 18, 18, detail.cols, detail.rows));
                    if (rgb)
                      cv::cvtColor(detail, region, cv::COLOR_BGR2RGB);
                    else
                      detail.copyTo(region);
                  }
                  m_delivery->Submit(
                      [this, image = std::move(image), scene, lidPose, view, orbiting,
                       status]() mutable
                      {
                        PublishView(*image, scene.get(), lidPose, view, orbiting);
                        m_output.publish(std::move(image));
                        if (!status.empty())
                        {
                          std_msgs::msg::String m;
                          m.data = status;
                          m_laptopStatus->publish(m);
                        }
                      });
                });
            continue;
          }
        }
        if (tags && (!m_scene || m_laptop))
        {
          for (const auto& tag : tags->detections)
          {
            if (m_laptop && (tag.hamming < 0 || tag.hamming > 2))
              continue;
            // Native detections use pixel edges, OpenCV uses pixel centers
            const double offset = m_laptop ? .5 : 0.;
            std::array<cv::Point2d, 4> corners;
            for (size_t i = 0; i < corners.size(); ++i)
              corners[i] = {tag.corners[i].x - offset, tag.corners[i].y - offset};
            OASIS::APRILTAG::DrawTag(pixels, tag.family, tag.id, corners);
          }
        }
        // Keep pose strokes visible on top of the modeled surfaces
        if (m_falcon || m_laptop)
          drawPeople();
        const auto exposure = CaptureTime(image->header.stamp);
        const auto drawn = Clock::now();
        m_output.publish(std::move(image));
        if (audit)
        {
          const auto sent = Clock::now();
          const auto nanos = [](auto duration)
          { return std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count(); };
          // Output stamp, callback-to-send and render durations (ns),
          // then host wall clock just after publication (ns)
          if (sent >= auditEnd ||
              std::fprintf(audit.get(), "%s %lld %lld %lld %lld\n", stationTrace.c_str(),
                           static_cast<long long>(exposure.count()),
                           static_cast<long long>(nanos(sent - queued)),
                           static_cast<long long>(nanos(sent - started)),
                           static_cast<long long>(
                               nanos(std::chrono::system_clock::now().time_since_epoch()))) < 0 ||
              std::fflush(audit.get()) != 0)
            audit.reset();
        }
        if (m_timing && m_timing->get_subscription_count())
        {
          const auto sent = Clock::now();
          const auto ns = [](auto duration)
          {
            return std::to_string(
                std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count());
          };
          // Exposure ns, queue depth at selection, wait, scene RPC, draw
          // excluding RPC and synchronous publish durations in steady ns
          std_msgs::msg::String timing;
          timing.data = ns(exposure) + " " + std::to_string(pending) + " " + ns(started - queued) +
                        " " + ns(m_queryTime) + " " + ns(drawn - started - m_queryTime) + " " +
                        ns(sent - drawn);
          m_timing->publish(timing);
        }
      }
      catch (const std::exception& e)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Overlay frame skipped: %s",
                             e.what());
      }
    }
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_wallPrints;
  ViewPublisher m_eye, m_panel, m_ship;
  rclcpp::Publisher<Info>::SharedPtr m_eyeInfo;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_stationEvidence;
  std::deque<OASIS::TRAIN::StationSupport> m_support;
  int64_t m_stationMapNs{};
  OASIS::TRAIN::StationObserver m_observer;
  std::optional<OASIS::TRAIN::Overlay> m_scene;
  std::optional<ConePipeline> m_cones;
  rclcpp::Service<Trigger>::SharedPtr m_turn;
  OASIS::TRAIN::OrbitPlayback m_playback;
  OASIS::ROOM::History m_room;
  rclcpp::Subscription<OASIS::ROOM::State>::SharedPtr m_roomSub;
  Clock::time_point m_lastFix{};
  rclcpp::Client<Query>::SharedPtr m_query;
  rclcpp::Subscription<OASIS::LOCALIZATION::DeskMap>::SharedPtr m_desks;
  std::optional<OASIS::LOCALIZATION::DeskPoses> m_deskPoses;
  rclcpp::Subscription<OASIS::LOCALIZATION::Map>::SharedPtr m_tagMap;
  std::optional<OASIS::LOCALIZATION::TagPoses> m_pendingTags;
  std::optional<OASIS::LOCALIZATION::DeskPoses> m_pendingDesks;
  builtin_interfaces::msg::Time m_tagRevision, m_deskRevision;
  bool m_hallway{false};
  bool m_falcon{false};
  bool m_station{false};
  bool m_laptop{false};
  bool m_satellite{false};
  OASIS::TRAIN::DeskProjection m_deskProjection;
  rclcpp::Subscription<Camera>::SharedPtr m_camera, m_stationPrediction;
  rclcpp::Subscription<Info>::SharedPtr m_info, m_rgbInfo, m_falconInfo;
  using Joint = sensor_msgs::msg::JointState;
  rclcpp::Subscription<Joint>::SharedPtr m_lidSub;
  using State = oasis_msgs::msg::LaptopState;
  using Attitude = sensor_msgs::msg::Imu;
  rclcpp::Subscription<Attitude>::SharedPtr m_attitudeSub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_laptopStatus;
  bool m_articulated{};
  rclcpp::Subscription<State>::SharedPtr m_stateSub;
  rclcpp::Subscription<Camera>::SharedPtr m_baseSub;
  LaptopInput m_deskInput, m_satelliteInput;
  std::chrono::nanoseconds m_lastImage{};
  std::deque<Info::ConstSharedPtr> m_rgbCalibrations, m_falconCalibrations;
  rclcpp::Subscription<Camera>::SharedPtr m_deskCar;
  std::deque<Camera::ConstSharedPtr> m_cameras, m_stationPredictions, m_deskCars;
  std::deque<Info::ConstSharedPtr> m_calibrations;
  rclcpp::Subscription<Image>::SharedPtr m_depth;
  std::deque<Image::ConstSharedPtr> m_ranges;
  rclcpp::Subscription<Image>::SharedPtr m_color;
  std::deque<Image::ConstSharedPtr> m_colors;
  rclcpp::Subscription<Tilt>::SharedPtr m_tilt;
  std::deque<Tilt::ConstSharedPtr> m_tilts;
  rclcpp::Subscription<Camera>::SharedPtr m_gridMap;
  std::optional<cv::Affine3d> m_boardInT0;
  rclcpp::Subscription<Board>::SharedPtr m_board;
  std::deque<Board::ConstSharedPtr> m_boards;
  const bool m_includeTags;
  bool m_confirm{false};
  std::optional<std_msgs::msg::Header> m_pending;
  std::chrono::milliseconds m_maxAge{};
  std::chrono::milliseconds m_delay{};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_visible;
  Clock::time_point m_hideAfter{}, m_expires{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_timing;
  Clock::duration m_queryTime{};
  std::deque<std_msgs::msg::Header> m_poseResults;
  image_transport::Publisher m_output;
  rclcpp::Subscription<Image>::SharedPtr m_images;
  rclcpp::Subscription<Poses>::SharedPtr m_poses;
  rclcpp::Subscription<Combined>::SharedPtr m_combined;
  rclcpp::Subscription<Tags>::SharedPtr m_tags;
  rclcpp::TimerBase::SharedPtr m_demand;
  std::mutex m_mutex;
  std::condition_variable m_ready;
  std::deque<BufferedImage> m_imagesByDeadline;
  std::deque<std::shared_ptr<const Overlay>> m_overlays;
  std::deque<Tags::ConstSharedPtr> m_detections;
  bool m_stopping{false};
  std::optional<OASIS::RenderStage> m_delivery, m_projection;
  std::thread m_worker;
  std::optional<cv::Affine3d> m_tvPose;
  Image::ConstSharedPtr m_screenFrame;
  Clock::time_point m_screenTime{};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr m_tv;
  image_transport::Subscriber m_screen;
};

class DepthPoseRenderer final : public ImageAnnotator
{
public:
  explicit DepthPoseRenderer(const rclcpp::NodeOptions& options) : ImageAnnotator(options, false) {}
};
} // namespace oasis_visualization

RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::ImageAnnotator)

RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::DepthPoseRenderer)
