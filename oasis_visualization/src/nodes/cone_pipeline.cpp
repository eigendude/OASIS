/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "cone_pipeline.hpp"

#include "ros/guide_calibration.hpp"
#include "ros/landmarks.hpp"
#include "train/registration.hpp"

#include <algorithm>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

#include <oasis_msgs/msg/traffic_cone_array.hpp>
#include <opencv2/calib3d.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace oasis_visualization
{
using namespace OASIS;
using namespace CONES;
using namespace std::chrono_literals;
namespace
{
using Batch = oasis_msgs::msg::TrafficConeArray;
using Cone = oasis_msgs::msg::TrafficCone;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Camera = LOCALIZATION::Stamped;
using Clock = std::chrono::steady_clock;
constexpr auto WORLD = "/oasis/world/traffic_cones";
std::string Topic(const std::string& id)
{
  return "/oasis/" + id + "/traffic_cones";
}

Cone Encode(const Fix& fix)
{
  Cone c;
  c.id = fix.id;
  c.base_m.x = fix.position[0];
  c.base_m.y = fix.position[1];
  c.base_m.z = fix.position[2];
  c.height_m = HEIGHT;
  c.tabletop = fix.views.size() == 1;
  c.unresolved = {
      "association",    "lens", "footprint bias", "nominal height", "cross-camera calibration",
      "clock alignment"};
  if (c.tabletop)
    c.unresolved.emplace_back("support elevation");
  std::copy_n(fix.covariance.val, 9, c.covariance.begin());
  std::copy_n(fix.pixel.val, 9, c.pixel_covariance.begin());
  std::copy_n(fix.support.val, 3, c.support_jacobian.begin());
  for (const auto& v : fix.views)
  {
    auto& o = c.observations.emplace_back();
    o.camera = v.source.camera;
    o.header.frame_id = v.source.frame;
    o.header.stamp = rclcpp::Time(v.source.ns);
    o.camera_in_t0 = LOCALIZATION::Message({v.source.pose, v.source.covariance});
    std::copy_n(v.source.k.val, 9, o.k.begin());
    o.u_px = v.base.x;
    o.v_px = v.base.y;
    o.height_px = v.height;
    o.score = v.score;
    if (v.score <= 1)
      c.unresolved.emplace_back(v.source.camera + " template association");
    std::copy_n(v.noise.val, 4, o.pixel_covariance.begin());
    std::copy_n(v.poseJacobian.val, 18, o.pose_jacobian.begin());
    std::copy_n(v.pixelJacobian.val, 6, o.pixel_jacobian.begin());
  }
  return c;
}

std::optional<Observation> Read(const oasis_msgs::msg::ConeObservation& o)
{
  const auto pose = LOCALIZATION::ReadPose(o.camera_in_t0.pose);
  if (!pose || !o.distortion.empty() || o.header.stamp.sec < 0)
    return {};
  Observation v;
  v.source = {o.camera,
              o.header.frame_id,
              rclcpp::Time(o.header.stamp).nanoseconds(),
              *pose,
              Covariance(o.camera_in_t0.covariance.data()),
              cv::Matx33d(o.k.data())};
  v.height = o.height_px;
  v.score = o.score;
  v.base = {o.u_px, o.v_px};
  v.noise = cv::Matx22d(o.pixel_covariance.data());
  v.poseJacobian = cv::Matx<double, 3, 6>(o.pose_jacobian.data());
  v.pixelJacobian = cv::Matx<double, 3, 2>(o.pixel_jacobian.data());
  if (!Valid(v.source) || !(v.base.x >= 0 && v.base.x < 1920 && v.base.y >= 0 && v.base.y < 1080))
    return {};
  return v;
}
} // namespace

struct ConePipeline::Impl
{
  Impl(rclcpp::Node& n, const std::string& id, const cv::Matx33d& rectified)
    : node(n), name(id), k(rectified)
  {
    const auto qos = rclcpp::SensorDataQoS();
    output = node.create_subscription<Batch>(
        WORLD, qos,
        [this](Batch::ConstSharedPtr b)
        {
          if (b->header.frame_id != TRAIN::BASE_FRAME || b->header.stamp.sec < 0)
            return;
          std::lock_guard lock(historyMutex);
          if (!history.empty() &&
              rclcpp::Time(b->header.stamp) <= rclcpp::Time(history.back()->header.stamp))
            return;
          history.push_back(std::move(b));
          // Cover the longest HUD presentation delay at ten maps per second
          if (history.size() > 6)
            history.pop_front();
        });
    if (id == "station")
      return;
    if (id == "desk")
    {
      world = node.create_publisher<Batch>(WORLD, 2);
      for (const std::string source : {"hallway", "desk", "falcon"})
        inputs.push_back(node.create_subscription<Batch>(
            Topic(source), qos,
            [this, source](const Batch& b)
            {
              if (b.header.frame_id != TRAIN::BASE_FRAME || b.header.stamp.sec < 0)
                return;
              const auto ns = rclcpp::Time(b.header.stamp).nanoseconds();
              const auto age = node.now().nanoseconds() - ns;
              if (age < 0 || age > 500000000)
                return;
              std::vector<Observation> observations;
              for (const auto& cone : b.cones)
                if (cone.observations.size() == 1)
                  if (auto v = Read(cone.observations.front()))
                    observations.push_back(*v);
              map.Update(source, ns, std::move(observations));
            }));
      timer = node.create_wall_timer(
          100ms,
          [this]
          {
            const auto begin = Clock::now();
            Batch b;
            b.header.frame_id = TRAIN::BASE_FRAME;
            b.header.stamp = node.now();
            for (const auto& f : map.At(rclcpp::Time(b.header.stamp).nanoseconds()))
              b.cones.push_back(Encode(f));
            b.processing_s = std::chrono::duration<double>(Clock::now() - begin).count();
            world->publish(b);
          });
    }
    publisher = node.create_publisher<Batch>(Topic(name), 2);
    const bool hall = id == "hallway";
    const std::string prefix = "/oasis/" + name + "/";
    const auto topic = prefix + "hd/" +
                       (hall           ? "image_color_rect"
                        : id == "desk" ? "image_raw"
                                       : "image_rect_full");
    images = node.create_subscription<Image>(topic, qos,
                                             [this](Image::ConstSharedPtr m)
                                             {
                                               const auto ns =
                                                   rclcpp::Time(m->header.stamp).nanoseconds();
                                               // Sample one in three 15 Hz exposures. Keep frames shared and
                                               // independent of HUD visibility. No detector queue on overload.
                                               if (ns - lastImage < 160000000)
                                                 return;
                                               lastImage = ns;
                                               pending[ns].image = std::move(m);
                                               Join(ns);
                                             });
    poses = node.create_subscription<Camera>(prefix + (hall ? "optical_pose" : "pose"), qos,
                                             [this](Camera::ConstSharedPtr m)
                                             {
                                               const auto ns =
                                                   rclcpp::Time(m->header.stamp).nanoseconds();
                                               pending[ns].camera = std::move(m);
                                               Join(ns);
                                             });
    if (id == "desk")
      infos = node.create_subscription<Info>(prefix + "hd/camera_info", qos,
                                             [this](Info::ConstSharedPtr m)
                                             {
                                               const auto ns =
                                                   rclcpp::Time(m->header.stamp).nanoseconds();
                                               pending[ns].info = std::move(m);
                                               Join(ns);
                                             });
    worker = std::thread([this] { Run(); });
  }

  ~Impl()
  {
    {
      std::lock_guard lock(mutex);
      stop = true;
    }
    ready.notify_one();
    if (worker.joinable())
      worker.join();
  }

  struct Frame
  {
    Image::ConstSharedPtr image;
    Camera::ConstSharedPtr camera;
    Info::ConstSharedPtr info;
    LOCALIZATION::DeskPoses mounts;
  };
  void Join(int64_t ns)
  {
    // The default mutually exclusive callback group owns the join.
    // Bound the history to half a second even if a stream vanishes.
    while (!pending.empty() &&
           (pending.size() > 12 || pending.rbegin()->first - pending.begin()->first > 500000000))
      pending.erase(pending.begin());
    auto it = pending.find(ns);
    if (it == pending.end() || !tables || ns <= lastJob)
      return;
    auto& f = it->second;
    if (!f.image || !f.camera || (name == "desk" && !f.info))
      return;
    f.mounts = *tables;
    {
      std::lock_guard lock(mutex);
      job = std::move(f);
    }
    lastJob = ns;
    pending.erase(pending.begin(), std::next(it));
    ready.notify_one();
  }
  void Run()
  {
    for (;;)
    {
      std::unique_lock lock(mutex);
      ready.wait(lock, [this] { return stop || job.has_value(); });
      if (stop)
        return;
      auto f = std::move(*job);
      job.reset();
      lock.unlock();
      try
      {
        Process(f);
      }
      catch (const std::exception& e)
      {
        RCLCPP_WARN_THROTTLE(node.get_logger(), *node.get_clock(), 5000, "Cone frame skipped: %s",
                             e.what());
      }
    }
  }
  void Process(const Frame& f)
  {
    const auto begin = Clock::now();
    const auto& im = *f.image;
    const auto& frame = im.header.frame_id;
    const auto expected = name == "desk"     ? "desk_camera_optical_frame"
                          : name == "falcon" ? "camera_link"
                                             : "kinect2_rgb_optical_frame";
    if (frame != expected || im.width != 1920 || im.height != 1080 || im.encoding != "bgr8" ||
        im.step < 3 * im.width || im.data.size() != size_t(im.step) * im.height ||
        f.camera->header.frame_id != TRAIN::BASE_FRAME)
      return;
    const auto pose = LOCALIZATION::ReadPose(f.camera->pose.pose);
    if (!pose)
      return;
    Exposure s{name,
               frame,
               rclcpp::Time(im.header.stamp).nanoseconds(),
               *pose,
               Covariance(f.camera->pose.covariance.data()),
               k};
    cv::Mat image(im.height, im.width, CV_8UC3, const_cast<uint8_t*>(im.data.data()), im.step);
    cv::Mat rect;
    if (f.info)
    {
      const auto lens = TRAIN::ReadDeskLens(*f.info);
      if (!lens)
        return;
      s.k = lens->k;
      if (cv::norm(lens->d) > 0)
      {
        cv::undistort(image, rect, s.k, lens->d);
        image = rect;
      }
    }
    if (!Valid(s))
      return;
    Batch b;
    b.header = f.camera->header;
    for (const auto& v : detector.Measure(image, s, f.mounts))
      if (auto fix = Locate({v}))
        b.cones.push_back(Encode(*fix));
    b.processing_s = std::chrono::duration<double>(Clock::now() - begin).count();
    publisher->publish(b);
  }
  rclcpp::Node& node;
  std::string name;
  cv::Matx33d k;
  rclcpp::Subscription<Image>::SharedPtr images;
  rclcpp::Subscription<Info>::SharedPtr infos;
  rclcpp::Subscription<Camera>::SharedPtr poses;
  rclcpp::Publisher<Batch>::SharedPtr publisher, world;
  std::vector<rclcpp::Subscription<Batch>::SharedPtr> inputs;
  rclcpp::Subscription<Batch>::SharedPtr output;
  rclcpp::TimerBase::SharedPtr timer;
  std::optional<LOCALIZATION::DeskPoses> tables;
  std::map<int64_t, Frame> pending;
  int64_t lastImage{}, lastJob{};
  Detector detector;
  CONES::Map map;
  std::mutex historyMutex, mutex;
  std::deque<Batch::ConstSharedPtr> history;
  std::condition_variable ready;
  std::optional<Frame> job;
  bool stop{};
  std::thread worker;
};

ConePipeline::ConePipeline(rclcpp::Node& node, const std::string& camera, const cv::Matx33d& k)
  : m_impl(std::make_unique<Impl>(node, camera, k))
{
}
ConePipeline::~ConePipeline() = default;

void ConePipeline::SetDesks(const std::array<cv::Affine3d, 3>& desks)
{
  m_impl->tables = desks;
  m_impl->pending.clear();
}

std::vector<Fix> ConePipeline::At(int64_t exposure) const
{
  Batch::ConstSharedPtr data;
  {
    std::lock_guard lock(m_impl->historyMutex);
    for (const auto& b : m_impl->history)
    {
      const auto age = exposure - rclcpp::Time(b->header.stamp).nanoseconds();
      if (age >= 0 && age < 500000000)
        data = b;
    }
  }
  std::vector<Fix> result;
  if (!data)
    return result;
  for (const auto& c : data->cones)
  {
    Fix f;
    f.id = c.id;
    f.position = {c.base_m.x, c.base_m.y, c.base_m.z};
    f.covariance = cv::Matx33d(c.covariance.data());
    f.pixel = cv::Matx33d(c.pixel_covariance.data());
    f.support = cv::Vec3d(c.support_jacobian.data());
    if (!f.id || !cv::checkRange(f.position) || !cv::checkRange(f.covariance) ||
        c.height_m != HEIGHT)
      continue;
    for (const auto& o : c.observations)
      if (auto v = Read(o); v && v->source.ns <= exposure && exposure - v->source.ns <= 1200000000)
        f.views.push_back(*v);
    if (!f.views.empty() && f.views.size() == c.observations.size())
      result.push_back(std::move(f));
  }
  return result;
}
} // namespace oasis_visualization
