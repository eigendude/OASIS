/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "cone_camera.hpp"

#include "ros/guide_calibration.hpp"
#include "ros/landmarks.hpp"
#include "train/registration.hpp"

#include <algorithm>
#include <condition_variable>
#include <map>
#include <mutex>
#include <thread>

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
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Camera = LOCALIZATION::Stamped;
using Clock = std::chrono::steady_clock;
} // namespace

struct ConeCamera::Impl
{
  Impl(rclcpp::Node& n, const std::string& id, const cv::Matx33d& rectified, Sink callback)
    : node(n), name(id), k(rectified), sink(std::move(callback))
  {
    const auto qos = rclcpp::SensorDataQoS();
    const bool hall = id == "hallway";
    const std::string prefix = "/oasis/" + name + "/";
    const auto topic = prefix + "hd/" +
                       (hall           ? "image_color_rect"
                        : id == "desk" ? "image_raw"
                                       : "image_rect_full");
    // Select one in three 15 Hz exposures, even with no HUD subscribers
    images = node.create_subscription<Image>(topic, qos,
                                             [this](Image::ConstSharedPtr m)
                                             {
                                               const auto ns =
                                                   rclcpp::Time(m->header.stamp).nanoseconds();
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
    sink(image, s, f.mounts, begin);
  }
  rclcpp::Node& node;
  std::string name;
  cv::Matx33d k;
  rclcpp::Subscription<Image>::SharedPtr images;
  rclcpp::Subscription<Info>::SharedPtr infos;
  rclcpp::Subscription<Camera>::SharedPtr poses;
  Sink sink;
  std::optional<LOCALIZATION::DeskPoses> tables;
  std::map<int64_t, Frame> pending;
  int64_t lastImage{}, lastJob{};
  std::mutex mutex;
  std::condition_variable ready;
  std::optional<Frame> job;
  bool stop{};
  std::thread worker;
};

ConeCamera::ConeCamera(rclcpp::Node& node,
                       const std::string& camera,
                       const cv::Matx33d& k,
                       Sink sink)
  : m_impl(std::make_unique<Impl>(node, camera, k, std::move(sink)))
{
}
ConeCamera::~ConeCamera() = default;
void ConeCamera::SetDesks(const std::array<cv::Affine3d, 3>& desks)
{
  m_impl->tables = desks;
  m_impl->pending.clear();
}

} // namespace oasis_visualization
