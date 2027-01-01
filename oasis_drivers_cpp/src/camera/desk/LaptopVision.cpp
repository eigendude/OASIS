/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "LaptopVision.hpp"

#include "camera/LatestFrame.hpp"
#include "localization/tilt.hpp"
#include "train/scene.hpp"

#include <apriltag/apriltag.h>
#include <apriltag/tag36h11.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace OASIS::Laptop
{
struct Vision::Worker
{
  using Info = sensor_msgs::msg::CameraInfo;
  using Image = sensor_msgs::msg::Image;
  struct Input
  {
    Stamp arrival; // Subscriber entry time, ns
    Image::ConstSharedPtr image; // Immutable native frame
  };

  Worker(rclcpp::Node& owner, const std::string& path) : node(owner), scene(path)
  {
    cv::Mat values, vectors;
    cv::eigen(scene.tagPoseCov, values, vectors);
    cv::max(values, 0, values);
    cv::sqrt(values, values);
    factors = cv::Mat::diag(values) * vectors;
    if (cv::norm(scene.w1Plane) > 0)
      walls.push_back(scene.w1Plane);
    apriltag_detector_add_family_bits(detector.get(), family.get(), 2);
    detector->quad_decimate = 1.5;
    detector->nthreads = 3;
    auto qos = rclcpp::SensorDataQoS();
    info = node.create_subscription<Info>("/oasis/desk/camera_info", qos,
                                          [this](Info::ConstSharedPtr m)
                                          {
                                            metadata[rclcpp::Time(m->header.stamp).nanoseconds()] =
                                                m;
                                            while (metadata.size() > 5)
                                              metadata.erase(metadata.begin());
                                            Match();
                                          });
    image = node.create_subscription<Image>("/oasis/desk/image_nv12", qos.keep_last(1),
                                            [this](Image::ConstSharedPtr m)
                                            {
                                              pending = std::make_shared<Input>(
                                                  Input{Now(), std::move(m)});
                                              Match();
                                            });
    thread = std::thread([this] { Run(); });
  }
  ~Worker()
  {
    queue.Close();
    thread.join();
  }
  Stamp Now() const { return node.now().nanoseconds(); }
  void Match()
  {
    if (!pending)
      return;
    const auto& header = pending->image->header;
    auto it = metadata.find(rclcpp::Time(header.stamp).nanoseconds());
    if (it == metadata.end())
      return;
    auto frame = std::move(pending);
    const auto& c = *it->second;
    if (header != c.header || header.frame_id != "desk_camera_optical_frame" || c.width != 1920 ||
        c.height != 1080 || c.distortion_model != "plumb_bob" ||
        c.d != std::vector<double>(5, 0.) ||
        c.k != std::array<double, 9>{1367.71, 0, 959.5, 0, 1367.71, 539.5, 0, 0, 1})
      frame->image.reset();
    queue.Put(std::move(frame));
  }
  void Run()
  {
    while (auto input = queue.Take())
    {
      Result r;
      r.arrival = input->arrival;
      try
      {
        if (input->image)
          Solve(*input->image, r);
      }
      catch (const std::exception& e)
      {
        RCLCPP_WARN(node.get_logger(), "Desk measurement: %s", e.what());
      }
      r.complete = Now();
      if (!r.fix)
      {
        mount = {};
        ++epoch;
      }
      std::lock_guard lock(mutex);
      result = std::move(r);
    }
  }
  void Solve(const Image& m, Result& r)
  {
    r.stamp = rclcpp::Time(m.header.stamp).nanoseconds();
    if (m.encoding != "nv12" || m.width != 1920 || m.height != 1080 || m.step != 1920 ||
        m.data.size() != 1920 * 1080 * 3 / 2 || r.stamp <= 0 || r.arrival < r.stamp ||
        Now() - r.stamp > 200000000)
      return;
    // The detector has a mutable C API. Never modify the ROS buffer.
    gray.assign(m.data.begin(), m.data.begin() + 1920 * 1080);
    image_u8_t y{1920, 1080, 1920, gray.data()};
    std::unique_ptr<zarray_t, decltype(&apriltag_detections_destroy)> tags(
        apriltag_detector_detect(detector.get(), &y), apriltag_detections_destroy);
    r.detected = Now();
    if (!tags)
      return;
    r.count = zarray_size(tags.get());
    std::map<int, int> seen;
    std::map<int, LOCALIZATION::Print> measured;
    for (int j = 0; j < r.count; ++j)
    {
      apriltag_detection_t* tag{};
      zarray_get(tags.get(), j, &tag);
      auto slot = scene.Find("tag36h11", tag->id);
      if (!slot || !scene.prints[*slot].reference)
        continue;
      ++seen[tag->id];
      LOCALIZATION::Print p;
      cv::Vec3d center{};
      for (int i = 0; i < 4; ++i)
      {
        const double x = tag->p[i][0] - .5, y = tag->p[i][1] - .5;
        if (!(x >= 0 && x < 1920 && y >= 0 && y < 1080))
          break;
        p.uv.emplace_back(x, y);
        cv::Vec3d point(scene.opticalTags.ptr<double>(4 * *slot + i));
        p.xyz.emplace_back(point);
        center += point * .25;
      }
      if (p.uv.size() != 4)
        continue;
      p.landmark.pose.translation(center);
      p.landmark.covariance =
          LOCALIZATION::Cov(scene.tagPoseCov(cv::Rect(6 * *slot, 6 * *slot, 6, 6)));
      for (int i = 0; i < factors.rows; i++)
        p.landmark.shared.emplace_back(factors.ptr<double>(i) + 6 * *slot);
      measured.emplace(tag->id, std::move(p));
    }
    std::vector<LOCALIZATION::Print> prints;
    Observation o;
    for (const auto& [id, p] : measured)
      if (seen[id] == 1)
      {
        prints.push_back(p);
        for (int i = 0; i < 4; i++)
          o.pixels[4 * id + i] = {p.uv[i].x, p.uv[i].y};
      }
    const cv::Matx33d k(1367.71, 0, 959.5, 0, 1367.71, 539.5, 0, 0, 1);
    auto pose = mount.Observe(prints, k, 3., {}, r.stamp, true, walls);
    if (!pose || mount.State() == LOCALIZATION::Registration::Confirmed)
      return;
    o.epoch = epoch;
    o.camera.time = r.stamp;
    o.camera.p = Eigen::Map<const V>(pose->pose.translation().val);
    o.camera.r = Eigen::Map<const R>(pose->pose.rotation().val).transpose();
    o.camera.cov = Eigen::Map<const Cov>(pose->covariance.val);
    for (const auto& v : pose->shared)
      o.shared.emplace_back(Eigen::Map<const Eigen::Matrix<double, 6, 1>>(v.val));
    r.fix = std::move(o);
  }
  rclcpp::Node& node;
  TRAIN::Scene scene;
  cv::Mat factors;
  std::vector<cv::Vec4d> walls{{0, 1, 0, 0}};
  LOCALIZATION::CameraMount mount;
  uint64_t epoch{1};
  std::unique_ptr<apriltag_family_t, decltype(&tag36h11_destroy)> family{tag36h11_create(),
                                                                         tag36h11_destroy};
  std::unique_ptr<apriltag_detector_t, decltype(&apriltag_detector_destroy)> detector{
      apriltag_detector_create(), apriltag_detector_destroy};
  std::vector<uint8_t> gray;
  std::map<Stamp, Info::ConstSharedPtr> metadata;
  std::shared_ptr<Input> pending;
  Camera::LatestFrame<Input> queue;
  std::mutex mutex;
  std::optional<Result> result;
  rclcpp::Subscription<Info>::SharedPtr info;
  rclcpp::Subscription<Image>::SharedPtr image;
  std::thread thread;
};
Vision::Vision(rclcpp::Node& node, const std::string& survey)
  : m_worker(std::make_unique<Worker>(node, survey))
{
}
Vision::~Vision() = default;
std::optional<Vision::Result> Vision::Take()
{
  std::lock_guard lock(m_worker->mutex);
  return std::exchange(m_worker->result, {});
}
} // namespace OASIS::Laptop
