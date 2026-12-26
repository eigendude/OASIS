/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "cone_pipeline.hpp"

#include "cone_camera.hpp"
#include "ros/cone_messages.hpp"

#include <deque>
#include <mutex>

#include <rclcpp/rclcpp.hpp>

namespace oasis_visualization
{
using namespace OASIS;
using namespace CONES;
using namespace std::chrono_literals;
namespace
{
using Batch = oasis_msgs::msg::TrafficConeArray;
using Clock = std::chrono::steady_clock;
constexpr auto WORLD = "/oasis/world/traffic_cones";
std::string Topic(const std::string& id)
{
  return "/oasis/" + id + "/traffic_cones";
}

} // namespace

struct ConePipeline::Impl
{
  Impl(rclcpp::Node& n, const std::string& id, const cv::Matx33d& rectified) : node(n)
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
    publisher = node.create_publisher<Batch>(Topic(id), 2);
    camera.emplace(n, id, rectified,
                   [this](const cv::Mat& image, const Exposure& s,
                          std::span<const cv::Affine3d> mounts, Clock::time_point begin)
                   {
                     Batch b;
                     b.header.frame_id = TRAIN::BASE_FRAME;
                     b.header.stamp = rclcpp::Time(s.ns);
                     for (const auto& v : detector.Measure(image, s, mounts))
                       if (auto fix = Locate({v}))
                         b.cones.push_back(Encode(*fix));
                     b.processing_s = std::chrono::duration<double>(Clock::now() - begin).count();
                     publisher->publish(b);
                   });
  }
  rclcpp::Node& node;
  rclcpp::Publisher<Batch>::SharedPtr publisher, world;
  std::vector<rclcpp::Subscription<Batch>::SharedPtr> inputs;
  rclcpp::Subscription<Batch>::SharedPtr output;
  rclcpp::TimerBase::SharedPtr timer;
  Detector detector;
  CONES::Map map;
  std::mutex historyMutex;
  std::deque<Batch::ConstSharedPtr> history;
  // Destroy first to join the worker before releasing its state
  std::optional<ConeCamera> camera;
};

ConePipeline::ConePipeline(rclcpp::Node& node, const std::string& camera, const cv::Matx33d& k)
  : m_impl(std::make_unique<Impl>(node, camera, k))
{
}
ConePipeline::~ConePipeline() = default;

void ConePipeline::SetDesks(const std::array<cv::Affine3d, 3>& desks)
{
  if (m_impl->camera)
    m_impl->camera->SetDesks(desks);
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
    if (std::find(c.unresolved.begin(), c.unresolved.end(), "near-tied camera matches") !=
        c.unresolved.end())
      f.competition = Competition::NearTie;
    else if (std::find(c.unresolved.begin(), c.unresolved.end(),
                       "multiple compatible camera matches") != c.unresolved.end())
      f.competition = Competition::Multiple;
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
