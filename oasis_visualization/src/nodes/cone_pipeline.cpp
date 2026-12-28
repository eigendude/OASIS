/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "cone_pipeline.hpp"

#include "cone_camera.hpp"
#include "neural_pipeline.hpp"
#include "ros/cone_messages.hpp"
#include "train/messages.hpp"
#include "train/registration.hpp"

#include <deque>
#include <filesystem>
#include <mutex>

#include <oasis_msgs/msg/cone_world.hpp>
#include <rclcpp/rclcpp.hpp>

namespace oasis_visualization
{
using namespace OASIS;
using namespace CONES;
using namespace std::chrono_literals;
namespace
{
using WorldBatch = oasis_msgs::msg::ConeWorld;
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
  Impl(rclcpp::Node& n, const std::string& id, const cv::Matx33d& rectified)
    : node(n), historyLimit(id == "satellite" ? 16 : 6)
  {
    const auto qos = rclcpp::SensorDataQoS();
    output = node.create_subscription<Batch>(
        WORLD, qos,
        [this](Batch::ConstSharedPtr b)
        {
          if (b->header.frame_id != TRAIN::BASE_FRAME || b->header.stamp.sec < 0)
            return;
          std::lock_guard lock(historyMutex);
          if (!history.empty() && node.now().nanoseconds() + 500000000 <
                                      rclcpp::Time(history.back()->header.stamp).nanoseconds())
            history.clear();
          if (!history.empty() &&
              rclcpp::Time(b->header.stamp) <= rclcpp::Time(history.back()->header.stamp))
            return;
          history.push_back(std::move(b));
          if (history.size() > historyLimit)
            history.pop_front();
        });
    // The conventional pipeline stays warm for automatic failover.
    persistent = node.create_subscription<WorldBatch>(
        "/oasis/world/cones_v2", qos,
        [this](WorldBatch::ConstSharedPtr m)
        {
          if (m->header.frame_id != TRAIN::BASE_FRAME || m->header.stamp.sec < 0 ||
              m->header.stamp.nanosec >= 1000000000 || m->calibration.empty() ||
              !m->model_id.starts_with("minicone-v1-") || m->truncated)
            return;
          std::lock_guard lock(historyMutex);
          if (!recent.empty() && node.now().nanoseconds() + 500000000 <
                                     rclcpp::Time(recent.back()->header.stamp).nanoseconds())
            recent.clear();
          if (!recent.empty() &&
              rclcpp::Time(m->header.stamp) <= rclcpp::Time(recent.back()->header.stamp))
            return;
          recent.push_back(std::move(m));
          if (recent.size() > historyLimit)
            recent.pop_front();
        });
    // These views consume the shared map without becoming detector sources
    if (id == "station" || id == "satellite")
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
    const auto enabled = std::getenv("OASIS_CONE_WORLD");
    if (!enabled || std::string_view(enabled) != "0")
    {
      try
      {
        std::string path;
        if (auto home = std::getenv("HOME"); home && id == "desk")
        {
          auto root = std::filesystem::path(home) / ".local/state/oasis/cone-world";
          std::filesystem::create_directories(root);
          path = (root / "landmarks.cdr").string();
        }
        neural.emplace(node, id, TRAIN::SurveyPath(), path);
      }
      catch (const std::exception& e)
      {
        RCLCPP_WARN(node.get_logger(), "Neural cones unavailable: %s", e.what());
      }
    }
    publisher = node.create_publisher<Batch>(Topic(id), 2);
    camera.emplace(n, id, rectified,
                   [this](const cv::Mat& image, const Exposure& s, const Exposure& neuralPose,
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
                     if (neural)
                       neural->Measure(image, neuralPose, mounts);
                   });
  }
  rclcpp::Node& node;
  rclcpp::Publisher<Batch>::SharedPtr publisher, world;
  std::vector<rclcpp::Subscription<Batch>::SharedPtr> inputs;
  rclcpp::Subscription<Batch>::SharedPtr output;
  rclcpp::TimerBase::SharedPtr timer;
  Detector detector;
  CONES::Map map;
  // Satellite frames can arrive over 600 ms after capture. Retain enough
  // 10 Hz maps to look up the exposure without relaxing At's freshness cut.
  const size_t historyLimit;
  std::mutex historyMutex;
  std::deque<Batch::ConstSharedPtr> history;
  rclcpp::Subscription<WorldBatch>::SharedPtr persistent;
  std::deque<WorldBatch::ConstSharedPtr> recent;
  // Destroy first to join the worker before releasing its state
  std::optional<NeuralPipeline> neural;
  std::optional<ConeCamera> camera;
};

ConePipeline::ConePipeline(rclcpp::Node& node, const std::string& camera, const cv::Matx33d& k)
  : m_impl(std::make_unique<Impl>(node, camera, k))
{
}
ConePipeline::~ConePipeline() = default;

void ConePipeline::SetDesks(const std::array<cv::Affine3d, 3>& desks)
{
  if (m_impl->neural)
    m_impl->neural->SetDesks(desks);
  if (m_impl->camera)
    m_impl->camera->SetDesks(desks);
}

std::vector<Fix> ConePipeline::At(int64_t exposure) const
{
  Batch::ConstSharedPtr data;
  WorldBatch::ConstSharedPtr persistent;
  {
    std::lock_guard lock(m_impl->historyMutex);
    for (const auto& b : m_impl->recent)
    {
      const auto age = exposure - rclcpp::Time(b->header.stamp).nanoseconds();
      if (age >= 0 && age < 500000000)
        persistent = b;
    }
    for (const auto& b : m_impl->history)
    {
      const auto age = exposure - rclcpp::Time(b->header.stamp).nanoseconds();
      if (age >= 0 && age < 500000000)
        data = b;
    }
  }
  std::vector<Fix> result;
  if (persistent)
  {
    for (const auto& l : persistent->landmarks)
    {
      const auto it = std::find(WORLD::NAMES.begin(), WORLD::NAMES.end(), l.state);
      if (it == WORLD::NAMES.end() || l.state == "candidate" ||
          (l.state == "uncertain" && !(l.existence > 0)) || l.last_ns > exposure ||
          l.last_ns <= 0 || l.object_class != "miniature-cone-35mm" || !l.id ||
          l.id != l.estimate.id)
        continue;
      Fix f;
      f.id = l.id;
      f.state = static_cast<WORLD::State>(it - WORLD::NAMES.begin());
      if (l.margin < .2 || l.state == "uncertain")
        f.competition = Competition::NearTie;
      const auto& c = l.estimate;
      f.position = {c.base_m.x, c.base_m.y, c.base_m.z};
      f.covariance = cv::Matx33d(c.covariance.data());
      if (!cv::checkRange(f.position) || !cv::checkRange(f.covariance) || c.height_m != HEIGHT)
        continue;
      for (auto& o : c.observations)
        if (auto v = Read(o); v && v->source.ns <= l.last_ns)
          f.views.push_back(*v);
      if (!f.views.empty() && f.views.size() == c.observations.size())
        result.push_back(std::move(f));
    }
    return result;
  }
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
