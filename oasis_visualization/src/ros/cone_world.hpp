/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "cones/world.hpp"
#include "ros/neural_cones.hpp"

#include <filesystem>
#include <fstream>

#include <oasis_msgs/msg/cone_frame.hpp>
#include <oasis_msgs/msg/cone_world.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

namespace OASIS::CONES
{
using CameraMessage = oasis_msgs::msg::ConeFrame;
using WorldMessage = oasis_msgs::msg::ConeWorld;

inline bool Ingest(World& world,
                   const NeuralModel& model,
                   const CameraMessage& m,
                   const std::string& camera,
                   const std::string& calibration,
                   int64_t now)
{
  Frame f;
  if (m.camera != camera || m.calibration != calibration ||
      !Decode(f.observations, model, m.proposals, camera, now))
    return false;
  auto pose = LOCALIZATION::ReadPose(m.camera_in_t0.pose);
  if (!pose)
    return false;
  f.source = {m.camera,
              m.optical_frame,
              rclcpp::Time(m.proposals.header.stamp).nanoseconds(),
              *pose,
              Covariance(m.camera_in_t0.covariance.data()),
              cv::Matx33d(m.k.data())};
  if (m.generation_ns < 0 || m.generation_ns > f.source.ns || m.revision_ns < 0)
    return false;
  f.source.unsettled = m.unsettled;
  f.source.generation = m.generation_ns;
  f.source.revision = m.revision_ns;
  for (size_t i = 0; i < 3; ++i)
    f.mean[i] = m.mean_bgr[i];
  return world.Push(std::move(f), now);
}
inline WorldMessage Publish(const World& world,
                            int64_t now,
                            const std::string& model,
                            const std::string& calibration)
{
  WorldMessage m;
  m.header.stamp = rclcpp::Time(now);
  m.header.frame_id = TRAIN::BASE_FRAME;
  m.model_id = model;
  m.calibration = calibration;
  const auto& solution = world.Solution();
  m.hypotheses = solution.candidates.size();
  m.components = solution.selected.components;
  m.search_nodes = solution.selected.visits;
  m.utility = solution.selected.utility;
  m.gap_bound = solution.selected.gap;
  m.truncated = solution.truncated;
  m.registration_shift = world.Shifts();
  for (const auto& l : world.Landmarks())
  {
    const auto& h = l.history;
    auto& r = m.landmarks.emplace_back();
    r.object_class = "miniature-cone-35mm";
    r.id = l.fix.id;
    r.estimate = Encode(l.fix, true);
    r.state = WORLD::NAMES[static_cast<size_t>(h.state)];
    r.identity_uncertain = h.unknown;
    r.first_ns = h.first;
    r.last_ns = h.last;
    r.changed_ns = h.changed;
    r.support_ns = h.support;
    r.hits = h.hits;
    r.visible = h.visible;
    // Pseudocounts express two-update confirmation and accumulated
    // healthy misses. This support rank is not a probability.
    r.existence =
        h.restored || h.state == WORLD::State::Removed ? 0. : double(h.votes) / (2. + h.misses);
    r.correspondence = l.match;
    r.margin = l.margin;
    r.margin_upper = l.upper;
    r.competitors = l.competitors;
    for (auto& p : l.alternatives)
    {
      auto& q = r.alternatives.emplace_back();
      q.x = p[0];
      q.y = p[1];
      q.z = p[2];
    }
  }
  return m;
}

// Store only validated measured locations. Keep the full ROS envelope,
// including optical model, conditional covariance and source Jacobians.
inline void Checkpoint(const std::string& path, WorldMessage m)
{
  std::erase_if(m.landmarks,
                [](const auto& l) { return l.state != "confirmed" && l.state != "relocated"; });
  rclcpp::Serialization<WorldMessage> codec;
  rclcpp::SerializedMessage bytes;
  codec.serialize_message(&m, &bytes);
  std::ofstream out(path + ".tmp", std::ios::binary);
  out.write(reinterpret_cast<const char*>(bytes.get_rcl_serialized_message().buffer), bytes.size());
  out.close();
  if (!out)
    throw std::runtime_error("Cannot save cone checkpoint");
  std::filesystem::rename(path + ".tmp", path);
}
inline bool Restore(World& world,
                    const std::string& path,
                    const std::string& model,
                    const std::string& calibration,
                    int64_t now)
{
  std::ifstream in(path, std::ios::binary | std::ios::ate);
  // Reject short or oversized records before allocating middleware buffers
  if (!in || in.tellg() < 4 || in.tellg() > 4 * 1024 * 1024)
    return false;
  rclcpp::SerializedMessage bytes(static_cast<size_t>(in.tellg()));
  auto& data = bytes.get_rcl_serialized_message();
  data.buffer_length = static_cast<size_t>(in.tellg());
  in.seekg(0);
  if (!in.read(reinterpret_cast<char*>(data.buffer), data.buffer_length))
    return false;
  WorldMessage m;
  rclcpp::Serialization<WorldMessage> codec;
  codec.deserialize_message(&bytes, &m);
  if (m.model_id != model || m.calibration != calibration ||
      m.header.frame_id != TRAIN::BASE_FRAME || m.header.stamp.sec < 0 ||
      m.header.stamp.nanosec >= 1000000000 || rclcpp::Time(m.header.stamp).nanoseconds() > now)
    return false;
  World result;
  for (auto& l : m.landmarks)
  {
    if (l.object_class != "miniature-cone-35mm" || l.id != l.estimate.id || !l.id ||
        l.first_ns <= 0 || l.first_ns > l.last_ns || l.last_ns > now ||
        l.estimate.height_m != HEIGHT || (l.state != "confirmed" && l.state != "relocated"))
      return false;
    std::vector<Observation> views;
    for (auto& o : l.estimate.observations)
    {
      auto v = Read(o);
      if (!v || v->source.ns > l.last_ns)
        return false;
      views.push_back(*v);
    }
    auto fix = Locate(views);
    if (!fix)
      return false;
    fix->id = l.id;
    result.Restore(std::move(*fix), l.first_ns, l.last_ns);
  }
  if (result.Landmarks().size() != m.landmarks.size())
    return false;
  world = std::move(result);
  return true;
}
} // namespace OASIS::CONES
