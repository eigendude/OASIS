/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "train/boxcar_flow.hpp"
#include "train/satellite.hpp"

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace oasis_visualization
{
// No subscriptions to control, the fused trajectory or other cameras
class FlowWriter
{
  using Text = std_msgs::msg::String;
  using Json = nlohmann::json;

public:
  FlowWriter(rclcpp::Node& node,
             const OASIS::TRAIN::Scene& scene,
             const std::string& camera,
             const std::string& geometry)
    : m_node(node), m_camera(camera), m_geometry(geometry), m_flow(scene), m_length(scene.Length())
  {
    m_output =
        node.create_publisher<Text>("/oasis/boxcar/flow/" + camera, rclcpp::QoS(8).best_effort());
  }

  void Reset()
  {
    m_flow.Reset();
    m_prior = nullptr;
  }

  void Write(OASIS::TRAIN::FlowFrame frame)
  {
    const auto& e = frame.event;
    const auto& lens = frame.lens;
    auto result = m_flow.Update(frame);
    Json support = {{"ns", e.ns},
                    {"pose_ns", frame.poseNs},
                    {"generation", frame.generation},
                    {"revision", frame.revision},
                    {"optical_from_t0", lens.optical.matrix.val},
                    {"pose_covariance", lens.covariance.val},
                    {"k", lens.k.val},
                    {"d", lens.d.val},
                    {"fisheye", lens.fisheye},
                    {"luminance", frame.owner ? "nv12-y" : "bgr8-gray"},
                    {"width", frame.gray.cols},
                    {"height", frame.gray.rows}};
    auto peaks = Json::array();
    for (int i = 0; i < e.count; i++)
    {
      const auto& p = e.peaks[i];
      peaks.push_back({p.s, p.scale, p.score, p.shared, p.support});
    }
    support["peaks"] = peaks;
    Json row = {{"schema", "oasis.boxcar.flow/1"},
                {"camera", m_camera},
                {"source", e.source},
                {"geometry", m_geometry},
                {"length_m", m_length},
                {"exposure_ns", e.ns},
                {"image_receipt_ns", e.receipt},
                {"done_ns", m_node.now().nanoseconds()},
                {"current", support},
                {"status", result.status},
                {"located", result.located},
                {"matches", result.matches},
                {"from_ns", e.from}};
    if (result.located)
      row["position_m"] = std::fmod(e.peaks[0].s + m_length, m_length);
    if (e.from)
    {
      row["previous"] = m_prior;
      row["flow_position_m"] = result.position;
      row["flow_weight"] = result.weight;
      row["position_displacement_speed_scale_matrix"] = result.envelope.val;
      row["velocity_mps"] = e.speed;
      row["sensitivity_mps"] = e.speedScale;
      row["displacement_m"] = e.speed * ((e.ns - e.from) * 1e-9);
      row["flow_px"] = {result.shift.x, result.shift.y};
      row["camera_px"] = {result.camera.x, result.camera.y};
      row["tangent_px_m"] = {result.tangent.x, result.tangent.y};
      row["scatter_px"] = result.scatter;
    }
    m_prior = std::move(support);
    Text msg;
    msg.data = row.dump();
    m_output->publish(msg);
  }

private:
  rclcpp::Node& m_node;
  std::string m_camera, m_geometry;
  OASIS::TRAIN::BoxcarFlow m_flow;
  double m_length;
  Json m_prior;
  rclcpp::Publisher<Text>::SharedPtr m_output;
};
} // namespace oasis_visualization
