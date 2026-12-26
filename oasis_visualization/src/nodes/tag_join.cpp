/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace oasis_visualization
{
// apriltag_ros processes one codebook per node. Each image must reach
// registration exactly once, with all codebooks on the same pixel grid.
class TagJoin final : public rclcpp::Node
{
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;

public:
  explicit TagJoin(const rclcpp::NodeOptions& options) : Node("tag_join", options)
  {
    const auto families = declare_parameter<std::vector<std::string>>("families");
    if (families.size() < 2)
      throw std::invalid_argument("Expected at least two detector families");
    const auto output = declare_parameter<std::string>("output");
    m_output = create_publisher<Tags>(output, 5);
    for (const auto& family : families)
      m_inputs.push_back(create_subscription<Tags>(
          output + "/" + family, rclcpp::SensorDataQoS(),
          [this, slot = m_inputs.size(), family](Tags::ConstSharedPtr batch)
          {
            if (std::any_of(batch->detections.begin(), batch->detections.end(),
                            [&](const auto& d) { return d.family != family; }))
              return;
            const auto ns = rclcpp::Time(batch->header.stamp).nanoseconds();
            auto& parts = m_pending[ns];
            parts.resize(m_inputs.size());
            parts[slot] = batch;
            if (std::all_of(parts.begin(), parts.end(),
                            [&](const auto& p) { return p && p->header == batch->header; }))
            {
              Tags merged;
              merged.header = batch->header;
              for (const auto& p : parts)
                merged.detections.insert(merged.detections.end(), p->detections.begin(),
                                         p->detections.end());
              m_output->publish(merged);
              m_pending.erase(ns);
            }
            // Drop incomplete exposures under packet loss.
            while (m_pending.size() > 8)
              m_pending.erase(m_pending.begin());
          }));
  }

private:
  rclcpp::Publisher<Tags>::SharedPtr m_output;
  std::vector<rclcpp::Subscription<Tags>::SharedPtr> m_inputs;
  std::map<int64_t, std::vector<Tags::ConstSharedPtr>> m_pending;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::TagJoin)
