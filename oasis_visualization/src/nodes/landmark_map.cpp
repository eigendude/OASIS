/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/landmarks.hpp"

#include <cmath>
#include <limits>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/string.hpp>

namespace oasis_visualization
{
using namespace OASIS::LOCALIZATION;
using OASIS::TRAIN::Pose;
using OASIS::TRAIN::Query;
using OASIS::TRAIN::Scene;
using OASIS::TRAIN::StaticScene;
using OASIS::TRAIN::Survey;
using OASIS::TRAIN::SurveyPath;

class LandmarkMap final : public rclcpp::Node
{
public:
  explicit LandmarkMap(const rclcpp::NodeOptions& options) : Node("landmark_map", options)
  {
    if (m_identity != OASIS::TRAIN::SceneIdentity(SurveyPath()))
      throw std::runtime_error("Scene changed during map startup");
    // Numeric overrides have no header. Refuse old launch files explicitly.
    for (const auto& [name, value] : get_node_parameters_interface()->get_parameter_overrides())
      if (name == "desks" || name == "checkerboard" || name.starts_with("tag_") ||
          name.starts_with("t0.tag_") || name == "t0.checkerboard")
        throw std::invalid_argument("Use a T0 room file for prints and t0.desks for furniture");
    m_source = create_publisher<std_msgs::msg::String>("/oasis/world/map_source", MapQuality());
    m_tags = create_publisher<Map>("/oasis/world/apriltags", MapQuality());
    m_board = create_publisher<Stamped>("/oasis/world/checkerboard", MapQuality());
    m_desks = create_publisher<DeskMap>("/oasis/world/desks", MapQuality());
    m_origin = create_publisher<Stamped>("/oasis/world/j1", MapQuality());
    m_validate = add_on_set_parameters_callback(
        [](const auto& params)
        {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto& p : params)
          {
            if (p.get_name() == "t0.desks")
            {
              if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY &&
                  ValidDesks(p.as_double_array()))
                continue;
              result.successful = false;
              result.reason = "Expected three finite XYZ and Rodrigues vectors in T0";
              return result;
            }
          }
          return result;
        });
    declare_parameter<std::vector<double>>(
        "t0.desks",
        {m_scene.desks.ptr<double>(), m_scene.desks.ptr<double>() + m_scene.desks.total()});
    m_survey = create_subscription<Survey>("/oasis/track/survey", MapQuality(),
                                           [this](Survey::ConstSharedPtr s)
                                           {
                                             if (s->header.frame_id == OASIS::TRAIN::BASE_FRAME)
                                             {
                                               m_j1 = s;
                                               Publish();
                                             }
                                           });
    m_update = add_post_set_parameters_callback(
        [this](const auto& parameters)
        {
          for (const auto& p : parameters)
            if (p.get_name() == "t0.desks")
            {
              Publish();
              return;
            }
        });
  }

private:
  void Publish()
  {
    if (!m_j1)
      return;
    Stamped j1, board;
    Map tags;
    tags.header.frame_id = OASIS::TRAIN::BASE_FRAME;
    tags.header.stamp = now();
    auto desks = DeskLandmarks(get_parameter("t0.desks").as_double_array());
    j1.header = board.header = desks.header = tags.header;
    j1.pose = m_j1->j1;
    const auto origin = Read(j1.pose).covariance;
    // Keep the physical print on its configured surface. The spread
    // between the wall and rail surveys is an additional mounting error.
    auto print = Read(m_nominal.checkerboard);
    const auto measured = m_scene.station * m_scene.stationFromBoard;
    const auto dp = measured.translation() - m_scene.opticalBoard.translation();
    const auto dr = cv::Affine3d(measured.rotation() * m_scene.opticalBoard.rotation().t()).rvec();
    const Vector residual(dp[0], dp[1], dp[2], dr[0], dr[1], dr[2]);
    print.covariance += residual * residual.t();
    print.covariance +=
        Transport(origin, print.pose.translation() - Read(j1.pose).pose.translation());
    board.pose = Message(print);
    tags.pose_covariance = m_nominal.tag_pose_covariance;
    tags.entries = m_nominal.tags;
    for (auto& entry : tags.entries)
    {
      if (!entry.initialized)
        continue;
      auto value = Read(entry.pose);
      value.covariance +=
          Transport(origin, value.pose.translation() - Read(j1.pose).pose.translation());
      entry.pose = Message(value);
    }
    m_origin->publish(j1);
    m_board->publish(board);
    m_tags->publish(tags);
    m_desks->publish(desks);
    std_msgs::msg::String source;
    source.data =
        OASIS::TRAIN::MapSource(m_identity, rclcpp::Time(tags.header.stamp).nanoseconds(), m_scene,
                                *m_j1, get_parameter("t0.desks").as_double_array());
    m_source->publish(source);
  }

  const std::string m_identity = OASIS::TRAIN::SceneIdentity(SurveyPath());
  const Scene m_scene{SurveyPath()};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_source;
  const Query::Response m_nominal = StaticScene(m_scene);
  Survey::ConstSharedPtr m_j1;
  rclcpp::Subscription<Survey>::SharedPtr m_survey;
  rclcpp::Publisher<Map>::SharedPtr m_tags;
  rclcpp::Publisher<DeskMap>::SharedPtr m_desks;
  rclcpp::Publisher<Stamped>::SharedPtr m_board, m_origin;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr m_validate;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr m_update;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::LandmarkMap)
