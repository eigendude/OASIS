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

namespace oasis_visualization
{
using namespace OASIS::LOCALIZATION;
using OASIS::TRAIN::Pose;
using OASIS::TRAIN::Query;
using OASIS::TRAIN::Scene;
using OASIS::TRAIN::StaticScene;
using OASIS::TRAIN::Survey;
using OASIS::TRAIN::SurveyPath;
using OASIS::TRAIN::Transform;

class LandmarkMap final : public rclcpp::Node
{
public:
  explicit LandmarkMap(const rclcpp::NodeOptions& options) : Node("landmark_map", options)
  {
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
            if (p.get_name() == "desks")
            {
              if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY &&
                  ValidDesks(p.as_double_array()))
                continue;
              result.successful = false;
              result.reason = "Expected three finite XYZ and Rodrigues vectors in J1";
              return result;
            }
            if (p.get_name() != "checkerboard" && !p.get_name().starts_with("tag_"))
              continue;
            if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY)
            {
              auto& v = p.as_double_array();
              if (v.empty() ||
                  (v.size() == 12 &&
                   std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); }) &&
                   std::all_of(v.begin() + 6, v.end(), [](double x) { return x > 0; })))
                continue;
            }
            result.successful = false;
            result.reason =
                "Expected XYZ, Rodrigues vector and six positive sigmas, or [] for survey";
          }
          return result;
        });
    for (size_t i = 0; i < m_nominal.tags.size(); ++i)
      declare_parameter<std::vector<double>>("tag_" + std::to_string(i), std::vector<double>{});
    declare_parameter<std::vector<double>>("checkerboard", std::vector<double>{});
    declare_parameter<std::vector<double>>("desks", {DESK_SURVEY.begin(), DESK_SURVEY.end()});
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
            if (p.get_name() == "desks" || p.get_name() == "checkerboard" ||
                p.get_name().starts_with("tag_"))
            {
              Publish();
              return;
            }
        });
  }

private:
  Estimate Landmark(const std::string& name, const Pose& old, const Cov& origin) const
  {
    auto v = get_parameter(name).as_double_array();
    Estimate value = Read(old);
    const auto j1 = Transform(m_j1->j1).inv();
    const auto axes = Axes(j1.rotation());
    value.pose = j1 * value.pose;
    value.covariance = axes * value.covariance * axes.t();
    if (!v.empty())
    {
      value.pose = cv::Affine3d(cv::Vec3d(v[3], v[4], v[5]), cv::Vec3d(v[0], v[1], v[2]));
      value.covariance = Cov::zeros();
      for (int i = 0; i < 6; ++i)
        value.covariance(i, i) = v[6 + i] * v[6 + i];
    }
    value.covariance += Transport(origin, value.pose.translation());
    return value;
  }

  void Publish()
  {
    if (!m_j1)
      return;
    Stamped j1, board;
    Map tags;
    tags.header.frame_id = "J1";
    tags.header.stamp = now();
    auto desks = DeskLandmarks(get_parameter("desks").as_double_array());
    j1.header = board.header = desks.header = tags.header;
    const auto axes = Axes(Transform(m_j1->j1).rotation().t());
    const auto origin = axes * Read(m_j1->j1).covariance * axes.t();
    j1.pose = Message({cv::Affine3d::Identity(), origin});
    // Anchor the print to the direct Station rail survey. The spread
    // between the wall and rail surveys is an additional mounting error.
    auto print = Read(m_nominal.checkerboard);
    const auto measured = m_scene.station * m_scene.stationFromBoard;
    const auto dp = measured.translation() - print.pose.translation();
    const auto dr = cv::Affine3d(measured.rotation() * print.pose.rotation().t()).rvec();
    const Vector residual(dp[0], dp[1], dp[2], dr[0], dr[1], dr[2]);
    print.pose = measured;
    print.covariance += residual * residual.t();
    board.pose = Message(Landmark("checkerboard", Message(print), origin));
    for (size_t i = 0; i < m_nominal.tags.size(); ++i)
    {
      auto& entry = tags.entries.emplace_back();
      entry.family = "tag36h11";
      entry.id = i;
      entry.initialized = true;
      entry.pose = Message(Landmark("tag_" + std::to_string(i), m_nominal.tags[i], origin));
      entry.last_reprojection_error_px = std::numeric_limits<double>::quiet_NaN();
    }
    m_origin->publish(j1);
    m_board->publish(board);
    m_tags->publish(tags);
    m_desks->publish(desks);
  }

  const Scene m_scene{SurveyPath()};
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
