/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "cone_camera.hpp"
#include "neural_pipeline.hpp"
#include "ros/landmarks.hpp"
#include "train/messages.hpp"
#include "train/registration.hpp"

#include <set>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <rclcpp/rclcpp.hpp>

namespace oasis_visualization
{
using namespace OASIS;
using namespace CONES;
using namespace std::chrono_literals;
namespace
{
using Clock = std::chrono::steady_clock;
const std::set<std::string> CAMERAS = {"desk", "falcon", "hallway"};
} // namespace

class NeuralCones final : public rclcpp::Node
{
public:
  NeuralCones() : Node("neural_cones")
  {
    const auto cameras =
        declare_parameter<std::vector<std::string>>("cameras", std::vector<std::string>{});
    const auto path = declare_parameter<std::string>("survey", TRAIN::SurveyPath());
    const TRAIN::Scene scene(path);
    const auto share = ament_index_cpp::get_package_share_path("oasis_visualization");
    const auto encoder =
        declare_parameter<std::string>("model", (share / "models/cones/cones.txt").string());
    const auto head = declare_parameter<std::string>("correspondence",
                                                     (share / "models/cones/match.txt").string());
    const auto state = declare_parameter<std::string>("state_path", "");
    const auto revision = declare_parameter<std::string>("calibration_revision", "native-hd-v1");
    std::set<std::string> seen;
    for (const auto& id : cameras)
    {
      if (!CAMERAS.contains(id) || !seen.insert(id).second)
        throw std::invalid_argument("Unknown or duplicate cone camera " + id);
      auto& pipeline = m_pipelines.emplace_back(
          std::make_unique<NeuralPipeline>(*this, id, path, state, encoder, head, revision));
      m_cameras.push_back(std::make_unique<ConeCamera>(
          *this, id, id == "hallway" ? scene.hallwayK : scene.falconK,
          [stream = pipeline.get()](const cv::Mat& image, const Exposure&, const Exposure& s,
                                    std::span<const cv::Affine3d> desks, Clock::time_point)
          { stream->Measure(image, s, desks); }));
    }
    if (seen.empty())
      throw std::invalid_argument("Specify local cameras");
    m_desks =
        create_subscription<LOCALIZATION::DeskMap>("/oasis/world/desks", LOCALIZATION::MapQuality(),
                                                   [this](const LOCALIZATION::DeskMap& msg)
                                                   {
                                                     if (auto desks = LOCALIZATION::ReadDesks(msg))
                                                     {
                                                       for (const auto& pipeline : m_pipelines)
                                                         pipeline->SetDesks(*desks);
                                                       for (const auto& camera : m_cameras)
                                                         camera->SetDesks(*desks);
                                                     }
                                                   });
  }

private:
  std::vector<std::unique_ptr<NeuralPipeline>> m_pipelines;
  rclcpp::Subscription<LOCALIZATION::DeskMap>::SharedPtr m_desks;
  std::vector<std::unique_ptr<ConeCamera>> m_cameras;
};
} // namespace oasis_visualization

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<oasis_visualization::NeuralCones>());
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(rclcpp::get_logger("neural_cones"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
