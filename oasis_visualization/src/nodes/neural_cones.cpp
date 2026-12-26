/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/neural_cones.hpp"

#include "cone_camera.hpp"

#include <fstream>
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
std::string Topic(const std::string& name)
{
  return "/oasis/" + name + "/neural_cones";
}

NeuralModel Load(rclcpp::Node& node)
{
  const auto share = ament_index_cpp::get_package_share_path("oasis_visualization");
  const auto path =
      node.declare_parameter<std::string>("model", (share / "models/cones/cones.txt").string());
  std::ifstream file(path);
  auto net = NeuralModel::Load(file);
  if (!net)
    throw std::runtime_error("Invalid cone model " + path);
  RCLCPP_INFO(node.get_logger(), "Cone model %s", net->Id().c_str());
  return *net;
}
} // namespace

class NeuralCones final : public rclcpp::Node
{
public:
  NeuralCones() : Node("neural_cones"), m_model(Load(*this))
  {
    const auto cameras =
        declare_parameter<std::vector<std::string>>("cameras", std::vector<std::string>{});
    const TRAIN::Scene scene(declare_parameter<std::string>("survey", TRAIN::SurveyPath()));
    std::set<std::string> seen;
    for (const auto& id : cameras)
    {
      if (!CAMERAS.contains(id) || !seen.insert(id).second)
        throw std::invalid_argument("Unknown or duplicate cone camera " + id);
      // Only the Desk host owns the world map
      if (id == "desk")
        ConnectWorld();
      auto output = create_publisher<NeuralBatch>(Topic(id), rclcpp::SensorDataQoS().keep_last(1));
      m_cameras.push_back(std::make_unique<ConeCamera>(
          *this, id, id == "hallway" ? scene.hallwayK : scene.falconK,
          [this, output](const cv::Mat& image, const Exposure& s,
                         std::span<const cv::Affine3d> desks, Clock::time_point start)
          {
            NeuralBatch b;
            b.header.frame_id = TRAIN::BASE_FRAME;
            b.header.stamp = rclcpp::Time(s.ns);
            b.model_id = m_model.Id();
            for (const auto& v : m_model.Propose(image, s, desks))
              if (const auto fix = Locate({v}))
                Append(b, *fix, v.score);
            b.processing_s = std::chrono::duration<double>(Clock::now() - start).count();
            output->publish(b);
          }));
    }
    if (seen.empty())
      throw std::invalid_argument("Specify local cameras");
    m_desks =
        create_subscription<LOCALIZATION::DeskMap>("/oasis/world/desks", LOCALIZATION::MapQuality(),
                                                   [this](const LOCALIZATION::DeskMap& msg)
                                                   {
                                                     if (auto desks = LOCALIZATION::ReadDesks(msg))
                                                       for (const auto& camera : m_cameras)
                                                         camera->SetDesks(*desks);
                                                   });
  }

private:
  void ConnectWorld()
  {
    for (const auto& id : CAMERAS)
      m_inputs.push_back(create_subscription<NeuralBatch>(
          Topic(id), rclcpp::SensorDataQoS(),
          [this, id](const NeuralBatch& b)
          {
            if (!Ingest(m_map, m_model, b, id, now().nanoseconds()))
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                   "Rejected stale or invalid neural cone batch from %s",
                                   id.c_str());
          }));
    const auto world = create_publisher<NeuralBatch>(Topic("world"), 2);
    // Use the HUD map cadence. Only a fresh camera message can add support.
    m_timer = create_wall_timer(
        100ms,
        [this, world]
        {
          const auto start = Clock::now();
          NeuralBatch b;
          b.header.frame_id = TRAIN::BASE_FRAME;
          b.header.stamp = now();
          b.model_id = m_model.Id();
          for (const auto& fix : m_map.At(rclcpp::Time(b.header.stamp).nanoseconds()))
          {
            // Four logit units clear the hardest mined training negatives.
            // The operating point is specific to the v1 weights.
            if (auto score = m_model.Score(fix.views); score && *score >= 4.f)
              Append(b, fix, *score);
          }
          b.processing_s = std::chrono::duration<double>(Clock::now() - start).count();
          world->publish(b);
        });
  }
  const NeuralModel m_model;
  CONES::Map m_map;
  rclcpp::Subscription<LOCALIZATION::DeskMap>::SharedPtr m_desks;
  std::vector<rclcpp::Subscription<NeuralBatch>::SharedPtr> m_inputs;
  rclcpp::TimerBase::SharedPtr m_timer;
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
