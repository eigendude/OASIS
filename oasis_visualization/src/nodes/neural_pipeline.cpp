/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "neural_pipeline.hpp"

#include "ros/cone_world.hpp"
#include "train/messages.hpp"
#include "train/registration.hpp"

#include <fstream>
#include <sstream>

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
std::string Topic(const std::string& name)
{
  return "/oasis/" + name + "/neural_cones";
}

NeuralModel Load(rclcpp::Node& node, const std::string& encoder)
{
  const auto share = ament_index_cpp::get_package_share_path("oasis_visualization");
  const auto path = encoder.empty() ? (share / "models/cones/cones.txt").string() : encoder;
  std::ifstream file(path);
  auto net = NeuralModel::Load(file);
  if (!net)
    throw std::runtime_error("Invalid cone model " + path);
  RCLCPP_INFO(node.get_logger(), "Cone model %s", net->Id().c_str());
  return *net;
}
Correspondence LoadHead(const std::string& weights)
{
  const auto share = ament_index_cpp::get_package_share_path("oasis_visualization");
  std::ifstream in(weights.empty() ? (share / "models/cones/match.txt").string() : weights);
  auto head = Correspondence::Load(in);
  if (!head)
    throw std::runtime_error("Invalid correspondence weights");
  return *head;
}

// File-byte compatibility token for a local cache. Deployment records
// retain SHA-256 separately. Never reuse a changed survey or set of desks.
std::string Revision(const std::string& path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in)
    throw std::runtime_error("Missing calibration");
  uint64_t key = 14695981039346656037ULL;
  for (char c; in.get(c);)
    key = (key ^ static_cast<unsigned char>(c)) * 1099511628211ULL;
  return std::to_string(key);
}
} // namespace


struct NeuralPipeline::Impl
{
  Impl(rclcpp::Node& node,
       const std::string& id,
       const std::string& path,
       const std::string& state,
       const std::string& encoder,
       const std::string& head,
       const std::string& revision)
    : m_node(node), m_model(Load(node, encoder)), m_head(LoadHead(head)), m_state(state)
  {
    m_calibration = Revision(path) + "-" + revision;
    if (const auto room = std::getenv("OASIS_LANDMARKS"); room && *room)
      m_calibration += "-" + Revision(room);
    m_id = m_model.Id() + "-" + m_head.Id();
    RCLCPP_INFO(m_node.get_logger(), "World %s calibration %s", m_id.c_str(),
                m_calibration.c_str());

    if (id == "desk")
      ConnectWorld();
    output = node.create_publisher<NeuralBatch>(Topic(id), rclcpp::SensorDataQoS().keep_last(1));
    evidence = node.create_publisher<CameraMessage>("/oasis/" + id + "/cone_frame_v2",
                                                    rclcpp::SensorDataQoS().keep_last(1));
  }
  void Measure(const cv::Mat& image, const Exposure& s, std::span<const cv::Affine3d> desks)
  {
    if (!s.independent)
      return;
    const auto start = Clock::now();
    CameraMessage frame;
    frame.camera = s.camera;
    frame.unsettled = s.unsettled;
    frame.generation_ns = s.generation;
    frame.revision_ns = s.revision;
    frame.optical_frame = s.frame;
    frame.calibration = m_calibration;
    frame.camera_in_t0 = LOCALIZATION::Message({s.pose, s.covariance});
    std::copy_n(s.k.val, 9, frame.k.begin());
    // Sparse whole-grid illumination sample, no second decode
    cv::Vec3d mean{};
    int samples = 0;
    for (int y = 0; y < image.rows; y += 32)
      for (int x = 0; x < image.cols; x += 32)
      {
        mean += cv::Vec3d(image.at<cv::Vec3b>(y, x));
        ++samples;
      }
    for (int i = 0; i < 3; ++i)
      frame.mean_bgr[i] = mean[i] / samples;
    auto& b = frame.proposals;
    b.header.frame_id = TRAIN::BASE_FRAME;
    b.header.stamp = rclcpp::Time(s.ns);
    b.model_id = m_model.Id();
    for (const auto& v : m_model.Propose(image, s, desks))
      if (const auto fix = Locate({v}))
        Append(b, *fix, v.score);
    b.processing_s = std::chrono::duration<double>(Clock::now() - start).count();
    if (output->get_subscription_count())
      output->publish(b);
    evidence->publish(frame);
  }
  void SetDesks(const std::array<cv::Affine3d, 3>& desks)
  {
    std::ostringstream key;
    key.precision(17);
    for (const auto& desk : desks)
      for (double x : desk.matrix.val)
        key << x << " ";
    if (!m_mounts.empty() && key.str() != m_mounts)
      m_map = {};
    m_mounts = key.str();
  }
  rclcpp::Node& m_node;
  rclcpp::Publisher<NeuralBatch>::SharedPtr output;
  rclcpp::Publisher<CameraMessage>::SharedPtr evidence;
  void ConnectWorld()
  {
    for (const std::string id : EYES)
      m_inputs.push_back(m_node.create_subscription<CameraMessage>(
          "/oasis/" + id + "/cone_frame_v2", rclcpp::SensorDataQoS(),
          [this, id](const CameraMessage& m)
          {
            if (m_mounts.empty())
              return;
            if (!m_restored)
            {
              m_restored = true;
              if (!m_state.empty())
              {
                try
                {
                  if (Restore(m_map, m_state, m_id, m_calibration + m_mounts,
                              m_node.now().nanoseconds()))
                    RCLCPP_INFO(m_node.get_logger(), "Revalidating cone checkpoint");
                }
                catch (const std::exception& e)
                {
                  RCLCPP_WARN(m_node.get_logger(), "Ignoring checkpoint: %s", e.what());
                }
              }
            }
            if (Ingest(m_map, m_model, m, id, m_calibration, m_node.now().nanoseconds()))
              m_lastFrame = rclcpp::Time(m.proposals.header.stamp).nanoseconds();
            else
              RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                                   "Invalid cone frame from %s", id.c_str());
          }));
    const auto world = m_node.create_publisher<WorldMessage>("/oasis/world/cones_v2", 2);
    const auto legacy = m_node.create_publisher<NeuralBatch>(Topic("world"), 2);
    m_timer = m_node.create_wall_timer(
        100ms,
        [this, world, legacy]
        {
          if (m_mounts.empty())
            return;
          const auto start = Clock::now();
          const auto stamp = m_node.now().nanoseconds();
          m_map.Advance(stamp, m_model, &m_head);
          auto msg = Publish(m_map, stamp, m_id, m_calibration + m_mounts);
          msg.processing_s = std::chrono::duration<double>(Clock::now() - start).count();
          // A live timer without accepted frames must not mask fallback.
          if (stamp >= m_lastFrame && stamp - m_lastFrame < 1200000000 && m_lastFrame)
            world->publish(msg);
          if (legacy->get_subscription_count())
          {
            NeuralBatch b;
            b.header = msg.header;
            b.model_id = m_model.Id();
            b.processing_s = msg.processing_s;
            for (auto& l : m_map.Landmarks())
              if (l.history.votes >= 2 && l.history.state != WORLD::State::Removed &&
                  std::all_of(l.fix.views.begin(), l.fix.views.end(),
                              [&](const auto& v) { return stamp - v.source.ns <= 1200000000; }))
                if (auto score = m_model.Score(l.fix.views); score && *score >= 4)
                  Append(b, l.fix, *score);
            legacy->publish(b);
          }
          // Bounded low-rate atomic checkpoint, never a hit or a pose source
          if (m_restored && m_lastFrame && stamp - m_lastFrame < 1200000000 && !m_state.empty() &&
              start - m_saved >= 5s)
          {
            m_saved = start;
            try
            {
              Checkpoint(m_state, msg);
            }
            catch (const std::exception& e)
            {
              RCLCPP_WARN(m_node.get_logger(), "Checkpoint: %s", e.what());
            }
          }
        });
  }
  const NeuralModel m_model;
  const Correspondence m_head;
  std::string m_id, m_state, m_mounts, m_calibration;
  bool m_restored{};
  Clock::time_point m_saved;
  int64_t m_lastFrame{};
  World m_map;
  std::vector<rclcpp::Subscription<CameraMessage>::SharedPtr> m_inputs;
  rclcpp::TimerBase::SharedPtr m_timer;
};
NeuralPipeline::NeuralPipeline(rclcpp::Node& node,
                               const std::string& id,
                               const std::string& survey,
                               const std::string& statePath,
                               const std::string& encoder,
                               const std::string& head,
                               const std::string& revision)
  : m_impl(std::make_unique<Impl>(node, id, survey, statePath, encoder, head, revision))
{
}
NeuralPipeline::~NeuralPipeline() = default;
void NeuralPipeline::SetDesks(const std::array<cv::Affine3d, 3>& desks)
{
  m_impl->SetDesks(desks);
}
void NeuralPipeline::Measure(const cv::Mat& image,
                             const Exposure& s,
                             std::span<const cv::Affine3d> desks)
{
  m_impl->Measure(image, s, desks);
}
} // namespace oasis_visualization
