/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "native_feed.hpp"
#ifdef OASIS_BOUNDED_SHADOW
#include "native_shadow.hpp"
#endif
#include "optical_input.hpp"
#include "ros/room_cameras.hpp"
#include "train/live_motion.hpp"
#include "train/optical_trace.hpp"
#include "train/satellite.hpp"
#include "train/smoother.hpp"
#include "train/station_track.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#if defined(__GLIBC__)
#include <malloc.h>
#endif

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <oasis_msgs/msg/power_meter_v3.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace oasis_visualization
{
using namespace OASIS::TRAIN;
using namespace std::chrono_literals;

class TrainTracker final : public rclcpp::Node
{
  using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;
  using History = std::deque<Camera::ConstSharedPtr>;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
  using Imu = sensor_msgs::msg::Imu;
  using TF = tf2_msgs::msg::TFMessage;

public:
  explicit TrainTracker(const rclcpp::NodeOptions& options)
    : Node("train_tracker", options),
      m_identity(SceneIdentity(SurveyPath())),
      m_scene(SurveyPath()),
      m_map(StaticScene(m_scene)),
      m_registration(declare_parameter<std::vector<double>>(
          "hallway_registration", std::vector<double>{}, Startup())),
      m_mode(declare_parameter<std::string>("optical_estimator", "2i2", Startup())),
      m_promoted(m_mode == "2i2"),
      m_motion(LoadMotion()),
      m_filter(m_scene.Length(), m_registration, m_motion, m_promoted, m_promoted),
      m_exact(m_scene.Length(), m_registration, m_motion, m_promoted, m_promoted)
  {
    if (m_identity != SceneIdentity(SurveyPath()))
      throw std::runtime_error("Scene changed during tracker startup");
    const auto qos = rclcpp::SensorDataQoS();
#ifdef OASIS_BOUNDED_SHADOW
    const auto sources = declare_parameter<std::vector<std::string>>(
        "native_shadow_sources", std::vector<std::string>{}, Startup());
    if (!sources.empty())
      m_native = std::make_unique<NativeShadow>(
          *this, m_filter, sources,
          declare_parameter<std::string>("native_shadow_survey", "", Startup()));
#endif
    if (m_promoted)
      m_feed = std::make_unique<NativeFeed>(
          *this, m_filter,
          [this](const OpticalEvent& e, bool primary, int64_t support)
          {
            const auto nowNs = now().nanoseconds();
            if (nowNs < m_epoch)
              return false;
            CheckClock(nowNs);
            if (e.source == 16 && !m_inputs[4]->Registered(e, support, nowNs))
            {
              if (!e.provisional)
                Withdraw(16, e.ns, "native-registration");
              return false;
            }
            const bool used = Incorporate(e, nowNs, m_trace->get_subscription_count() > 0);
            if (used && primary && !e.provisional && (e.source == 2 || e.source == 8))
              m_inputs[std::countr_zero(e.source)]->Covered(e.ns);
            return used;
          },
          [this](uint8_t source, int64_t from, const char* reason)
          { Withdraw(source, from, reason); });
    m_motionStatus = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/motion", 5);
    if (m_motion)
    {
      m_scan = create_subscription<Scan>("/oasis/rail_scan", qos,
                                         [this](const Scan& m)
                                         {
                                           const auto receipt = now().nanoseconds();
                                           CheckClock(receipt);
                                           m_motion->Scan(m.data, receipt);
                                         });
      for (int i = 0; i < 2; ++i)
        m_power[i] = create_subscription<Power>(
            "/oasis/power_meter_" + std::to_string(i) + "/v3/unfiltered", qos,
            [this, i](const Power& m)
            {
              const auto receipt = now().nanoseconds();
              CheckClock(receipt);
              if (m.header.stamp.sec >= 0 && m.header.stamp.nanosec < 1000000000)
                m_motion->Meter(i, rclcpp::Time(m.header.stamp).nanoseconds(), receipt, m.power,
                                m.contract == Power::IRMS_Q16 && m.epoch_ns && m.words_present &&
                                    !m.filtered && m.status == Power::STATUS_OK && !m.overcurrent);
            });
    }
    const auto file = std::filesystem::path(SurveyPath()).parent_path() / "side.pgm";
    const auto side = cv::imread(file.string(), cv::IMREAD_GRAYSCALE);
    const auto rear = cv::imread((file.parent_path() / "end.pgm").string(), cv::IMREAD_GRAYSCALE);
    if (rear.size() != cv::Size(15, 39))
      throw std::runtime_error("Missing Falcon end markings");
    if (side.size() != cv::Size(52, 26))
      throw std::runtime_error("Missing Station side panel");
    if (!m_promoted && m_mode != "legacy")
      throw std::invalid_argument("Expected optical_estimator legacy or 2i2");
    const auto reference = m_promoted ? (file.parent_path() / "registered.yml.gz").string() : "";
    const auto fileName =
        declare_parameter<std::string>("optical_background", reference, Startup());
    const auto legacy = declare_parameter<bool>("compare_legacy", false, Startup());
    const auto shadow = declare_parameter<std::string>("shadow_background", "", Startup());
    const auto fast = declare_parameter<bool>("shadow_falcon", false, Startup());
    m_partialPanels = declare_parameter<bool>("shadow_partial_panels", false, Startup());
    if (m_promoted ? (!shadow.empty() || fast || m_partialPanels)
                   : (legacy || !fileName.empty() || ((fast || m_partialPanels) && shadow.empty())))
      throw std::invalid_argument("Conflicting optical estimator and comparison options");
    const auto lag = declare_parameter<int>("optical_lag_ms", m_promoted ? 250 : 0, Startup());
    if (lag != 0 && lag != 100 && lag != 250 && lag != 500 && lag != 1000)
      throw std::invalid_argument("Unsupported optical lag");
    m_lag = lag * 1000000LL;
    std::unique_ptr<MetricSurvey> background;
    if (m_promoted || !shadow.empty())
    {
      try
      {
        background = MetricSurvey::Load(m_scene, m_promoted ? fileName : shadow);
      }
      catch (const std::exception& ex)
      {
        RCLCPP_ERROR(get_logger(), "Changed depth unavailable, RGB only: %s", ex.what());
      }
#if defined(__GLIBC__)
      // The FileStorage parser leaves hundreds of MiB of free pages in
      // the container heap. Return them once before starting the workers.
      malloc_trim(0);
#endif
    }
    if (legacy || !shadow.empty())
    {
      ResetComparator();
      m_shadowTrace = create_publisher<std_msgs::msg::String>(
          "/oasis/boxcar/optical/shadow_evidence", rclcpp::QoS(64).best_effort());
      m_compare = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/shadow", 5);
    }
    RCLCPP_INFO(get_logger(),
                "Optical estimator=%s background=%d guarded=%d partial=%d lag=%d ms compare=%d",
                m_mode.c_str(), bool(background), m_promoted || fast, m_promoted || m_partialPanels,
                static_cast<int>(lag), bool(m_shadow));
    if (m_lag)
      m_delayed = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/lagged", 5);
    for (size_t i = 0; i < m_inputs.size(); i++)
      m_inputs[i] = std::make_unique<OpticalInput>(*this, m_scene, 1 << i, i == 2 ? rear : side,
                                                   i == 3 ? std::move(background) : nullptr,
                                                   m_promoted || fast, m_promoted, bool(m_shadow));
    m_diagnostics = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/evidence", 30);
    m_trace = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/v3",
                                                      rclcpp::QoS(64).best_effort());
    m_status = create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/status", 5);
    m_observations = create_publisher<Estimate>("/oasis/boxcar/observation", 10);
    m_collect = create_wall_timer(5ms, [this] { Collect(); });
    m_camera =
        create_subscription<Camera>("/oasis/falcon/pose", qos, [this](Camera::ConstSharedPtr c)
                                    { ObserveCamera(m_cameras, c); });
    m_hallway = create_subscription<Camera>("/oasis/hallway/optical_pose", qos,
                                            [this](Camera::ConstSharedPtr c)
                                            { ObserveCamera(m_hallwayHistory, c); });
    m_deskCar = create_publisher<Camera>("/oasis/desk/boxcar_pose", 5);
    auto inputCamera = [this, qos](const std::string& topic, size_t input)
    {
      return create_subscription<Camera>(
          topic, input == 0 ? rclcpp::QoS(5).reliable() : rclcpp::QoS(qos),
          [this, input](Camera::ConstSharedPtr c)
          {
            CheckClock(now().nanoseconds());
            if (c->header.frame_id != BASE_FRAME || !ValidCamera(*c))
            {
              if (input == 4)
                RejectPose(input, c->header);
              return;
            }
            m_inputs[input]->Pose(c, m_registrations[input] &&
                                         m_registrations[input]->get_publisher_count());
            if (input == 4 && m_deskCar->get_subscription_count())
              DeskCar(c->header);
          });
    };
    if (m_promoted)
      for (size_t i : {2, 4})
      {
        const std::string topic =
            i == 2 ? "/oasis/falcon/registration" : "/oasis/desk/registration";
        m_registrations[i] = create_subscription<std_msgs::msg::String>(
            topic, 5,
            [this, i](const std_msgs::msg::String& message)
            {
              const auto receipt = now().nanoseconds();
              CheckClock(receipt);
              const auto fix = m_inputs[i]->Registration(message.data, receipt);
              if (fix && (!RegistrationGate::Independent(*fix) || fix->moving || fix->reset))
                Withdraw(1 << i, fix->exposure, "registration");
            });
      }
    m_station = inputCamera("/oasis/station/mount_pose", 0);
    const auto binding = declare_parameter<std::string>("station_binding", "", Startup());
    if (!binding.empty())
    {
      auto b = LoadStationBinding(binding);
      if (!m_promoted || b.stock != get_parameter("rolling_stock").as_string())
        throw std::invalid_argument("Station stock mismatch");
      m_stationTrack = StationTrack(std::move(b), m_scene.trackRevision);
    }
    m_room.StationInputs([this](const auto& bytes, const auto& info, int64_t wall, int64_t map)
                         { StationContact(bytes, info, wall, map); },
                         [this](const OASIS::ROOM::State& c)
                         {
                           using namespace OASIS::ROOM;
                           const auto ns = Ns(c.header.stamp);
                           m_stationTrack.Camera(m_filter, Ns(c.map_revision), Ns(c.generation), ns,
                                                 c.status == OASIS::ROOM::State::UNAVAILABLE);
                           if (c.status != OASIS::ROOM::State::MOUNT || Ns(c.observation) != ns)
                             return;
                           // Same measured pose on the reliable room channel. Pose() uses
                           // emplace by exposure so either delivery can wake the existing job.
                           auto pose = std::make_shared<Camera>();
                           pose->header = c.header;
                           pose->pose = c.pose;
                           if (ValidCamera(*pose))
                             m_inputs[0]->Pose(pose, false);
                         },
                         [this] { m_stationTrack.Reset(m_filter); });
    m_desk = inputCamera("/oasis/desk/pose", 4);
    m_satelliteStatus =
        create_publisher<std_msgs::msg::String>("/oasis/boxcar/optical/satellite", qos);
    m_satelliteInput = create_subscription<std_msgs::msg::String>(
        "/vision/optical/satellite", qos,
        [this](const std_msgs::msg::String& message)
        {
          const auto receipt = now().nanoseconds();
          CheckClock(receipt);
          const auto sample = ReadSatellite(message.data, m_geometry, receipt);
          if (!sample || !m_satellite.Add(*sample))
            return;
          if (m_satelliteStatus->get_subscription_count())
          {
            const auto& event = sample->event;
            auto view = m_filter.At(event.ns);
            std::optional<double> shift;
            if (view)
              shift = m_satellite.Apply(m_filter, m_scene.Length(), event.ns, *view);
            std::ostringstream row;
            row << std::setprecision(17) << event.ns << ' ' << receipt << ' ' << event.count << ' '
                << (shift  ? "used"
                    : view ? "held"
                           : "no-track")
                << ' ' << shift.value_or(0.);
            TraceState(row, view);
            std_msgs::msg::String status;
            status.data = row.str();
            m_satelliteStatus->publish(status);
          }
        });
    m_service = SceneService("/oasis/scene_at", false);
    if (m_lag)
      m_historical = SceneService("/oasis/scene_at_lagged", true);
    m_world = create_publisher<PoseStamped>("/oasis/boxcar/pose", 3);
    m_distribution = create_publisher<Camera>("/oasis/boxcar/pose_with_covariance", 3);
    m_evidence = create_publisher<std_msgs::msg::String>("/oasis/boxcar/state_evidence", 3);
    m_local = create_publisher<Camera>("/oasis/boxcar/j1/pose", 3);
    m_imu = create_publisher<Imu>("/oasis/boxcar/ahrs/imu", 3);
    m_velocity = create_publisher<Twist>("/oasis/boxcar/ahrs/forward_twist", 3);
    m_track = create_publisher<Estimate>("/oasis/boxcar/track", 3);
    m_tf = create_publisher<TF>("/tf", 10);
    m_static = create_publisher<TF>("/tf_static", rclcpp::QoS(1).transient_local().reliable());
    TF fixed;
    auto& j1 = fixed.transforms.emplace_back();
    j1.header = m_map.header;
    j1.header.stamp = now();
    j1.child_frame_id = "J1";
    j1.transform.translation.x = m_map.j1.pose.position.x;
    j1.transform.translation.y = m_map.j1.pose.position.y;
    j1.transform.translation.z = m_map.j1.pose.position.z;
    j1.transform.rotation = m_map.j1.pose.orientation;
    m_static->publish(fixed);
    // Send the 79 joint distributions once, including to late subscribers
    m_survey = create_publisher<Survey>("/oasis/track/survey",
                                        rclcpp::QoS(1).transient_local().reliable());
    auto survey = RailSurvey(m_scene);
    survey.header.stamp = j1.header.stamp;
    m_survey->publish(survey);
    m_clock = create_wall_timer(33ms, [this] { Publish(); });
  }

private:
  static rcl_interfaces::msg::ParameterDescriptor Startup()
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return descriptor;
  }

  std::shared_ptr<LiveMotion> LoadMotion()
  {
    const auto stock = declare_parameter<std::string>("rolling_stock", "unspecified", Startup());
    const auto path = declare_parameter<std::string>(
        "response_model",
        (std::filesystem::path(SurveyPath()).parent_path() / "motor01.json").string(), Startup());
    if (!m_promoted || stock != "motor01-yellow-dual")
      return {};
    try
    {
      return std::make_shared<LiveMotion>(path, m_scene.Length());
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(get_logger(), "Optical-only prediction: %s", e.what());
      return {};
    }
  }

  void ResetComparator()
  {
    m_shadow.emplace(m_scene.Length(), m_registration, nullptr, !m_promoted, m_partialPanels);
  }

  rclcpp::Service<Query>::SharedPtr SceneService(const char* name, bool historical)
  {
    return create_service<Query>(name,
                                 [this, historical](const std::shared_ptr<Query::Request> request,
                                                    std::shared_ptr<Query::Response> reply)
                                 {
                                   CheckClock(now().nanoseconds());
                                   *reply = m_map;
                                   reply->header.stamp = request->exposure.stamp;
                                   const rclcpp::Time stamp(reply->header.stamp);
                                   if (historical)
                                   {
                                     const auto it = m_snapshots.find(stamp.nanoseconds());
                                     if (it != m_snapshots.end())
                                       SetCar(*reply, m_scene, it->second);
                                   }
                                   else if (auto estimate = m_filter.At(stamp.nanoseconds()))
                                   {
                                     // Only modify the requested scene copy. The primary observation,
                                     // causal track and saved lagged estimates remain independent.
                                     m_satellite.Apply(m_filter, m_scene.Length(),
                                                       stamp.nanoseconds(), *estimate);
                                     SetCar(*reply, m_scene, *estimate);
                                   }
                                   m_room.Apply(*reply);
                                 });
  }

  // Send the causal T0 pose while the Desk image is still buffered.
  // Later corrections may improve the ordinary scene reply.
  void DeskCar(const std_msgs::msg::Header& exposure)
  {
    const auto state = m_filter.At(rclcpp::Time(exposure.stamp).nanoseconds());
    if (!state)
      return;
    Camera car;
    car.header = exposure;
    car.pose = BodyPose(m_scene, *state, true);
    m_deskCar->publish(car);
  }

  bool Fresh(const std_msgs::msg::Header& header)
  {
    const double age = now().seconds() - rclcpp::Time(header.stamp).seconds();
    return age >= -.05 && age <= 3.;
  }

  bool ValidCamera(const Camera& c)
  {
    const auto& q = c.pose.pose.orientation;
    const double n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    return Fresh(c.header) && std::isfinite(n) && std::abs(n - 1) <= .001 &&
           cv::checkRange(Transform(c.pose).matrix) &&
           ValidCovariance(cv::Matx<double, 6, 6>(c.pose.covariance.data()));
  }
  void RejectPose(size_t input, const std_msgs::msg::Header& header)
  {
    if (!Fresh(header))
      return;
    const auto ns = rclcpp::Time(header.stamp).nanoseconds();
    m_inputs[input]->InvalidPose(ns);
    Withdraw(1 << input, ns, "invalid-pose");
  }
  void ObserveCamera(History& history, const Camera::ConstSharedPtr& c)
  {
    CheckClock(now().nanoseconds());
    if (c->header.frame_id != BASE_FRAME || !ValidCamera(*c))
    {
      if (&history == &m_cameras)
        RejectPose(2, c->header);
      return;
    }
    const auto stamp = rclcpp::Time(c->header.stamp);
    auto it =
        std::lower_bound(history.begin(), history.end(), stamp, [](const auto& a, const auto& t)
                         { return rclcpp::Time(a->header.stamp) < t; });
    if (it != history.end() && rclcpp::Time((*it)->header.stamp) == stamp)
      return;
    history.insert(it, c);
    if (&history == &m_cameras)
      m_inputs[2]->Pose(c, m_registrations[2] && m_registrations[2]->get_publisher_count());
    else
    {
      m_inputs[1]->Pose(c);
      m_inputs[3]->Pose(c);
    }
    // Retain eight seconds at the maximum supported 30 Hz camera rate
    while (history.size() > 256 ||
           stamp.seconds() - rclcpp::Time(history.front()->header.stamp).seconds() > 8)
      history.pop_front();
  }

  void Trace(const std::string& text)
  {
    std_msgs::msg::String row;
    row.data =
        std::to_string(++m_sequence) + " " + std::to_string(now().nanoseconds()) + " " + text;
    m_trace->publish(row);
  }
  void Compare(const OpticalEvent& e, int64_t current)
  {
    const auto rewind = std::max<int64_t>(0, m_shadow->Latest() - e.ns);
    const bool revise = m_shadow->Find(e.ns, e.source) != nullptr;
    const auto admitted = current - e.ns <= 3000000000LL && m_shadow->Insert(e);
    if (!m_shadowTrace->get_subscription_count())
      return;
    const auto* result = admitted ? m_shadow->Find(e.ns, e.source) : nullptr;
    std::ostringstream out;
    out << std::setprecision(17) << "oasis.optical.shadow/1 " << ++m_shadowSequence << ' '
        << now().nanoseconds() << ' ' << (result ? result->robustWeight : 0.) << ' '
        << TraceEvent(e,
                      admitted ? (e.provisional ? "provisional"
                                  : revise      ? "replace"
                                                : "insert")
                               : "excluded",
                      rewind, result);
    std_msgs::msg::String msg;
    msg.data = out.str();
    m_shadowTrace->publish(msg);
  }
  static int64_t SteadyNs()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  void StationContact(const std::string& raw,
                      const rclcpp::MessageInfo& info,
                      int64_t wall,
                      int64_t map)
  {
    if (!m_stationTrack.Bound())
      return;
    const auto rx = SteadyNs();
    CheckClock(wall);
    std::ostringstream writer;
    writer << std::hex << std::setfill('0');
    for (auto byte : info.get_rmw_message_info().publisher_gid.data)
      writer << std::setw(2) << int(byte);
    const auto reason = m_stationTrack.Contact(m_filter, raw, writer.str(), wall, SteadyNs(), map);
    const auto applied = SteadyNs();
    const auto t = m_stationTrack.Exposure();
    // Immediate causal query. Exact observations and the lagged history
    // stay independent. The 33 ms public publisher retains its cadence.
    const auto current = m_filter.At(wall);
    const auto consumed = SteadyNs();
    if (m_trace->get_subscription_count())
    {
      std::ostringstream trace;
      trace << "station " << t << ' ' << m_stationTrack.Version() << ' ' << reason << ' ' << rx
            << ' ' << applied << ' ' << consumed;
      TraceState(trace, current);
      Trace(trace.str());
    }
  }

  void CheckClock(int64_t current)
  {
    if (current < m_epoch)
    {
      m_stationTrack.Reset(m_filter);
      if (m_motion)
        m_motion->Clear();
      m_filter = OpticalHistory(m_scene.Length(), m_registration, m_motion, m_promoted, m_promoted);
      m_exact = m_filter;
      if (m_feed)
        m_feed->Reset(m_filter);
#ifdef OASIS_BOUNDED_SHADOW
      if (m_native)
        m_native->Reset(m_filter);
#endif
      m_previews.clear();
      m_snapshots.clear();
      m_satellite = {};
      if (m_shadow)
        ResetComparator();
      m_published = 0;
      if (m_trace->get_subscription_count())
        Trace("clock-reset");
      m_room.Reset();
      m_cameras.clear();
      m_hallwayHistory.clear();
      for (auto& input : m_inputs)
        input->Clear();
    }
    m_epoch = current;
    if (m_stationTrack.Bound())
      m_stationTrack.Advance(m_filter, current, SteadyNs());
    // Do not let an unresolved registration survive the 250 ms optical
    // freshness horizon. A delayed exact result can still enter history.
    while (!m_previews.empty() && current - m_previews.begin()->first > 250000000)
      RemovePreview(m_previews.begin(), "timeout");
  }

  using Previews = std::set<std::pair<int64_t, uint8_t>>;
  Previews::iterator RemovePreview(Previews::iterator it, const char* reason)
  {
    const auto [ns, source] = *it;
    if (m_feed)
      m_feed->Withdraw(source, ns, ns);
#ifdef OASIS_BOUNDED_SHADOW
    if (m_native)
      m_native->Retract(ns, source);
#endif
    if (m_filter.Retract(ns, source) && m_trace->get_subscription_count())
      Trace("retract " + std::to_string(ns) + " " + std::to_string(source) + " " + reason);
    return m_previews.erase(it);
  }

  void Withdraw(uint8_t source, int64_t from, const char* reason)
  {
    if (m_feed)
      m_feed->Withdraw(source, from, INT64_MAX);
    for (auto it = m_previews.lower_bound({from, 0}); it != m_previews.end();)
      if (it->second == source)
        it = RemovePreview(it, reason);
      else
        ++it;
  }

  void Collect()
  {
    const auto current = now().nanoseconds();
    CheckClock(current);
    const bool tracing = m_trace->get_subscription_count() > 0;
    for (auto& input : m_inputs)
      for (const auto& row : input->Diagnostics(tracing))
        if (tracing)
          Trace(row);
    for (auto& input : m_inputs)
      for (const auto& measurement : input->Drain())
      {
        const auto& e = measurement.primary;
        if (e.source == 1)
        {
          const auto c = m_room.StationAt(e.ns);
          if (OASIS::ROOM::Ns(c.header.stamp) == e.ns && c.status != OASIS::ROOM::State::MOUNT)
          {
            if (tracing)
              Trace("station-withheld " + std::to_string(e.ns));
            continue;
          }
        }
        if (m_shadow && (!e.provisional || !m_promoted))
          Compare(measurement.alternate ? *measurement.alternate : e, current);
        if (e.provisional && !m_promoted)
          continue;
        if (m_feed && current - e.ns <= (e.provisional ? 250000000 : 3000000000LL))
          m_feed->Legacy(e);
        Incorporate(e, current, tracing);
      }
  }

  // Both transports share one key, one association and one exact ledger.
  bool Incorporate(const OpticalEvent& e, int64_t current, bool tracing)
  {
    const auto rewind = std::max<int64_t>(0, m_filter.Latest() - e.ns);
    const bool stale = current - e.ns > (e.provisional ? 250000000 : 3000000000LL);
    const bool revision = m_filter.Find(e.ns, e.source) != nullptr;
    const bool inserted = !stale && m_filter.Insert(e);
    if (inserted && e.source == 1 && !e.provisional)
      m_stationTrack.Exact(e.ns);
#ifdef OASIS_BOUNDED_SHADOW
    if (inserted && m_native)
      m_native->Legacy(e);
#endif
    const auto* result = inserted ? m_filter.Find(e.ns, e.source) : nullptr;
    if (tracing)
      Trace(TraceEvent(e,
                       stale                           ? "late"
                       : inserted && e.provisional     ? "provisional"
                       : inserted && revision          ? "replace"
                       : inserted                      ? "insert"
                       : m_filter.Find(e.ns, e.source) ? "duplicate"
                                                       : "invalid-or-cut",
                       rewind, result));
    if (!result)
    {
      if (!e.provisional)
      {
        const auto preview = m_previews.find({e.ns, e.source});
        if (preview != m_previews.end())
          RemovePreview(preview, "invalid");
      }
      return false;
    }
    if (e.provisional)
    {
      m_previews.emplace(e.ns, e.source);
      return true;
    }
    m_previews.erase({e.ns, e.source});
    // An earlier preview could resolve a rival or anchor a fragment.
    // Associate irreversible outputs in an independent exact-only log.
    if (!m_exact.Insert(e) || !(result = m_exact.Find(e.ns, e.source)))
      return true;
    // A direct observation cannot be retracted. Only exact registrations
    // can publish here, even when a preview updated the causal history.
    if (result->selected >= 0 && result->selected < e.count)
    {
      const auto& p = e.peaks[result->selected];
      Estimate obs;
      obs.header.frame_id = "track";
      obs.header.stamp = rclcpp::Time(e.ns);
      obs.position_m = std::fmod(p.s + m_scene.Length(), m_scene.Length());
      obs.velocity_mps = result->flowStart ? e.speed : 0;
      obs.cameras = e.source;
      obs.covariance = {result->measurementVariance, 0, 0,
                        result->flowStart ? e.speedScale * e.speedScale : -1.};
      m_observations->publish(obs);
    }
    // The original evidence format has no replacement flag. Reserve it
    // for final registrations and carry both revisions on v3.
    if (m_diagnostics->get_subscription_count())
    {
      std::ostringstream out;
      out.precision(15);
      out << e.ns << ' ' << int(e.source) << ' ' << e.receipt << ' ' << e.decoded << ' ' << e.done
          << ' ' << now().nanoseconds() << ' ' << e.count;
      for (auto& p : e.peaks)
        out << ' ' << p.s << ' ' << p.scale << ' ' << p.score << ' ' << p.shared << ' '
            << p.support;
      out << ' ' << e.from << ' ' << e.speed << ' ' << e.speedScale << ' ' << e.support << ' '
          << result->selected << ' ' << result->residual << ' ' << result->variance << ' '
          << result->depthNs << ' ' << result->occupancy << ' ' << result->flowStart << ' '
          << result->winding << ' ' << result->reason << ' ' << e.ready << ' ' << e.backlog << ' '
          << result->adjustment << ' ' << result->sensitivity;
      std_msgs::msg::String row;
      row.data = out.str();
      m_diagnostics->publish(row);
    }
    return true;
  }
  // Timer callbacks and Collect use the same mutually exclusive group.
  // Each record is a snapshot. No delayed result feeds control or TF.
  void Product(const rclcpp::Publisher<std_msgs::msg::String>::SharedPtr& publisher,
               int64_t deadline,
               int64_t lag)
  {
    const char* reason{};
    const bool comparator = publisher == m_compare;
    auto k =
        OpticalSmoother::At(comparator ? *m_shadow : m_filter, deadline - lag, deadline, &reason);
    if (!comparator)
    {
      // Retain only issued snapshots for the three-second replay window.
      // A later exact replacement must never rewrite a historical deadline.
      const auto ns = deadline - lag;
      m_snapshots.erase(m_snapshots.begin(), m_snapshots.lower_bound(ns - 3000000000LL));
      if (k)
      {
        auto state = k->smoothed;
        state.views = k->sources;
        state.cov(0, 0) += k->envelope * k->envelope;
        m_snapshots.emplace(ns, state);
      }
    }
    std::ostringstream out;
    out << std::setprecision(17) << "oasis.optical.estimate/1 "
        << (comparator   ? "shadow"
            : m_promoted ? "2i2"
                         : "baseline")
        << ' ' << deadline - lag << ' ' << deadline << ' ' << now().nanoseconds() << ' ' << bool(k)
        << ' ' << reason;
    if (k)
    {
      const auto& x = k->smoothed;
      out << ' ' << k->segment << ' ' << x.observedNs << ' ' << k->through << ' ' << int(k->sources)
          << ' ' << x.mean[0] << ' ' << x.mean[1];
      for (double v : x.cov.val)
        out << ' ' << v;
      out << ' ' << k->shared << ' ' << k->envelope;
    }
    std_msgs::msg::String msg;
    msg.data = out.str();
    publisher->publish(msg);
  }
  void Publish()
  {
    const auto stamp = now();
    const auto ns = stamp.nanoseconds();
    CheckClock(ns);
    if (ns <= m_published)
      return;
    m_published = ns;
    const char* decision{};
    const auto state = m_filter.At(ns, &decision);
    if (m_feed)
      m_feed->Query(ns);
#ifdef OASIS_BOUNDED_SHADOW
    if (m_native)
      m_native->Query(ns);
#endif
    if (m_trace->get_subscription_count())
    {
      std::ostringstream row;
      row << std::setprecision(17) << "query " << ns << ' ' << decision;
      TraceState(row, state);
      Trace(row.str());
    }
    std_msgs::msg::String status;
    std::ostringstream out;
    out << ns << ' '
        << (state ? (ns - state->observedNs <= 100000000 ? "recent" : "predicted") : "lost") << ' '
        << (state ? state->observedNs : 0) << ' ' << (state ? int(state->views) : 0);
    status.data = out.str();
    m_status->publish(status);
    if (m_motionStatus->get_subscription_count())
    {
      std::ostringstream support;
      support << ns << ' ' << (m_motion ? m_motion->Configuration() : "optical-only") << ' '
              << (m_motion ? m_motion->ScanTime() : 0) << ' '
              << (m_motion ? m_motion->MeterTime() : 0) << ' '
              << (m_motion ? m_motion->Mode(ns) : -1) << ' ' << (state ? state->observedNs : 0);
      std_msgs::msg::String msg;
      msg.data = support.str();
      m_motionStatus->publish(msg);
    }
    if (m_compare)
      Product(m_compare, ns, 0);
    if (m_delayed)
      Product(m_delayed, ns, m_lag);
    if (!state)
      return;
    Query::Response output;
    output.header.stamp = stamp;
    output.header.frame_id = BASE_FRAME;
    SetCar(output, m_scene, *state);
    PoseStamped world;
    world.header = output.header;
    world.pose = output.boxcar.pose;
    Camera local;
    local.header = world.header;
    local.header.frame_id = "J1";
    local.pose = output.boxcar_j1;
    Imu imu;
    imu.header = world.header;
    // Kodi expects the sensor body name here. The quaternion is the
    // orientation of that body in T0, independent of local grade at J1.
    imu.header.frame_id = "base_link";
    imu.orientation = world.pose.orientation;
    for (size_t r = 0; r < 3; ++r)
      for (size_t c = 0; c < 3; ++c)
        imu.orientation_covariance[3 * r + c] = output.boxcar.covariance[6 * (r + 3) + c + 3];
    imu.angular_velocity_covariance[0] = -1;
    imu.linear_acceleration_covariance[0] = -1;
    Twist twist;
    twist.header = world.header;
    twist.header.frame_id = "base_link";
    twist.twist.twist.linear.x = state->mean[1];
    twist.twist.covariance[0] = state->cov(1, 1);
    for (int i = 1; i < 6; ++i)
      twist.twist.covariance[i * 7] = 1e6;
    TF tf;
    auto& body = tf.transforms.emplace_back();
    body.header = world.header;
    body.child_frame_id = "boxcar/base_link";
    body.transform.translation.x = world.pose.position.x;
    body.transform.translation.y = world.pose.position.y;
    body.transform.translation.z = world.pose.position.z;
    body.transform.rotation = world.pose.orientation;
    m_tf->publish(tf);
    m_world->publish(world);
    m_local->publish(local);
    m_imu->publish(imu);
    m_velocity->publish(twist);
    m_track->publish(output.track);
    // Preserve the existing SceneAt marginal and its source/query pair.
    // Never substitute the query stamp for a fresh optical observation.
    if (m_distribution->get_subscription_count())
    {
      Camera distribution;
      distribution.header = output.header;
      distribution.pose = output.boxcar;
      m_distribution->publish(distribution);
    }
    if (m_evidence->get_subscription_count())
    {
      std_msgs::msg::String msg;
      msg.data = StateEvidence(m_identity, ns, *state, output.boxcar);
      m_evidence->publish(msg);
    }
  }
  const std::string m_identity;
  rclcpp::Publisher<Camera>::SharedPtr m_distribution;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_evidence;
  Scene m_scene;
  Query::Response m_map;
  const std::vector<double> m_registration;
  const std::string m_mode;
  const bool m_promoted;
  using Scan = std_msgs::msg::UInt32MultiArray;
  using Power = oasis_msgs::msg::PowerMeterV3;
  std::shared_ptr<LiveMotion> m_motion;
  rclcpp::Subscription<Scan>::SharedPtr m_scan;
  std::array<rclcpp::Subscription<Power>::SharedPtr, 2> m_power;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_motionStatus;
  const std::string m_geometry = SatelliteGeometry(SurveyPath());
  SatelliteHistory m_satellite;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_satelliteInput;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_satelliteStatus;
  OpticalHistory m_filter, m_exact;
  StationTrack m_stationTrack;
  std::unique_ptr<NativeFeed> m_feed;
#ifdef OASIS_BOUNDED_SHADOW
  std::unique_ptr<NativeShadow> m_native;
#endif
  Previews m_previews;
  std::array<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr, 5> m_registrations;
  std::map<int64_t, State> m_snapshots;
  std::optional<OpticalHistory> m_shadow;
  bool m_partialPanels{};
  int64_t m_lag{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_compare, m_delayed, m_shadowTrace;
  uint64_t m_shadowSequence{};
  std::array<std::unique_ptr<OpticalInput>, 5> m_inputs;
  int64_t m_published{}, m_epoch{};
  uint64_t m_sequence{};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_trace;
  rclcpp::TimerBase::SharedPtr m_collect;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_diagnostics, m_status;
  rclcpp::Publisher<Estimate>::SharedPtr m_observations;
  OASIS::ROOM::RoomCameras m_room{*this};
  History m_cameras, m_hallwayHistory;
  rclcpp::Subscription<Camera>::SharedPtr m_camera, m_hallway, m_station, m_desk;
  rclcpp::Service<Query>::SharedPtr m_service, m_historical;
  rclcpp::Publisher<PoseStamped>::SharedPtr m_world;
  rclcpp::Publisher<Camera>::SharedPtr m_local, m_deskCar;
  rclcpp::Publisher<Imu>::SharedPtr m_imu;
  rclcpp::Publisher<Twist>::SharedPtr m_velocity;
  rclcpp::Publisher<Estimate>::SharedPtr m_track;
  rclcpp::Publisher<TF>::SharedPtr m_tf, m_static;
  rclcpp::Publisher<Survey>::SharedPtr m_survey;
  rclcpp::TimerBase::SharedPtr m_clock;
};
} // namespace oasis_visualization
RCLCPP_COMPONENTS_REGISTER_NODE(oasis_visualization::TrainTracker)
