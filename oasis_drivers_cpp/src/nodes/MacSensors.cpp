/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "imu/spu/Decode.hpp"
#include "localization/LaptopWindow.hpp"
#ifdef OASIS_LAPTOP_VISION
#include "camera/desk/LaptopVision.hpp"
#include "imu/spu/Lease.hpp"

#include <sys/sysctl.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iostream>
#include <map>
#include <memory>
#include <numbers>
#include <sstream>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <oasis_msgs/msg/laptop_state.hpp>
#include <oasis_msgs/msg/spu_report.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace
{
using namespace OASIS::Laptop;
using namespace std::chrono_literals;
using Raw = oasis_msgs::msg::SpuReport;
using Estimate = oasis_msgs::msg::LaptopState;
using Camera = geometry_msgs::msg::PoseWithCovarianceStamped;
using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;
using Flag = std_msgs::msg::Bool;
using Info = std_msgs::msg::String;
using Imu = sensor_msgs::msg::Imu;
using Joint = sensor_msgs::msg::JointState;
using Report = OASIS::SPU::Report;

geometry_msgs::msg::Vector3 Vector(const V& v)
{
  geometry_msgs::msg::Vector3 out;
  out.x = v.x();
  out.y = v.y();
  out.z = v.z();
  return out;
}
geometry_msgs::msg::Pose Geometry(const V& p, const R& r)
{
  geometry_msgs::msg::Pose out;
  out.position.x = p.x();
  out.position.y = p.y();
  out.position.z = p.z();
  const Eigen::Quaterniond q(r);
  out.orientation.x = q.x();
  out.orientation.y = q.y();
  out.orientation.z = q.z();
  out.orientation.w = q.w();
  return out;
}
geometry_msgs::msg::PoseWithCovariance Geometry(const Pose& p)
{
  geometry_msgs::msg::PoseWithCovariance out;
  out.pose = Geometry(p.p, p.r);
  std::copy_n(p.cov.data(), 36, out.covariance.begin());
  return out;
}
Raw Wire(const Report& r, const std::string& host)
{
  Raw m;
  m.header.frame_id = host + "_" + r.product;
  m.header.stamp = rclcpp::Time(r.stamp);
  m.product = r.product;
  m.event = r.event;
  m.registry_id = r.registry;
  m.generation = r.generation;
  m.sequence = r.sequence;
  m.lost = r.lost;
  m.status = r.status;
  m.report_id = r.id;
  m.source_valid = r.valid;
  m.source_ticks = r.source;
  m.receipt_ticks = r.receipt;
  m.numer = r.numer;
  m.denom = r.denom;
  m.receipt_ns = r.wall;
  m.bracket_ns = r.bracket;
  m.data.assign(r.data.begin(), r.data.end());
  return m;
}

// Optional pose subscriber and detector exist only for a calibrated host.
class MacSensors final : public rclcpp::Node
{
  template<class T>
  using Pub = typename rclcpp::Publisher<T>::SharedPtr;

public:
  MacSensors() : Node("mac_sensors")
  {
    m_host = declare_parameter<std::string>("host", "");
    if (m_host.empty() || get_namespace() != std::string("/oasis/") + m_host ||
        get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("Expected physical host namespace and system time");
    const int hz = declare_parameter<int>("lid_poll_hz", 0);
    if (hz < 0 || hz > 30)
      throw std::invalid_argument("Invalid lid polling rate");
    m_wire = create_publisher<Raw>("spu/reports", rclcpp::SensorDataQoS().keep_last(256));
    m_health = create_publisher<Info>("spu/health", rclcpp::QoS(1).transient_local());
    m_calibration = declare_parameter<std::string>("calibration", "");
    if (!m_calibration.empty())
      Configure();
    m_reader = std::make_unique<OASIS::SPU::Reader>(
        "", hz, m_window ? OASIS::SPU::LidReports::Paired : OASIS::SPU::LidReports::Nominal);
    m_drain = create_wall_timer(2ms, [this] { Drain(); });
    m_status = create_wall_timer(1s, [this] { Health(); });
    RCLCPP_INFO(get_logger(), "Discovering built-in sensors on %s", m_host.c_str());
  }

private:
  V Triple(const std::string& name)
  {
    const auto values = declare_parameter<std::vector<double>>(name, std::vector<double>{});
    if (values.size() != 3)
      throw std::invalid_argument("Need three values for " + name);
    return V(values.data());
  }
  R Rotation(const std::string& name)
  {
    const auto values = declare_parameter<std::vector<double>>(name, std::vector<double>{});
    if (values.size() != 9)
      throw std::invalid_argument("Need 3x3 row-major " + name);
    return Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(values.data());
  }
  void Configure()
  {
    if (declare_parameter<std::string>("calibration_host", "") != m_host)
      throw std::invalid_argument("Calibration belongs to another host");
    auto value = [this](const char* name) { return declare_parameter<double>(name, 0.); };
    m_c.mount = Rotation("base_from_imu");
    m_c.optical = Rotation("panel_from_optical");
    m_c.lever = Triple("hinge_to_imu_m");
    m_c.lens = Triple("panel_lens_m");
    m_c.zero = value("mechanical_zero_rad");
    m_c.angleError = value("angle_error_rad");
    m_c.accelError = value("force_error_mps2");
    m_c.gyroError = value("rate_error_rads");
    m_c.syncError = value("sync_error_s");
    m_receiptLid = declare_parameter<bool>("calibrated_lid_receipt", false);
    m_c.restSpeed = value("rest_speed_mps");
    m_c.restRate = value("rest_rate_rads");
    m_c.detector = {value("gyro_enter_threshold_rads"),
                    value("gyro_exit_threshold_rads"),
                    value("accel_enter_threshold_mps2"),
                    value("accel_exit_threshold_mps2"),
                    value("min_stationary_sec"),
                    value("min_moving_sec"),
                    value("stationary_linear_velocity_sigma_mps"),
                    value("stationary_angular_velocity_sigma_rads"),
                    value("moving_linear_variance_mps2"),
                    value("moving_angular_variance_rads2")};
    m_force = value("specific_force_per_code");
    m_rotation = value("angular_rate_per_code");
    if (!std::isfinite(m_force) || !m_force || !std::isfinite(m_rotation) || !m_rotation)
      throw std::invalid_argument("Missing signed IMU scales");
#ifdef OASIS_LAPTOP_VISION
    auto survey = declare_parameter<std::string>("visualization_survey", "");
    if (!survey.empty())
    {
      char model[128]{};
      size_t len = sizeof(model);
      if (m_host != "macbook" || sysctlbyname("hw.model", model, &len, nullptr, 0) ||
          std::string_view(model) != "Mac14,9" || !m_receiptLid ||
          get_parameter("lid_poll_hz").as_int() < 15)
        throw std::invalid_argument("Missing Mac14,9 hardware or timing calibration");
      m_static = Triple("gyro_offset_rads");
      if (!m_static.allFinite())
        throw std::invalid_argument("Invalid gyro correction");
      m_window.emplace(m_c, WindowOptions{.corrections = true, .adaptive = true});
      m_vision = std::make_unique<Vision>(*this, survey);
      if (declare_parameter<bool>("enable_spu_intervals", false))
        for (auto name : {"accel", "gyro", "als-temp"})
          m_leases.try_emplace(name, name);
      return;
    }
#endif
    m_tracker.emplace(m_c);
  }
  void StartImu()
  {
    m_imu = create_publisher<Imu>("imu/raw", rclcpp::SensorDataQoS());
    m_linear = create_publisher<Imu>("imu/linear", rclcpp::SensorDataQoS());
    m_state = create_publisher<Estimate>("laptop_state", rclcpp::SensorDataQoS());
    m_flag = create_publisher<Flag>("zupt_flag", rclcpp::QoS(1).reliable().transient_local());
    m_zupt = create_publisher<Twist>("zupt", rclcpp::QoS(50).reliable().durability_volatile());
    if (m_window)
    {
      m_attitude = create_publisher<Imu>("imu/relative", rclcpp::SensorDataQoS());
      return;
    }
    const std::string zone = m_host == "macbook" ? "desk" : m_host;
    m_pose = create_subscription<Camera>(
        "/oasis/" + zone + "/pose", rclcpp::QoS(10),
        [this](const Camera& m, const rclcpp::MessageInfo& info)
        {
          if (m.header.frame_id != "T0")
            return;
          const auto& gid = info.get_rmw_message_info().publisher_gid;
          const std::vector<uint8_t> source(std::begin(gid.data), std::end(gid.data));
          if (source != m_source)
          {
            if (!m_source.empty())
              Invalidate();
            m_source = source;
          }
          Pose p;
          p.time = rclcpp::Time(m.header.stamp).nanoseconds();
          const auto& q = m.pose.pose.orientation;
          const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
          if (!(std::abs(rotation.norm() - 1.) < 1e-6))
          {
            Invalidate();
            return;
          }
          const auto& xyz = m.pose.pose.position;
          p.p = V(xyz.x, xyz.y, xyz.z);
          p.r = rotation.normalized().toRotationMatrix();
          p.cov = Eigen::Map<const Cov>(m.pose.covariance.data());
          if (!m_pending.emplace(p.time, p).second)
          {
            Invalidate();
            return;
          }
          while (m_pending.size() > 16)
            m_pending.erase(m_pending.begin());
        });
  }
  void Constraint(Stamp stamp, bool rest)
  {
    const auto& d = m_c.detector;
    Flag flag;
    flag.data = rest;
    Twist zero;
    zero.header.frame_id = m_host + "_base";
    zero.header.stamp = rclcpp::Time(stamp);
    for (size_t i = 0; i < 3; ++i)
    {
      zero.twist.covariance[7 * i] = rest ? std::pow(d.stationary_linear_velocity_sigma_mps, 2)
                                          : d.moving_linear_variance_mps2;
      zero.twist.covariance[7 * (i + 3)] =
          rest ? std::pow(d.stationary_angular_velocity_sigma_rads, 2)
               : d.moving_angular_variance_rads2;
    }
    m_zupt->publish(zero);
    m_flag->publish(flag);
    m_rest = rest;
  }
  void Invalidate()
  {
    if (m_tracker)
      m_tracker->Reset();
    if (m_window)
      m_window->Reset();
    m_pending.clear();
    m_pair.Clear();
    m_lids.clear();
    m_last = 0;
    m_relative = {};
    m_headingStamp = 0;
    if (m_rest)
      Constraint(now().nanoseconds(), false);
  }
  void Publish(const State& s)
  {
    Estimate m;
    m.header.frame_id = "T0";
    m.header.stamp = rclcpp::Time(s.base.time);
    m.visual_stamp = rclcpp::Time(s.visual);
    m.lid_stamp = rclcpp::Time(s.lid);
    m.generation = m_window ? m_window->Generation() : m_tracker->Generation();
    ++m_published;
    m.calibration = m_calibration;
    m.base = Geometry(s.base);
    m.optical = Geometry(s.optical);
    m.panel = Geometry(s.base.p, s.panel);
    m.opening = s.opening;
    m.opening_rate = s.rate;
    m.rate_valid = s.rateValid;
    m.unresolved = "lens, survey, scale, mounting, clock and motion model";
    m.velocity_t0 = Vector(s.velocity);
    m.angular_velocity_base = Vector(s.omega);
    m.gyro_bias = Vector(s.bg);
    m.accel_bias = Vector(s.ba);
    m.stationary = s.rest;
    if (m_polled)
      m.unresolved += ", polled lid age";
    m_state->publish(m);
    Imu corrected;
    corrected.header = m.header;
    corrected.header.frame_id = m_host + "_base";
    corrected.orientation = m.base.pose.orientation;
    for (size_t i = 0; i < 3; i++)
      for (size_t j = 0; j < 3; j++)
        corrected.orientation_covariance[3 * i + j] = s.base.cov(i + 3, j + 3);
    corrected.angular_velocity = Vector(s.omega);
    corrected.linear_acceleration = Vector(s.linear);
    m_linear->publish(corrected);
  }
  void Motion(const OASIS::SPU::Pair& pair)
  {
    const auto t = std::max(pair.accel, pair.gyro);
    const auto age = now().nanoseconds() - t;
    // Two missed 50 Hz samples invalidate both rest and inertial continuity
    if (t <= m_last || age < 0 || age > 40000000)
    {
      Invalidate();
      return;
    }
    if (!m_imu)
      StartImu();
    // Process each queued exposure as soon as the previous IMU brackets
    // it. The corrected prediction always carries its own generation.
    while (!m_pending.empty() && m_pending.begin()->first <= m_last)
    {
      m_tracker->Observe(m_pending.begin()->second);
      m_pending.erase(m_pending.begin());
    }
    m_last = t;
    Frame f;
    f.time = t;
    f.force = Eigen::Map<const Eigen::Vector3i>(pair.a.data()).cast<double>() * m_force;
    f.gyro = Eigen::Map<const Eigen::Vector3i>(pair.w.data()).cast<double>() * m_rotation;
    Imu imu;
    imu.header.stamp = rclcpp::Time(t);
    imu.header.frame_id = m_host + "_imu";
    imu.orientation_covariance[0] = -1;
    imu.angular_velocity = Vector(f.gyro);
    imu.linear_acceleration = Vector(f.force);
    if (!f.force.allFinite() || !f.gyro.allFinite())
    {
      Invalidate();
      return;
    }
    m_imu->publish(imu);
    ++m_pairs;
    f.gyro -= m_static;
    if (m_attitude)
    {
      const V force = m_c.mount * f.force, rate = m_c.mount * f.gyro;
      auto rotation = m_relative.Update(t, force, rate);
      // Propagate every tick and decimate only the diagnostic view.
      if (rotation && t - m_headingStamp >= 9000000)
      {
        Imu relative;
        relative.header = imu.header;
        relative.header.frame_id = m_host + "_base";
        relative.orientation = Geometry(V::Zero(), *rotation).orientation;
        relative.linear_acceleration = Vector(force);
        relative.angular_velocity = Vector(rate);
        m_attitude->publish(relative);
        m_headingStamp = t;
      }
    }
    // A newer poll can arrive before an older batch of IMU samples.
    // Use the latest hinge evidence no later than the sample itself.
    for (auto it = m_lids.rbegin(); it != m_lids.rend(); ++it)
      if (it->time <= t)
      {
        f.lidTime = it->time;
        f.opening = it->opening;
        m_polled = it->polled;
        break;
      }
    if (m_window)
    {
      auto result = m_window->Update(f, now().nanoseconds());
      if (result)
        Publish(result->pose);
      Constraint(t, result && result->pose.rest);
      return;
    }
    auto result = m_tracker->Update(f);
    if (result)
      Publish(*result);
    Constraint(t, result && result->rest);
  }
  void Drain()
  {
    for (const auto& r : m_reader->Drain())
    {
      m_wire->publish(Wire(r, m_host));
      auto& h = m_stats[r.product];
      h.last = r.wall;
      h.status = r.status;
      h.event = r.event;
      if (r.event == "input" || r.event == "poll")
        ++h.samples;
      if (r.valid)
        h.delay = r.wall - r.stamp;
      const bool motion = r.product == "accel" || r.product == "gyro" || r.product == "las";
      if (r.lost != m_lost || (motion && (r.status || r.event == "open" || r.event == "remove" ||
                                          (r.event == "input" && !r.valid))))
        Invalidate();
      m_lost = r.lost;
      if (r.product == "external_power" && r.data.size() == 1)
      {
        if (!m_power)
          m_power = create_publisher<Flag>("external_power", 1);
        Flag flag;
        flag.data = r.data[0] != 0;
        m_power->publish(flag);
      }
      if (r.product == "clamshell" && r.data.size() == 1)
      {
        if (!m_shell)
          m_shell = create_publisher<Flag>("clamshell_closed", 1);
        Flag flag;
        flag.data = r.data[0] != 0;
        m_shell->publish(flag);
      }
      auto angle = OASIS::SPU::Opening(r);
      if (m_window && r.product == "las")
      {
        if (auto fine = OASIS::SPU::FineOpening(r))
        {
          angle = fine;
          m_fine = r.stamp;
          ++m_fineCount;
        }
        else if (angle && r.stamp - m_fine <= 100000000)
          continue;
      }
      if (angle)
      {
        if (!m_joint)
          m_joint = create_publisher<Joint>("lid", rclcpp::SensorDataQoS());
        Joint joint;
        joint.header.frame_id = m_host + "_base";
        joint.header.stamp = rclcpp::Time(r.stamp);
        joint.name = {m_host + "_hinge"};
        joint.position = {*angle + (m_window ? m_c.zero : 0.)};
        if (joint.position[0] < 0 || joint.position[0] > std::numbers::pi)
          continue;
        m_joint->publish(joint);
        // Receipt-timed evidence needs explicit timing calibration
        if ((r.valid || (m_receiptLid && r.event == "poll")) &&
            (m_lids.empty() || r.stamp > m_lids.back().time))
        {
          m_lids.push_back({r.stamp, *angle, !r.valid});
          while (m_lids.size() > 16)
            m_lids.pop_front();
        }
      }
      else if (r.product == "las" && r.event == "input" && r.id == 1)
        Invalidate();
      if (m_tracker || m_window)
        if (auto pair = m_pair.Add(r))
          Motion(*pair);
    }
#ifdef OASIS_LAPTOP_VISION
    if (m_vision)
      if (auto visual = m_vision->Take())
      {
        ++m_images;
        m_tags += visual->count;
        m_age = visual->arrival - visual->stamp;
        m_cost = visual->detected - visual->arrival;
        m_solve = visual->complete - visual->detected;
        auto receipt = now().nanoseconds();
        if (!visual->fix || receipt - visual->stamp > 200000000)
        {
          if (m_visible)
          {
            m_window->Reset();
            if (m_rest)
              Constraint(receipt, false);
          }
          m_visible = false;
        }
        else
        {
          ++m_fits;
          m_visible = true;
          visual->fix->available = receipt;
          if (m_last && m_window->Observe(*visual->fix))
            if (auto result = m_window->Corrected())
            {
              ++m_immediate;
              Publish(result->pose);
              Constraint(result->pose.base.time, result->pose.rest);
            }
        }
      }
#endif
    if (m_last)
    {
      const auto age = now().nanoseconds() - m_last;
      if (age < 0 || age > 40000000)
        Invalidate();
    }
  }
  void Health()
  {
    std::ostringstream out;
    out << m_host << " lost=" << m_lost << " unpaired=" << m_pair.Missed()
        << " calibration=" << m_calibration;
    const auto stamp = now().nanoseconds();
#ifdef OASIS_LAPTOP_VISION
    for (auto& [name, lease] : m_leases)
    {
      auto it = m_stats.find(name);
      if (it == m_stats.end())
        continue;
      if (it->second.event == "remove" || it->second.event == "unavailable")
      {
        lease.Release();
        continue;
      }
      if (!it->second.status)
        lease.Check(m_reader->Receiving(name, name == "als-temp" ? 2500ms : 800ms));
    }
#endif
    out << " paired=" << m_pairs << " fine=" << m_fineCount << " frames=" << m_images
        << " tags=" << m_tags << " fits=" << m_fits << " immediate=" << m_immediate
        << " states=" << m_published << " image_age_ns=" << m_age << " extract_ns=" << m_cost
        << " solve_ns=" << m_solve;
    for (const auto& [name, h] : m_stats)
      out << " " << name << "=" << h.event << "/" << h.status << " samples=" << h.samples
          << " age_ns=" << stamp - h.last << " delay_ns=" << h.delay;
    Info msg;
    msg.data = out.str();
    m_health->publish(msg);
  }
  struct HealthEntry
  {
    std::string event; // Last lifecycle or data event
    uint32_t status{}; // Last IOReturn
    uint64_t samples{}; // Successful inputs and polls since launch
    Stamp last{}, delay{-1}; // Unix receipt ns and latest source latency ns
  };
  std::map<std::string, HealthEntry> m_stats;
  std::string m_host, m_calibration;
  std::unique_ptr<OASIS::SPU::Reader> m_reader;
  OASIS::SPU::Pairing m_pair;
  Calibration m_c;
  std::optional<Tracker> m_tracker;
  std::optional<Window> m_window;
  V m_static = V::Zero();
  Stamp m_fine{}, m_age{}, m_cost{}, m_solve{};
  uint64_t m_pairs{}, m_images{}, m_tags{}, m_fits{}, m_immediate{}, m_published{}, m_fineCount{};
  bool m_visible{};
#ifdef OASIS_LAPTOP_VISION
  std::unique_ptr<Vision> m_vision;
  std::map<std::string, OASIS::SPU::Lease> m_leases;
#endif
  std::map<Stamp, Pose> m_pending;
  std::vector<uint8_t> m_source;
  struct Lid
  {
    Stamp time{};
    double opening{};
    bool polled{};
  };
  std::deque<Lid> m_lids;
  Stamp m_last{};
  uint64_t m_lost{};
  double m_force{}, m_rotation{};
  bool m_rest{}, m_receiptLid{}, m_polled{};
  Pub<Raw> m_wire;
  Pub<Estimate> m_state;
  Pub<Joint> m_joint;
  Pub<Imu> m_imu, m_linear, m_attitude;
  RelativeAttitude m_relative;
  Stamp m_headingStamp{};
  Pub<Flag> m_flag, m_shell, m_power;
  Pub<Twist> m_zupt;
  Pub<Info> m_health;
  rclcpp::Subscription<Camera>::SharedPtr m_pose;
  rclcpp::TimerBase::SharedPtr m_drain, m_status;
};
} // namespace

int main(int argc, char** argv)
{
#ifdef OASIS_LAPTOP_VISION
  if (argc == 4 && std::string_view(argv[1]) == "--spu-watch")
    return OASIS::SPU::Lease::Watch(argv[2], argv[3]);
#endif
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<MacSensors>());
  }
  catch (const std::exception& error)
  {
    // SIGINT may arrive while rclcpp is still creating node services.
    if (!rclcpp::ok())
      return 0;
    std::cerr << "mac_sensors: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
