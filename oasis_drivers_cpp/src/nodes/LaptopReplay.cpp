/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "imu/spu/Decode.hpp"
#include "localization/LaptopWindow.hpp"

#include <algorithm>
#include <charconv>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace
{
using namespace OASIS::Laptop;

// Replay decoded measurements in original delivery order. Unknown fields,
// partial rows and non-finite calibration values must not grant confidence.
template<class... Args>
void Read(std::istream& stream, Args&... args)
{
  if (!(stream >> ... >> args))
    throw std::runtime_error("Missing or invalid value");
}
void End(std::istream& stream)
{
  std::string trailing;
  if (stream >> trailing)
    throw std::runtime_error("Unexpected trailing value");
}
void Read(std::istream& in, V& v)
{
  Read(in, v.x(), v.y(), v.z());
}
void Matrix(std::istream& in, auto& m)
{
  for (int i = 0; i < m.rows(); i++)
    for (int j = 0; j < m.cols(); j++)
      Read(in, m(i, j));
}
Calibration Load(std::istream& in)
{
  Calibration c;
  auto& d = c.detector;
  Read(in, c.lens);
  Read(in, c.lever);
  Matrix(in, c.mount);
  Matrix(in, c.optical);
  Read(in, c.zero, c.angleError, c.accelError, c.gyroError, c.syncError, c.restSpeed, c.restRate,
       d.gyro_enter_threshold_rads, d.gyro_exit_threshold_rads, d.accel_enter_threshold_mps2,
       d.accel_exit_threshold_mps2, d.min_stationary_sec, d.min_moving_sec,
       d.stationary_linear_velocity_sigma_mps, d.stationary_angular_velocity_sigma_rads,
       d.moving_linear_variance_mps2, d.moving_angular_variance_rads2);
  End(in);
  return c;
}

// Pair raw reports before applying any calibration. Reuse exactly the
// online matcher. Only a complete, single-generation segment may produce
// replay input. Keep the original CSV for clock and quality evidence.
template<class T>
T Integer(std::string_view s, int base = 10)
{
  T v{};
  const auto end = s.data() + s.size();
  auto rc = std::from_chars(s.data(), end, v, base);
  if (rc.ec != std::errc{} || rc.ptr != end)
    throw std::runtime_error("Malformed SPU integer");
  return v;
}
void Pairs(std::istream& in)
{
  using namespace OASIS::SPU;
  Pairing pairs;
  std::string line;
  if (!std::getline(in, line) ||
      line != "product,event,registry,generation,sequence,lost,status,id,source,receipt,numer,"
              "denom,wall,stamp,bracket,valid,hex")
    throw std::runtime_error("Expected spu_record CSV");
  uint64_t seq{}, accel{}, gyro{};
  std::cout << "receipt,accel,gyro,ax,ay,az,gx,gy,gz\n";
  while (std::getline(in, line))
  {
    std::istringstream row(line);
    std::array<std::string, 16> fields;
    for (auto& field : fields)
      if (!std::getline(row, field, ','))
        throw std::runtime_error("Short SPU row");
    if (Integer<uint64_t>(fields[4]) != ++seq || Integer<uint64_t>(fields[5]) != 0)
      throw std::runtime_error("Discontinuous SPU capture");
    Report r;
    r.product = fields[0];
    if (r.product != "accel" && r.product != "gyro")
      continue;
    r.event = fields[1];
    r.generation = Integer<uint64_t>(fields[3]);
    r.status = Integer<uint32_t>(fields[6]);
    auto& generation = r.product == "accel" ? accel : gyro;
    if (!r.status && r.event == "open" && !generation && r.generation)
    {
      generation = r.generation;
      continue;
    }
    if (!generation || generation != r.generation || r.event != "input" || r.status ||
        fields[15] != "1" || fields[7] != "0")
      throw std::runtime_error("Unsupported, invalid or restarted motion service");
    r.valid = true;
    r.stamp = Integer<int64_t>(fields[13]);
    r.wall = Integer<int64_t>(fields[12]);
    std::string data;
    if (!std::getline(row, data) || data.size() != 44 || r.stamp <= 0 || r.wall < r.stamp)
      throw std::runtime_error("Invalid motion report");
    for (size_t i = 0; i < data.size(); i += 2)
      r.data.push_back(Integer<uint8_t>(std::string_view(data).substr(i, 2), 16));
    if (auto pair = pairs.Add(r))
    {
      std::cout << r.wall << ',' << pair->accel << ',' << pair->gyro;
      for (auto words : {pair->a, pair->w})
        for (int32_t n : words)
          std::cout << ',' << n;
      std::cout << '\n';
    }
  }
  if (!in.eof())
    throw std::runtime_error("SPU read failure");
  pairs.Clear();
  std::cerr << "Unpaired reports: " << pairs.Missed() << '\n';
}

void Replay(Tracker& tracker, std::istream& in, bool detail)
{
  std::cout << std::setprecision(17)
            << "stamp,event,generation,accepted,visual_z_m,camera_z_m,base_z_m,opening_rad,"
               "velocity_z_mps,stationary,tilt_rad,pose_trace_m2,visual_stamp,lid_stamp,"
               "force_x_mps2,force_y_mps2,force_z_mps2,omega_x_rads,omega_y_rads,omega_z_rads";
  if (detail)
  {
    for (auto name : {"base", "optical"})
    {
      for (auto label : {"x_m", "y_m", "q_x", "q_y", "q_z", "q_w"})
        std::cout << ',' << name << '_' << label;
      for (int i = 0; i < 36; i++)
        std::cout << ',' << name << "_cov_" << i;
    }
    for (auto name : {"gyro_bias_rads", "accel_bias_mps2"})
      for (char axis : {'x', 'y', 'z'})
        std::cout << ',' << name << '_' << axis;
    std::cout << ",inertial_quiet";
  }
  std::cout << '\n';
  std::string row;
  while (std::getline(in, row))
  {
    if (row.empty() || row.front() == '#')
      continue;
    std::istringstream line(row);
    std::string kind;
    Stamp stamp{};
    Read(line, kind, stamp);
    if (stamp <= 0)
      throw std::runtime_error("Expected positive Unix ns");
    if (kind == "reset")
    {
      tracker.Reset();
      std::cout << stamp << ",reset," << tracker.Generation() << ",0";
    }
    else if (kind == "visual")
    {
      Pose p;
      p.time = stamp;
      Read(line, p.p);
      Matrix(line, p.r);
      Matrix(line, p.cov);
      const bool accepted = tracker.Observe(p);
      std::cout << stamp << ",visual," << tracker.Generation() << ',' << accepted << ',' << p.p.z();
    }
    else if (kind == "imu")
    {
      Frame f;
      f.time = stamp;
      Read(line, f.lidTime, f.opening);
      Read(line, f.force);
      Read(line, f.gyro);
      auto s = tracker.Update(f);
      std::cout << stamp << ",imu," << tracker.Generation() << ',' << s.has_value() << ",,";
      if (s)
        std::cout << s->optical.p.z() << ',' << s->base.p.z() << ',' << s->opening << ','
                  << s->velocity.z() << ',' << s->rest << ','
                  << std::asin(std::clamp(-s->optical.r(2, 2), -1., 1.)) << ','
                  << s->optical.cov.topLeftCorner<3, 3>().trace() << ',' << s->visual << ','
                  << s->lid;
      else
        std::cout << ",,,,,,,,";
      for (auto v : {f.force, f.gyro})
        for (double x : v)
          std::cout << ',' << x;
      if (detail && s)
      {
        for (const auto* pose : {&s->base, &s->optical})
        {
          std::cout << ',' << pose->p.x() << ',' << pose->p.y();
          const Eigen::Quaterniond q(pose->r);
          for (double x : q.coeffs())
            std::cout << ',' << x;
          for (int i = 0; i < 36; i++)
            std::cout << ',' << pose->cov(i / 6, i % 6);
        }
        for (auto v : {s->bg, s->ba})
          for (double x : v)
            std::cout << ',' << x;
        std::cout << ',' << s->inertialQuiet;
      }
    }
    else
      throw std::runtime_error("Unknown replay event");
    End(line);
    std::cout << '\n';
  }
  if (!in.eof())
    throw std::runtime_error("Input failed");
}
// The archive format adds availability times, common survey columns and
// stable corner identities. Preserve unsupported rows for coverage scoring.
void Compare(const Calibration& calibration,
             std::istream& in,
             std::string_view method,
             bool covariance)
{
  WindowOptions options;
  const bool original = method == "original";
  const bool immediate = method == "instant" || method == "adaptive" || method == "instant-single";
  options.adaptive = method == "adaptive";
  options.regression = method != "instant-single";
  if (method == "zupt" || immediate)
    options.corrections = true;
  else if (method == "no-force")
    options.force = false;
  else if (method == "no-gyro")
    options.gyro = false;
  else if (method == "no-hinge")
    options.hinge = false;
  else if (method == "no-window")
    options.regression = false;
  else if (method == "lag140")
    options.encoderDelay = 140000000;
  else if (!original && method != "window")
    throw std::runtime_error("Unknown comparison method");
  Tracker baseline(calibration);
  Window window(calibration, options);
  std::cout << std::setprecision(13)
            << "receipt source valid flags veto generation visual lid available opening";
  for (auto name : {"base", "camera"})
  {
    for (auto field : {"x", "y", "z", "qx", "qy", "qz", "qw", "spread_m", "spread_rad"})
      std::cout << ' ' << name << '_' << field;
  }
  for (auto name : {"velocity", "accel", "gyro_bias", "accel_bias", "velocity_error"})
    for (char axis : {'x', 'y', 'z'})
      std::cout << ' ' << name << '_' << axis;
  std::cout << " pixel_rate relative_speed relative_rate rest";
  if (covariance)
    for (auto name : {"base", "camera"})
      for (int i = 0; i < 36; ++i)
        std::cout << ' ' << name << "_cov_" << i;
  std::cout << '\n';
  Stamp previous{}, delivery{};
  uint64_t epoch{};
  size_t accepted{}, rejected{};
  auto emit = [&](Stamp receipt, Stamp source, const std::optional<Solution>& sol)
  {
    std::cout << receipt << ' ' << source << ' ' << bool(sol) << ' '
              << (original ? (sol ? sol->flags : Unsupported) : window.Flags()) << ' '
              << (sol ? sol->pose.veto : 0) << ' '
              << (original ? baseline.Generation() : window.Generation());
    if (!sol)
    {
      // 41 absent fields are explicitly unsupported, never zero observations
      for (int i = 0; i < (covariance ? 113 : 41); ++i)
        std::cout << " nan";
    }
    else
    {
      const auto& s = sol->pose;
      std::cout << ' ' << s.visual << ' ' << s.lid << ' ' << sol->available << ' ' << s.opening;
      for (auto* pose : {&s.base, &s.optical})
      {
        for (double x : pose->p)
          std::cout << ' ' << x;
        const Eigen::Quaterniond q(pose->r);
        for (double x : q.coeffs())
          std::cout << ' ' << x;
        std::cout << ' ' << std::sqrt(pose->cov.topLeftCorner<3, 3>().trace()) << ' '
                  << std::sqrt(pose->cov.bottomRightCorner<3, 3>().trace());
      }
      for (const auto& v : {s.velocity, sol->acceleration, s.bg, s.ba})
        for (double x : v)
          std::cout << ' ' << x;
      if (original)
        std::cout << " nan nan nan";
      else
        for (double x : sol->velocityError)
          std::cout << ' ' << x;
      if (original || (s.veto & ShortHistory))
        std::cout << " nan nan nan";
      else
        std::cout << ' ' << sol->pixelRate << ' ' << sol->relativeSpeed << ' ' << sol->relativeRate;
      std::cout << ' ' << s.rest;
      if (covariance)
        for (auto* pose : {&s.base, &s.optical})
          for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
              std::cout << ' ' << pose->cov(i, j);
    }
    std::cout << '\n';
  };
  for (std::string row; std::getline(in, row);)
  {
    std::istringstream line(row);
    std::string kind;
    Stamp receipt{}, source{};
    uint64_t next{};
    Read(line, kind, receipt, source, next);
    if (!next || source <= 0 || receipt < source || receipt < previous)
      throw std::runtime_error("Invalid measurement clocks or epoch");
    if (epoch != next)
    {
      window.Reset();
      baseline.Reset();
      delivery = 0;
      epoch = next;
    }
    previous = receipt;
    if (kind == "visual")
    {
      Observation o;
      o.camera.time = source;
      o.available = receipt;
      o.epoch = epoch;
      Read(line, o.camera.p);
      Matrix(line, o.camera.r);
      Matrix(line, o.camera.cov);
      size_t count{};
      Read(line, count);
      if (count > 4096)
        throw std::runtime_error("Too many common columns");
      o.shared.resize(count);
      for (auto& c : o.shared)
        Matrix(line, c);
      Read(line, count);
      if (count > 1024)
        throw std::runtime_error("Too many markers");
      for (size_t j = 0; j < count; ++j)
      {
        int tag{};
        Read(line, tag);
        if (tag < 0 || tag > 65535)
          throw std::runtime_error("Invalid marker");
        for (int i = 0; i < 4; ++i)
        {
          Observation::Corner p;
          Read(line, p.x(), p.y());
          if (!o.pixels.emplace(4 * tag + i, p).second)
            throw std::runtime_error("Repeated marker");
        }
      }
      End(line);
      if (original ? baseline.Observe(o.camera) : window.Observe(o))
      {
        delivery = receipt;
        ++accepted;
        if (immediate)
          if (auto refreshed = window.Corrected())
            emit(receipt, refreshed->pose.base.time, refreshed);
      }
      else
        ++rejected;
      continue;
    }
    if (kind != "imu")
      throw std::runtime_error("Expected visual or imu");
    Frame f;
    f.time = source;
    Read(line, f.lidTime, f.opening);
    Read(line, f.force);
    Read(line, f.gyro);
    End(line);
    std::optional<Solution> sol;
    if (original)
    {
      if (auto state = baseline.Update(f))
      {
        sol.emplace();
        sol->pose = *state;
        sol->available = delivery;
        sol->acceleration = state->base.r * state->linear;
        if (state->inertialQuiet)
          sol->flags |= QuietIMU;
        if (state->rest)
          sol->flags |= Confirmed;
      }
    }
    else
      sol = window.Update(f, receipt);
    emit(receipt, source, sol);
  }
  if (!in.eof())
    throw std::runtime_error("Bad event stream");
  std::cerr << "Visual accepted " << accepted << " rejected " << rejected << '\n';
}
} // namespace
int main(int argc, char** argv)
{
  try
  {
    std::ios::sync_with_stdio(false);
    if (argc == 5 &&
        (std::string_view(argv[1]) == "--window" || std::string_view(argv[1]) == "--window-cov"))
    {
      std::ifstream calibration(argv[2]), events(argv[3]);
      Compare(Load(calibration), events, argv[4], std::string_view(argv[1]) == "--window-cov");
      return std::cout ? 0 : 1;
    }
    if (argc == 3 && std::string_view(argv[1]) == "--pairs")
    {
      std::ifstream input(argv[2]);
      Pairs(input);
      return std::cout ? 0 : 1;
    }
    const std::string_view mode = argc == 4 ? argv[3] : "";
    if ((argc != 3 && argc != 4) || (!mode.empty() && mode != "--poses" && mode != "--no-zupt"))
      throw std::runtime_error(
          "Usage: laptop_replay --pairs RECORDING or CALIBRATION EVENTS "
          "[--poses|--no-zupt] or --window[-cov] CALIBRATION TIMED_EVENTS METHOD");
    std::ifstream calibration(argv[1]), events(argv[2]);
    Tracker tracker(Load(calibration), mode != "--no-zupt");
    Replay(tracker, events, !mode.empty());
    return std::cout ? 0 : 1;
  }
  catch (const std::exception& ex)
  {
    std::cerr << ex.what() << '\n';
    return 1;
  }
}
