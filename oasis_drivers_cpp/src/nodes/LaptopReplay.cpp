/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "localization/Laptop.hpp"

#include <algorithm>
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

void Replay(Tracker& tracker, std::istream& in)
{
  std::cout << std::setprecision(17)
            << "stamp,event,generation,accepted,visual_z_m,camera_z_m,base_z_m,opening_rad,"
               "velocity_z_mps,stationary,tilt_rad,pose_trace_m2,visual_stamp,lid_stamp,"
               "force_x_mps2,force_y_mps2,force_z_mps2,omega_x_rads,omega_y_rads,omega_z_rads\n";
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
    }
    else
      throw std::runtime_error("Unknown replay event");
    End(line);
    std::cout << '\n';
  }
  if (!in.eof())
    throw std::runtime_error("Input failed");
}
} // namespace
int main(int argc, char** argv)
{
  try
  {
    if (argc != 3)
      throw std::runtime_error("Usage: laptop_replay CALIBRATION EVENTS");
    std::ifstream calibration(argv[1]), events(argv[2]);
    Tracker tracker(Load(calibration));
    Replay(tracker, events);
    return std::cout ? 0 : 1;
  }
  catch (const std::exception& ex)
  {
    std::cerr << ex.what() << '\n';
    return 1;
  }
}
