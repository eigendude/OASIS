/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/desk/Measurement.hpp"

#include "camera/Timing.hpp"

#include <algorithm>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>

#include <CommonCrypto/CommonDigest.h>

namespace OASIS::Camera::Desk
{
using namespace TRAIN;
namespace
{
// Keep the same causal horizon as the active tracker. Memory cap below
// holds eight pending frames (24.9 MB), covering this horizon at 30 Hz.
constexpr int64_t horizon = 250000000;

bool Digest(const std::string& value)
{
  return value.size() == 64 && value.find_first_not_of("0123456789abcdef") == std::string::npos;
}

void Array(std::ostream& out, const auto& values)
{
  out << '[';
  bool first = true;
  for (auto value : values)
  {
    if (!first)
      out << ',';
    out << value;
    first = false;
  }
  out << ']';
}

void Candidate(
    std::ostream& out, const Scene& scene, const Lens& lens, const cv::Mat& image, const Peak& p)
{
  const auto pose = scene.Pose(p.s);
  // Center of the 160 mm panel at stripe height, on the facing side
  const double side = (pose.inv() * lens.optical.inv().translation())[1] > 0 ? .016 : -.016;
  auto center = [&](double s) { return lens.Pixel(scene.Pose(s) * cv::Vec3d(.079, side, .083)); };
  const auto pixel = center(p.s);
  // Central difference across one stud, px/m along the route
  const auto t = (center(p.s + .004) - center(p.s - .004)) * (1. / .008);
  out << R"({"s_m":)" << p.s << R"(,"scale_m":)" << p.scale << R"(,"variance_m2":null,"score":)"
      << p.score << R"(,"support":)" << p.support << R"(,"shared_m":)" << p.shared << R"(,"u_px":)"
      << pixel.x << R"(,"v_px":)" << pixel.y << R"(,"tangent_px_m":[)" << t.x << ',' << t.y
      << R"(],"survey_xyz_m2":)";
  Array(out, scene.Covariance(p.s, true).val);
  // Independent audit stencil at the fitted chainage. Preserve native codes,
  // including flanks, without claiming the stripe center is directly visible.
  out << R"(,"audit_xy_ycbcr":[)";
  bool first = true;
  for (int x : {9, 37, 65, 93, 121, 149})
    for (int z : {68, 83, 108})
    {
      const cv::Point q = lens.Pixel(pose * cv::Vec3d(.001 * x, side, .001 * z));
      if (q.x < 0 || q.x >= image.cols || q.y < 0 || q.y >= 1080)
        continue;
      if (!first)
        out << ',';
      first = false;
      const auto* uv = image.ptr<uchar>(1080 + q.y / 2) + (q.x & ~1);
      Array(out, std::array<int, 5>{q.x, q.y, image.at<uchar>(q), uv[0], uv[1]});
    }
  out << "]}";
}
} // namespace

int64_t CpuNs()
{
  return clock_gettime_nsec_np(CLOCK_THREAD_CPUTIME_ID);
}

std::string Sha256(std::string_view input)
{
  std::array<unsigned char, CC_SHA256_DIGEST_LENGTH> bytes{};
  if (input.size() > UINT32_MAX)
    throw std::length_error("Desk digest input too large");
  CC_SHA256(input.data(), static_cast<CC_LONG>(input.size()), bytes.data());
  std::ostringstream out;
  for (auto b : bytes)
    out << std::hex << std::setfill('0') << std::setw(2) << int(b);
  return out.str();
}

bool Supported(const Color& color)
{
  // Vision::Panel maps (x,y) to chroma at (x/2,y/2) with studio-range
  // BT.709 coefficients. Do not silently treat 420f or centered UV as 420v.
  return !color.fullRange && color.matrix == "ITU_R_709_2" && color.primaries == "ITU_R_709_2" &&
         color.transfer == "ITU_R_709_2" && color.chromaTop == "TopLeft" &&
         (color.chromaBottom.empty() || color.chromaBottom == "TopLeft");
}

Measurement::Measurement(const std::string& survey, Clock wall, Emit emit)
  : m_scene(survey), m_vision(m_scene, {}), m_wall(std::move(wall)), m_emit(std::move(emit))
{
  cv::FileStorage fs(survey, cv::FileStorage::READ);
  m_track = fs["track_sha256"].string();
  if (!Digest(m_track))
    throw std::invalid_argument("Missing track identity");
  std::ifstream file(survey, std::ios::binary);
  if (!file)
    throw std::invalid_argument("Missing survey");
  m_geometry = Sha256(std::string(std::istreambuf_iterator<char>(file), {}));
  m_lifetime = m_wall();
  m_epoch.emplace(m_scene);
}

void Measurement::Send(Exposure& f,
                       const char* status,
                       const char* reason,
                       const Fix* fix,
                       const Lens* lens,
                       const OpticalEvent& e,
                       int64_t start,
                       int64_t cpu)
{
  const auto done = Tick(), wall = m_wall();
  const auto& c = f.clock;
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::boolalpha << std::setprecision(17)
      << R"({"schema":"oasis.desk.optical/1","camera":"desk","source":"native","source_id":16)"
      << R"(,"detector":"Vision.Panel/1","clock":"CMTime-host/Unix","publisher":"macbook-)"
      << m_lifetime << R"(","generation":)" << m_generation << R"(,"sequence":)" << c.sequence
      << R"(,"sensor_ns":)" << c.sensor << R"(,"exposure_ns":)" << f.stamp << R"(,"revision":)"
      << f.revision + 1 << R"(,"parent":)";
  if (f.parent.empty())
    out << "null";
  else
    out << '"' << f.parent << '"';
  out << R"(,"status":")" << status << R"(","reason":")" << reason << R"(","support":)"
      << (e.count > 0) << R"(,"continuous":)" << f.continuous << R"(,"track_sha256":")" << m_track
      << R"(","geometry_sha256":")" << m_geometry << R"(","calibration":")" << f.calibration
      << R"(","aperture_ns":)" << (f.aperture > 0 ? std::to_string(f.aperture) : "null")
      << R"(,"timing_sd_ns":null,"rolling_shutter_ns":null)"
      << R"(,"taken_mono_ns":)" << f.taken << R"(,"preview_start_mono_ns":)" << f.previewStart
      << R"(,"preview_done_mono_ns":)" << f.previewEnd << R"(,"preview_cpu_ns":)" << f.previewCpu
      << R"(,"preview_searched":)" << f.searched << R"(,"pts_value":)" << c.value
      << R"(,"pts_scale":)" << c.scale << R"(,"duration_ns":)" << c.duration
      << R"(,"callback_mono_ns":)" << c.entry << R"(,"arrival_host_ns":)" << c.arrival
      << R"(,"before_host_ns":)" << c.before << R"(,"after_host_ns":)" << c.after
      << R"(,"wall_ns":)" << c.wall << R"(,"available_mono_ns":)" << f.available
      << R"(,"packed_mono_ns":)" << f.packed << R"(,"copy_cpu_ns":)" << f.copyCpu
      << R"(,"start_mono_ns":)" << (start ? start : done) << R"(,"done_mono_ns":)" << done
      << R"(,"done_ns":)" << wall << R"(,"worker_cpu_ns":)" << (cpu ? CpuNs() - cpu : 0)
      << R"(,"capture_drops":)" << f.drops << R"(,"video_replaced":)" << f.replaced
      << R"(,"optical_replaced":)" << f.displaced << R"(,"registration_lost":)" << f.lost
      << R"(,"registration":{"valid":)" << bool(lens) << R"(,"id":"desk-)"
      << (fix ? fix->revision : 0) << '-' << (fix ? fix->generation : 0) << '-'
      << (fix ? fix->exposure : 0) << R"(","age_ns":)" << (fix ? f.stamp - fix->support : 0)
      << R"(,"support_ns":)" << (fix ? fix->support : 0) << R"(,"received_ns":)"
      << (fix ? fix->received : 0) << R"(,"published_ns":)" << (fix ? fix->published : 0)
      << R"(,"state":")" << (fix ? fix->state : "unavailable")
      << R"(","confidence":null,"provenance":")"
      << (e.provisional ? "Precision+static-LK" : "Precision") << R"(","shift_px":)" << f.flow;
  if (lens)
  {
    out << R"(,"optical_from_T0":)";
    Array(out, lens->optical.matrix.val);
    out << R"(,"shared_covariance":)";
    Array(out, lens->covariance.val);
  }
  out << R"(},"candidates":[)";
  for (int i = 0; i < e.count; i++)
  {
    if (i)
      out << ',';
    Candidate(out, m_scene, *lens, f.image, e.peaks[i]);
  }
  out << R"(],"publication_ns":)" << m_wall() << '}';
  const auto payload = out.str();
  m_emit(payload);
  f.parent = Sha256(payload);
  ++f.revision;
}

void Measurement::Cancel(Exposure& f, const char* reason)
{
  if (f.revision < 2)
    Send(f, f.revision ? "retract" : "unsupported", reason);
}

void Measurement::Expire(bool flush)
{
  const auto now = m_wall();
  for (auto it = m_pending.begin(); it != m_pending.end();)
  {
    if (!flush && now >= it->first && now - it->first < horizon)
    {
      ++it;
      continue;
    }
    Cancel(it->second, flush ? "reset" : "expired");
    it = m_pending.erase(it);
  }
}

void Measurement::Invalidate(int64_t since)
{
  m_epoch.emplace(m_scene);
  m_anchor.reset();
  m_barrier = std::max(since, m_barrier);
  for (auto& [ns, f] : m_pending)
    if (ns >= since && f.revision == 1)
      Cancel(f, "anchor-invalidated");
}

void Measurement::LostRegistration()
{
  m_early.clear();
  Invalidate(0);
  m_barrier = m_latest;
}

void Measurement::Push(Exposure f)
{
  const auto ns = f.stamp;
  if (f.clock.generation != m_lifetimeEpoch)
  {
    Expire(true);
    m_generation = f.clock.wall;
    m_lifetimeEpoch = f.clock.generation;
    if (m_latest)
      m_early.clear();
    m_latest = m_sequence = m_barrier = 0;
    Invalidate(0);
  }
  if (ns <= m_latest || f.clock.sequence <= m_sequence)
    return;
  // Use the reported interval so a missed callback at either rate breaks
  // continuity even if AVFoundation did not report the dropped frame
  const bool gap = f.clock.duration > 0 && (ns - m_latest) > 1.5 * f.clock.duration;
  f.continuous =
      m_sequence && !gap && f.clock.sequence == m_sequence + 1 && m_calibration == f.calibration;
  if (!f.continuous)
  {
    Expire(true);
    Invalidate(ns);
  }
  m_calibration = f.calibration;
  m_sequence = f.clock.sequence;
  m_latest = ns;
  Expire();
  if (f.image.type() != CV_8UC1 || f.image.size() != cv::Size(1920, 1620) ||
      !Digest(f.calibration) || !cv::checkRange(f.lens.k) || !cv::checkRange(f.lens.d) ||
      !(f.lens.k(0, 0) >= 100 && f.lens.k(1, 1) >= 100))
  {
    Invalidate(ns);
    Send(f, "rejected", "format-or-calibration");
    return;
  }
  if (m_wall() < ns || m_wall() - ns >= horizon)
  {
    Cancel(f, "late");
    return;
  }
  if (auto row = m_early.find(ns); row != m_early.end())
  {
    Resolve(f, row->second);
    m_early.erase(row);
    return;
  }
  if (m_pending.size() >= 8)
  {
    Cancel(m_pending.begin()->second, "capacity");
    m_pending.erase(m_pending.begin());
  }
  auto& frame = m_pending.emplace(ns, std::move(f)).first->second;
  if (!m_anchor || ns <= m_anchor->exposure)
    return;
  const auto start = Tick(), cpu = CpuNs();
  frame.previewStart = start;
  auto held = m_epoch->Project(ns, frame.lens, frame.image.rowRange(0, 1080), frame.flow);
  if (!held)
  {
    frame.previewEnd = Tick();
    frame.previewCpu = CpuNs() - cpu;
    if (frame.flow >= 0)
      Invalidate(ns);
    return;
  }
  OpticalEvent e;
  e.ns = ns;
  e.source = 16;
  e.provisional = true;
  frame.searched = true;
  m_vision.Measure(e, *held, frame.image);
  frame.previewEnd = Tick();
  frame.previewCpu = CpuNs() - cpu;
  if (e.count && m_wall() - ns < horizon)
    Send(frame, "provisional", "held", &*m_anchor, &*held, e, start, cpu);
}

void Measurement::Register(const std::string& row, int64_t received)
{
  RegistrationGate gate;
  auto fix = gate.Add(row, "desk", received);
  if (!fix || fix->support < 0 || !fix->movable || fix->revision <= 0 || fix->published <= 0)
  {
    LostRegistration();
    return;
  }
  Expire();
  const auto ns = fix->exposure;
  // Lost or delayed pixels cannot hide a reset, motion or a negative row
  if (!m_pending.contains(ns) &&
      (!RegistrationGate::Independent(*fix) || fix->reset || fix->moving ||
       (m_anchor &&
        (fix->generation != m_anchor->generation || fix->revision != m_anchor->revision))))
    Invalidate(ns);
  auto it = m_pending.find(ns);
  if (it != m_pending.end())
  {
    auto f = std::move(it->second);
    m_pending.erase(it);
    Resolve(f, *fix);
  }
  else if (ns > m_latest && ns <= received && received - ns < horizon)
  {
    m_early.emplace(ns, *fix);
    if (m_early.size() > 8)
      m_early.erase(m_early.begin());
  }
}

void Measurement::Resolve(Exposure& f, const Fix& fix)
{
  const auto ns = f.stamp;
  const auto start = Tick(), cpu = CpuNs();
  const bool independent =
      RegistrationGate::Independent(fix) && cv::checkRange(fix.camera->covariance);
  if (!independent || fix.reset || fix.moving ||
      (m_anchor && (fix.generation != m_anchor->generation || fix.revision != m_anchor->revision)))
    Invalidate(ns);
  if (!independent)
  {
    if (f.revision < 2)
      Send(f, f.revision ? "retract" : "unsupported", "registration", &fix);
    return;
  }
  auto lens = f.lens;
  lens.optical = fix.camera->pose.inv();
  lens.covariance = fix.camera->covariance;
  for (int i = 0; i < 6; ++i)
    if (!(lens.covariance(i, i) > 0))
    {
      Invalidate(ns);
      Cancel(f, "covariance");
      return;
    }
  OpticalEvent e;
  e.ns = ns;
  e.source = 16;
  m_vision.Measure(e, lens, f.image);
  Send(f, e.count ? "observed" : "missing", "independent", &fix, &lens, e, start, cpu);
  if (!fix.moving && !fix.reset && ns >= m_barrier && ns > m_epoch->Stamp())
  {
    m_epoch->Observe(ns, lens, f.image.rowRange(0, 1080), true);
    m_anchor = fix;
  }
}
} // namespace OASIS::Camera::Desk
