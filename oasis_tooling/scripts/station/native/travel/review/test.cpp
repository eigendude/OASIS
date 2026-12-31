// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "evidence.hpp"

#include <iostream>
#include <random>
#include <stdexcept>

#include <nlohmann/json.hpp>

using namespace station;
using namespace station::travel::review;

namespace
{
#include "calibration.inc"
void check(bool condition)
{
  if (!condition)
    throw std::runtime_error("Travel evidence assertion failed");
}

Registration fixture()
{
  Registration b{};
  b.boot.fill('a');
  b.publisher.fill('b');
  b.generation = 1;
  b.camera.fill('c');
  std::memcpy(b.parent.data(), registration, b.parent.size());
  b.survey.fill('d');
  b.mount.fill('e');
  b.track.fill('f');
  b.first_ns = 100;
  b.last_ns = 200;
  return b;
}

// Synthetic fixture only. Frame times are ROS nanoseconds and sensor ns.
struct Frame
{
  Image image{};
  Observation panel{};
  Witness w{};
  Frame(int id, int shift)
  {
    w.basis = fixture();
    auto& e = image.e;
    e.generation = e.version = 1;
    w.sequence = e.sequence = w.ordinal = e.ordinal = id;
    w.sensor_ns = e.sensor_ns = 1000000000LL + 40000000LL * id;
    w.exposure_ns = e.header_ns = 1798690000000000000LL + e.sensor_ns;
    w.received_ns = e.header_ns + 10000;
    w.expires_ns = e.header_ns + 100000000;
    w.stationary = w.rails_valid = true;
    w.rail_error_px = .35;
    w.support.fill('8');
    e.exposure_us = 3000;
    e.cols = e.crop_w = width;
    e.rows = e.crop_h = height;
    e.format = int(Format::Bt601Full);
    panel.reason = Reason::Observed;
    panel.stripes = 1;
    panel.contrast = 70;
    std::memcpy(panel.registration, registration, sizeof registration);
    panel.u = 320 + shift;
    panel.v = 300 + panel_shift_px;
    panel.side_m = (track_y_mm + 12) * .001;
    panel.s_m = .2 - shift * .00052;
    panel.placement_m = placement_estimate_m[0];
    std::mt19937 noise(13);
    for (int y = 248; y < 340; ++y)
      for (int x = 245; x < 340; ++x)
        image.pixels[(y + panel_shift_px) * width + x + shift] = noise() % 256;
  }
  bool offer(Session& s) const { return s.offer(image, panel, &w, w.received_ns); }
};
} // namespace

int main(int argc, char**)
{
  Frame a(1, 0), b(2, 3), c(3, 5);
  const auto t = b.w.received_ns + 100;
  Session source(fixture());
  check(a.offer(source) && source.poll(a.w.received_ns).empty());
  check(b.offer(source));
  const auto wire = source.poll(t);
  check(!wire.empty() && wire.size() <= 16384);
  Receiver sink(fixture());
  const auto row = sink.read(wire, a.w, b.w, t + 1, t + 2);
  check(!row.empty() && sink.read(wire, a.w, b.w, t + 1, t + 3).empty());
  if (argc == 2)
    std::cout << row << '\n';
  Receiver reject(fixture());
  check(reject.read(wire, a.w, b.w, t + 1, a.w.expires_ns).empty());
  check(reject.read(wire, a.w, b.w, t + 1, t).empty());
  check(reject.read(wire.substr(0, 200), a.w, b.w, t, t).empty());
  check(reject.read(std::string(16385, ' '), a.w, b.w, t, t).empty());
  auto malformed = nlohmann::json::parse(wire);
  malformed["to"]["exposure_ns"] = double(b.w.exposure_ns);
  check(reject.read(malformed.dump(), a.w, b.w, t, t).empty());
  malformed = nlohmann::json::parse(wire);
  malformed.erase("first_panel");
  check(reject.read(malformed.dump(), a.w, b.w, t, t).empty());
  malformed = nlohmann::json::parse(wire);
  malformed["conditional_scale_matrix"][1] = 0.;
  check(reject.read(malformed.dump(), a.w, b.w, t, t).empty());
  malformed = nlohmann::json::parse(wire);
  malformed["last_panel"]["dropped"] = 1;
  check(reject.read(malformed.dump(), a.w, b.w, t, t).empty());
  auto revoked = a.w;
  revoked.rails_valid = false;
  check(reject.read(wire, revoked, b.w, t, t).empty());
  for (int i = 0; i < 16; ++i)
  {
    auto bad = b.w;
    switch (i)
    {
      case 0:
        bad.stationary = false;
        break;
      case 1:
        bad.rails_valid = false;
        break;
      case 2:
        ++bad.exposure_ns;
        break;
      case 3:
        ++bad.sequence;
        break;
      case 4:
        ++bad.ordinal;
        break;
      case 5:
        ++bad.sensor_ns;
        break;
      case 6:
        ++bad.basis.generation;
        break;
      case 7:
        bad.basis.boot[0] = '1';
        break;
      case 8:
        bad.basis.publisher[0] = '1';
        break;
      case 9:
        bad.basis.parent[0] = 'x';
        break;
      case 10:
        bad.basis.track.back() = '1';
        break;
      case 11:
        bad.basis.mount.back() = '1';
        break;
      case 12:
        bad.basis.camera[0] = '1';
        break;
      case 13:
        bad.basis.survey[0] = '1';
        break;
      case 14:
        bad.support = {};
        break;
      case 15:
        bad.expires_ns = t - 100;
        break;
    }
    check(reject.read(wire, a.w, bad, t, t).empty());
    Session invalid(fixture());
    check(!invalid.offer(b.image, b.panel, &bad, t));
  }
  check(!source.offer(c.image, c.panel, nullptr, c.w.received_ns));
  Session stalled(fixture());
  check(a.offer(stalled) && stalled.poll(a.w.received_ns).empty() && b.offer(stalled));
  check(!c.offer(stalled) && stalled.poll(c.w.received_ns).empty());
  Session retired(fixture());
  check(a.offer(retired) && retired.poll(a.w.received_ns).empty() && b.offer(retired));
  retired.retire();
  check(retired.poll(t).empty() && !c.offer(retired));
  reject.retire();
  check(reject.read(wire, a.w, b.w, t, t).empty());
  Session expired(fixture());
  check(a.offer(expired) && expired.poll(a.w.received_ns).empty() && b.offer(expired));
  check(expired.poll(a.w.expires_ns).empty());
}
