// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "evidence.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string_view>

#include <nlohmann/json.hpp>

namespace station::travel::review
{
namespace
{
#include "calibration.inc"
using Json = nlohmann::json;
static_assert(std::atomic<int64_t>::is_always_lock_free);
static_assert(std::atomic<bool>::is_always_lock_free);

template<size_t N>
bool valid(const std::array<char, N>& a)
{
  return std::all_of(a.begin(), a.end(),
                     [](char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); }) &&
         std::any_of(a.begin(), a.end(), [](char c) { return c != '0'; });
}

Registration checked(const Registration& b)
{
  if (!valid(b.boot) || !valid(b.publisher) || !valid(b.camera) || !valid(b.survey) ||
      !valid(b.mount) || !valid(b.track) || b.generation <= 0 || b.first_ns <= 0 ||
      b.last_ns < b.first_ns || std::string_view(b.parent.data(), b.parent.size()) != registration)
    throw std::invalid_argument("Missing Station travel registration or unpinned parent");
  return b;
}

bool matches(const Registration& b, const Witness& w, int64_t now)
{
  const auto& r = w.basis;
  return r.boot == b.boot && r.publisher == b.publisher && r.generation == b.generation &&
         r.camera == b.camera && r.parent == b.parent && r.survey == b.survey &&
         r.mount == b.mount && r.track == b.track && r.first_ns == b.first_ns &&
         r.last_ns == b.last_ns && w.ordinal > 0 && w.sequence >= 0 && w.sensor_ns > 0 &&
         w.exposure_ns > b.last_ns && w.received_ns >= w.exposure_ns && w.received_ns <= now &&
         now < w.expires_ns && w.stationary && w.rails_valid && valid(w.support) &&
         w.rail_error_px >= 0 && std::isfinite(w.rail_error_px);
}

template<size_t N>
std::string hex(const std::array<char, N>& a)
{
  return {a.begin(), a.end()};
}

Json reference(const Registration& b)
{
  return {{"boot", hex(b.boot)},     {"writer", hex(b.publisher)}, {"generation", b.generation},
          {"camera", hex(b.camera)}, {"parent", hex(b.parent)},    {"survey", hex(b.survey)},
          {"mount", hex(b.mount)},   {"track", hex(b.track)},      {"first_ns", b.first_ns},
          {"last_ns", b.last_ns}};
}

Json witness(const Witness& w)
{
  return {{"sequence", w.sequence},           {"ordinal", w.ordinal},
          {"sensor_ns", w.sensor_ns},         {"exposure_ns", w.exposure_ns},
          {"received_ns", w.received_ns},     {"expires_ns", w.expires_ns},
          {"stationary", w.stationary},       {"rails_valid", w.rails_valid},
          {"rail_error_px", w.rail_error_px}, {"support", hex(w.support)}};
}

Json panel(const Exposure& e, const Observation& p)
{
  return {{"u_px", p.u},
          {"v_px", p.v},
          {"side_m", p.side_m},
          {"contact_m", p.s_m},
          {"placement_m", p.placement_m},
          {"grid_median_px", p.median_px},
          {"grid_worst_px", p.worst_px},
          {"contrast", p.contrast},
          {"exposure_us", e.exposure_us},
          {"ready_mono_ns", e.ready_ns},
          {"crop", {e.crop_x, e.crop_y, e.crop_w, e.crop_h}},
          {"dropped", e.dropped},
          {"failed", e.failed}};
}

// Retain the raw source observations without repeating image analysis.
// Both ends must report the same crop, overrun counters and validity.
bool panelFields(const Json& p)
{
  for (const auto* field : {"u_px", "v_px", "side_m", "contact_m", "placement_m", "grid_median_px",
                            "grid_worst_px", "contrast"})
    if (!std::isfinite(p.at(field).get<double>()))
      return false;
  const auto& crop = p.at("crop");
  if (!crop.is_array() || crop.size() != 4)
    return false;
  for (const auto& value : crop)
    if (!value.is_number_unsigned())
      return false;
  return p.size() == 13 && p.at("exposure_us").is_number_unsigned() && p.at("exposure_us") > 0 &&
         p.at("ready_mono_ns").is_number_unsigned() && p.at("dropped").is_number_unsigned() &&
         p.at("failed").is_number_unsigned() && crop[2] > 0 && crop[3] > 0;
}

// One process-local handle per immutable binding, never truncated from a digest
int64_t allocate()
{
  static std::atomic<int64_t> next{1};
  const auto id = next.fetch_add(1);
  if (id <= 0)
    throw std::overflow_error("Travel session counter exhausted");
  return id;
}

constexpr char schema[] = "oasis.station.travel.review/1";
} // namespace

Session::Session(const Registration& r) : basis(checked(r)), alias(allocate())
{
}

void Session::retire() noexcept
{
  epoch.store(0);
}

bool Session::offer(const Image& image,
                    const Observation& p,
                    const Witness* proof,
                    int64_t now) noexcept
{
  // Only the producer calls offer and retire. Every missed or unsupported
  // frame invalidates the slot even if a worker has already picked it up.
  const auto version = epoch.load();
  if (!version)
    return false;
  const auto& e = image.e;
  const bool advanced = e.header_ns > high;
  high = std::max(high, e.header_ns);
  if (!ready.load(std::memory_order_acquire) && advanced && proof && matches(basis, *proof, now) &&
      e.generation == basis.generation && proof->sequence == e.sequence &&
      proof->ordinal == e.ordinal && proof->exposure_ns == e.header_ns &&
      proof->sensor_ns == e.sensor_ns && std::isfinite(p.placement_m) && p.placement_m >= 0 &&
      std::isfinite(p.contrast))
  {
    if (auto s = crop(image, p, alias))
    {
      slot = {*s, *proof, version};
      ready.store(true, std::memory_order_release);
      return true;
    }
  }
  epoch.store(version == std::numeric_limits<int64_t>::max() ? 0 : version + 1);
  return false;
}

std::string Session::poll(int64_t now)
{
  if (!ready.load(std::memory_order_acquire))
    return {};
  const Entry frame = slot;
  ready.store(false, std::memory_order_release);
  if (frame.revision != epoch.load() || !matches(basis, frame.proof, now))
  {
    prior.reset();
    tracker = {};
    return {};
  }
  if (consumed != frame.revision || !prior || !matches(basis, *prior, now))
  {
    prior.reset();
    tracker = {};
  }
  consumed = frame.revision;
  const auto first = prior;
  prior = frame.proof;
  const auto motion = tracker.update(frame.sample);
  if (!first || !motion || first->exposure_ns != motion->from.header_ns ||
      frame.proof.exposure_ns != motion->to.header_ns)
    return {};
  const auto& m = *motion;
  Json row = {{"schema", schema},
              {"registration", reference(basis)},
              {"from", witness(*first)},
              {"to", witness(frame.proof)},
              {"first_panel", panel(m.from, m.previous)},
              {"last_panel", panel(m.to, m.current)},
              {"features", m.features},
              {"dx_px", m.dx_px},
              {"scatter_m", m.scatter_m},
              {"dt_s", m.dt_s},
              {"displacement_m", m.displacement_m},
              {"velocity_mps", m.velocity_mps},
              {"conditional_scale_matrix", m.scale_matrix},
              {"absolute_covariance", nullptr}};
  auto bytes = row.dump();
  return epoch.load() == frame.revision ? bytes : std::string{};
}

Receiver::Receiver(const Registration& r) : basis(checked(r))
{
}

std::string Receiver::read(
    const std::string& wire, const Witness& a, const Witness& b, int64_t received, int64_t now)
{
  // Fixed schema with at most 32 tracks. Bound parsing before allocation.
  if (retired || wire.empty() || wire.size() > 16384 || received > now ||
      received < b.received_ns || !matches(basis, a, now) || !matches(basis, b, now) ||
      b.sequence - a.sequence != 1 || b.ordinal - a.ordinal != 1 || b.sensor_ns <= a.sensor_ns ||
      b.sensor_ns - a.sensor_ns > 100000000 || b.exposure_ns <= a.exposure_ns ||
      b.exposure_ns <= last || a.received_ns > b.received_ns)
    return {};
  try
  {
    auto row = Json::parse(wire);
    // JSON numeric equality can convert a 64-bit nanosecond stamp to
    // double. Compare the exact typed fields in canonical key order.
    if (row.size() != 14 || row.at("schema") != schema ||
        row.at("registration").dump() != reference(basis).dump() ||
        row.at("from").dump() != witness(a).dump() || row.at("to").dump() != witness(b).dump() ||
        !row.at("absolute_covariance").is_null())
      return {};
    const auto& left = row.at("first_panel");
    const auto& right = row.at("last_panel");
    if (!panelFields(left) || !panelFields(right) || left.at("crop") != right.at("crop") ||
        left.at("failed") != right.at("failed") || left.at("dropped") != right.at("dropped") ||
        !std::isfinite(row.at("dx_px").get<double>()) || !(row.at("scatter_m").get<double>() >= 0))
      return {};
    const auto& features = row.at("features");
    if (!features.is_array() || features.size() < 4 || features.size() > 32)
      return {};
    for (const auto& track : features)
    {
      if (!track.is_array() || track.size() != 6)
        return {};
      for (const auto& x : track)
        if (!x.is_number() || !std::isfinite(x.get<double>()))
          return {};
    }
    const double dt = (b.sensor_ns - a.sensor_ns) * 1e-9;
    const double ds = row.at("displacement_m").get<double>();
    const auto& q = row.at("conditional_scale_matrix");
    if (!q.is_array() || q.size() != 4)
      return {};
    const double s = q[0].get<double>();
    if (!(s > 0) || !std::isfinite(s) || !std::isfinite(ds) || row.at("dt_s") != dt ||
        row.at("velocity_mps") != ds / dt || q != Json::array({s, s / dt, s / dt, s / (dt * dt)}))
      return {};
    row["consumer_received_ns"] = received;
    row["consumer_used_ns"] = now;
    last = b.exposure_ns;
    return row.dump();
  }
  catch (const Json::exception&)
  {
    return {};
  }
}
} // namespace station::travel::review
