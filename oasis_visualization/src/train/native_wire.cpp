/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "native_wire.hpp"

#include "station_shadow.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

#include <nlohmann/json.hpp>
#include <openssl/evp.h>

namespace OASIS::TRAIN
{
namespace
{
using Json = nlohmann::json;
void Require(bool valid)
{
  if (!valid)
    throw std::invalid_argument("Invalid native contact");
}
uint64_t Integer(const Json& v)
{
  Require(v.is_number_unsigned());
  return v.get<uint64_t>();
}
int64_t Time(const Json& v)
{
  const auto t = Integer(v);
  Require(t && t <= INT64_MAX);
  return t;
}
double Number(const Json& v)
{
  Require(v.is_number() && std::isfinite(v.get<double>()));
  return v.get<double>();
}
std::string Id(const Json& v)
{
  auto s = v.get<std::string>();
  Require(!s.empty() && s.size() <= 128 && s.find('\0') == std::string::npos);
  return s;
}
std::string Digest(const Json& v)
{
  auto s = Id(v);
  Require(s.size() == 64 && s.find_first_not_of("0123456789abcdef") == std::string::npos);
  return s;
}
std::string Hash(std::string_view bytes)
{
  unsigned char data[EVP_MAX_MD_SIZE];
  unsigned size{};
  Require(EVP_Digest(bytes.data(), bytes.size(), data, &size, EVP_sha256(), nullptr) == 1 &&
          size == 32);
  constexpr auto hex = "0123456789abcdef";
  std::string key;
  for (unsigned i = 0; i < size; ++i)
  {
    key += hex[data[i] >> 4];
    key += hex[data[i] & 15];
  }
  return key;
}
std::shared_ptr<Strip> Corridor(const Json& wire)
{
  auto strip = std::make_shared<Strip>();
  if (wire.contains("corridor_u8"))
  {
    const auto& s = wire.at("corridor_u8").get_ref<const std::string&>();
    Require(
        !wire.contains("corridor") && !s.empty() && s.size() <= 8192 && s.size() % 4 == 0 &&
        s.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/") ==
            std::string::npos);
    std::vector<unsigned char> values(s.size() / 4 * 3);
    Require(EVP_DecodeBlock(values.data(), reinterpret_cast<const unsigned char*>(s.data()),
                            s.size()) == int(values.size()));
    for (size_t i = 0; i < values.size(); i += 3)
      strip->push_back({values[i] / 255., values[i + 1] / 255., values[i + 2] / 255.});
  }
  else
  {
    const auto& v = wire.at("corridor");
    Require(v.is_array() && !v.empty() && v.size() <= 6144 && v.size() % 3 == 0);
    for (const auto& value : v)
      Require(Number(value) >= 0 && Number(value) <= 1);
    for (size_t i = 0; i < v.size(); i += 3)
      strip->push_back({Number(v[i]), Number(v[i + 1]), Number(v[i + 2])});
  }
  return strip;
}
Json Parse(std::string_view bytes)
{
  Require(!bytes.empty() && bytes.size() <= 65536);
  std::vector<std::set<std::string>> keys;
  return Json::parse(bytes,
                     [&](int depth, Json::parse_event_t kind, Json& value)
                     {
                       Require(depth <= 16);
                       if (kind == Json::parse_event_t::object_start)
                         keys.emplace_back();
                       if (kind == Json::parse_event_t::key)
                         Require(keys.back().insert(value.get<std::string>()).second);
                       if (kind == Json::parse_event_t::object_end)
                         keys.pop_back();
                       return true;
                     });
}
bool Projection(const Json& j)
{
  const auto median = Number(j.at("grid_median_px")), worst = Number(j.at("grid_max_px"));
  const auto contrast = Number(j.at("grid_contrast"));
  Require(median >= 0 && worst >= median);
  // Station native panel.cpp limits in pixels and 8-bit intensity
  return median <= .8 && worst <= 2 && contrast >= 20;
}
StationGridCheck CheckGrid(const Json& j, int64_t receipt)
{
  Require(j.at("schema") == "oasis.station.optical/1" && j.at("camera") == "station" &&
          j.at("source") == "native" && Integer(j.at("revision")) == 1 && j.at("parent").is_null());
  Digest(j.at("calibration"));
  Id(j.at("detector"));
  Time(j.at("generation"));
  Time(j.at("sensor_ns"));
  Integer(j.at("sequence"));
  const auto t = Time(j.at("exposure_ns")), done = Time(j.at("done_ns"));
  Require(t <= done && done <= receipt && receipt - t <= 3'000'000'000LL);
  const bool aligned = Projection(j);
  Require((Id(j.at("status")) == "grid") != aligned);
  return {t, aligned};
}

NativeContact Contact(const Json& j,
                      std::string_view bytes,
                      uint8_t mask,
                      const std::string& writer,
                      int64_t receipt,
                      bool diagnostic = false);
} // namespace

StationGridCheck ReadStationGrid(std::string_view bytes, int64_t receipt)
{
  return CheckGrid(Parse(bytes), receipt);
}

StationRecord ReadStationRecord(std::string_view bytes,
                                const std::string& writer,
                                int64_t receiptUnix,
                                const StationBinding& binding)
{
  const auto j = Parse(bytes);
  StationRecord out;
  out.session = binding.session;
  auto& u = out.row;
  const auto status = Id(j.at("status"));
  auto contact = Contact(j, bytes, 1, writer, receiptUnix, true);
  Require(contact.clocksOrdered);
  u = std::move(contact.update);
  out.raw = bytes;
  out.detector = Id(j.at("detector"));
  out.reason = status;
  if (j.contains("candidates"))
    out.candidates = Integer(j.at("candidates"));
  if (j.contains("stripes"))
    out.stripes = Integer(j.at("stripes"));
  if (status == "format" || u.withdrawn)
    return out;
  Require(j.contains("candidates") && j.contains("stripes") && out.stripes <= out.candidates);
  if (u.revision == 1)
    out.grid = CheckGrid(j, receiptUnix).aligned ? LOCALIZATION::Grid::Aligned
                                                 : LOCALIZATION::Grid::Conflict;
  else
    out.grid = Projection(j) ? LOCALIZATION::Grid::Aligned : LOCALIZATION::Grid::Conflict;
  if (status != "observed" || !j.at("support").get<bool>() || out.stripes != 1 || !out.candidates ||
      out.grid != LOCALIZATION::Grid::Aligned)
  {
    if (status == "observed")
      out.reason = "support";
    return out;
  }

  // The production receiver never opts into replay evidence. A metric
  // extension needs a separate, independently pinned origin and model.
  out.reason = "missing-registration-reference-mode-variance-shared-timing";
  const bool replay = j.contains("replay_contact");
  if (replay && !binding.replay)
  {
    out.reason = "replay";
    return out;
  }
  if (!replay && !j.contains("metric_contact"))
    return out;
  Require(!replay || !j.contains("metric_contact"));
  const auto& c = j.at(replay ? "replay_contact" : "metric_contact");
  if (!replay)
  {
    out.reason = "origin";
    if (binding.origin.empty() || u.epoch != binding.camera || out.detector != binding.detector ||
        Digest(c.at("origin")) != binding.origin || c.at("map") != binding.map ||
        Integer(c.at("room")) != binding.room || Integer(c.at("mount")) != binding.mount ||
        c.at("lens") != binding.lens || c.at("crop") != binding.crop ||
        c.at("pixels") != binding.pixels || Time(c.at("support_ns")) != u.event.ns ||
        !c.at("rail_valid").get<bool>() || !c.at("motion_qualified").get<bool>() ||
        out.candidates != 1)
      return out;
  }
  out.reason = "registration";
  if (Digest(c.at("registration")) != binding.model ||
      c.at("reference") != "rear-J0-positive-left-m" || c.at("clock") != binding.clock ||
      c.at("stock") != binding.stock || c.at("survey") != binding.survey ||
      !c.at("qualified").get<bool>() || !j.at("continuous").get<bool>())
    return out;
  const double x = Number(c.at("rear_m"));
  const double variance = Number(j.at("variance_m2"));
  const double shared = Number(j.at("shared_m"));
  const double scale = Number(c.at("scale_m"));
  const auto& factors = c.at("shared_factors_m");
  Require(variance > 0 && shared >= 0 && scale > 0 && Number(j.at("timing_sd_ns")) >= 0 &&
          Time(j.at("aperture_ns")) && factors.is_array() && factors.size() == out.factors.size());
  double envelope{};
  for (size_t i = 0; i < out.factors.size(); ++i)
    envelope += std::abs(out.factors[i] = Number(factors.at(i)));
  // Keep the signed components for paired comparisons. The existing filter
  // carries a worst-aligned envelope, never diagonalized repeated samples.
  u.event.peaks[0] = {x, std::max(scale, std::sqrt(variance)), Number(c.at("score")),
                      std::max(shared, envelope), Number(c.at("fraction"))};
  Require(u.event.peaks[0].support > 0 && u.event.peaks[0].support <= 1);
  u.event.count = 1;
  u.event.provisional = true;
  u.withheld = false;
  out.reason.clear();
  return out;
}

NativeContact ReadContact(std::string_view bytes,
                          uint8_t mask,
                          const std::string& writer,
                          int64_t receipt)
{
  return Contact(Parse(bytes), bytes, mask, writer, receipt);
}

namespace
{
NativeContact Contact(const Json& j,
                      std::string_view bytes,
                      uint8_t mask,
                      const std::string& writer,
                      int64_t receipt,
                      bool diagnostic)
{
  Require(!writer.empty() && receipt > 0);
  const auto source = j.contains("source_id") ? Integer(j.at("source_id")) : 1;
  Require((source == 1 || source == 2 || source == 8 || source == 16) && (source & mask) &&
          (!j.contains("source_bit") || Integer(j.at("source_bit")) == source));
  const std::string camera = source == 1 ? "station" : source == 16 ? "desk" : "hallway";
  Require(j.at("camera") == camera && j.at("schema") == "oasis." + camera + ".optical/1" &&
          j.at("source") == "native" &&
          (!j.contains("received_ns") || j.at("received_ns").is_null()));
  NativeContact out;
  auto& u = out.update;
  auto& e = u.event;
  e.source = source;
  e.ns = Time(j.at("exposure_ns"));
  e.receipt = receipt;
  e.done = Time(j.at("done_ns"));
  e.ready = receipt;
  Require(e.done >= e.ns && e.ns <= receipt && receipt - e.ns <= 3000000000LL);
  out.clocksOrdered = e.done <= receipt;
  u.epoch = {Integer(j.at("generation")), Digest(j.at("calibration")), writer};
  u.sequence = Integer(j.at("sequence"));
  u.sensorNs = Time(j.at("sensor_ns"));
  const auto revision = Integer(j.at("revision"));
  Require(revision > 0 && revision <= UINT32_MAX);
  u.revision = revision;
  u.digest = Hash(bytes);
  if (revision == 1)
    Require(j.at("parent").is_null());
  else
    u.parent = Digest(j.at("parent"));
  const auto status = Id(j.at("status"));
  u.withdrawn = status == "retract" || status == "rejected" || status == "unsupported";
  const bool preview = status == "provisional";
  const bool missing = status == "missing" || status == "miss";
  Require(u.withdrawn || preview || missing || status == "observed" || status == "ambiguous" ||
          (diagnostic && source == 1 && (status == "grid" || status == "format")));
  if (source == 1)
  {
    // v1 Station reports a direct scalar but no conditional search
    // scale, geometry hash or shared allowance. Keep legacy authority.
    u.withheld = true;
    return out;
  }
  const bool desk = source == 16;
  const bool depth = source == 8;
  Require(j.at("clock") == (desk ? "CMTime-host/Unix" : "ROS Unix SDK acquisition") &&
          j.at("detector") == (desk ? "Vision.Panel/1" : "2i2-hallway-1"));
  if (!desk)
    Require(j.at("frame") == "T0" && j.at("sensor") == (depth ? "depth" : "color") &&
            u.sensorNs == e.ns);
  u.epoch.publisher += "/" + Id(j.at("publisher"));
  out.geometry = Digest(j.at("geometry_sha256"));
  out.survey = Digest(j.at("track_sha256"));
  const auto& reg = j.at("registration");
  if (u.withdrawn || reg.at("valid") != true)
  {
    u.withdrawn = true;
    return out;
  }
  out.registration = Id(reg.at("id"));
  const auto support = Time(reg.at("support_ns"));
  out.supportNs = support;
  const auto age = Integer(reg.at("age_ns"));
  Require(support <= e.ns && uint64_t(e.ns - support) == age);
  const auto method = Id(reg.at("provenance"));
  e.provisional = preview;
  Require(!preview || receipt - e.ns <= 250000000);
  if (desk)
  {
    Require(preview ? method == "Precision+static-LK" && age <= 250000000
                    : method == "Precision" && !age);
  }
  else
  {
    Require(!preview && reg.at("outcome") == "published" && reg.at("mount_state") == 2 &&
            (method == "measured" || method == "confirmed" || (depth && method == "held")) &&
            age <= (depth ? 135000000 : 0));
  }
  const auto& peaks = j.at("candidates");
  Require(peaks.is_array() && peaks.size() <= 2 && missing == peaks.empty() &&
          j.at("support") == !missing && (!preview || desk));
  if (depth)
  {
    out.background = Digest(j.at("background_sha256"));
    e.corridor = Corridor(j);
    // Occupancy without valid, registered reference volume is retained
    // for comparison only. It cannot veto RGB or imply absence.
    if (j.at("changed_available") != true || Integer(j.at("background_pose_ns")) == 0 || missing)
    {
      u.withheld = true;
      return out;
    }
  }
  else
    Require(!j.contains("corridor") && !j.contains("corridor_u8"));
  out.varianceReported = true;
  for (const auto& c : peaks)
  {
    auto& p = e.peaks[e.count++];
    p = {Number(c.at("s_m")), Number(c.at("scale_m")), Number(c.at("score")),
         Number(c.at("shared_m")), Number(c.at("support"))};
    Require(p.scale > 0 && p.scale <= .18 && p.shared >= 0 && p.shared <= .36 && p.support >= 0 &&
            (depth || p.support <= 1) && std::abs(p.s) < 100);
    if (!desk)
      Require(c.at("common_id") == out.registration);
    if (c.at("variance_m2").is_null())
    {
      // Vision.Panel/1 reuses the same conditional search scales as
      // Vision::Measure. Neither scale is a calibrated independent SD.
      Require(desk && (p.scale == .013 || p.scale == .032));
      out.varianceReported = false;
    }
    else
    {
      const double variance = Number(c.at("variance_m2"));
      Require(variance > 0 && variance <= .18 * .18);
      p.scale = std::max(p.scale, std::sqrt(variance));
    }
  }
  return out;
}

} // namespace

bool NativeLifetime::Admit(const NativeUpdate& row)
{
  if (epoch != row.epoch)
  {
    if (row.revision != 1 || row.event.ns <= latest ||
        (!epoch.publisher.empty() && row.epoch.generation <= epoch.generation))
      return false;
    epoch = row.epoch;
  }
  latest = std::max(latest, row.event.ns);
  return true;
}
} // namespace OASIS::TRAIN
