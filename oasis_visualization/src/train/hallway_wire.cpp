/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "hallway_wire.hpp"

#include <nlohmann/json.hpp>
#include <openssl/evp.h>

namespace OASIS::TRAIN
{
using Json = nlohmann::json;

std::string HallwayDigest(std::string_view bytes)
{
  unsigned char hash[EVP_MAX_MD_SIZE];
  unsigned int size{};
  if (!EVP_Digest(bytes.data(), bytes.size(), hash, &size, EVP_sha256(), nullptr))
    throw std::runtime_error("Hallway digest unavailable");
  const char* hex = "0123456789abcdef";
  std::string result;
  for (unsigned i = 0; i < size; ++i)
  {
    result += hex[hash[i] >> 4];
    result += hex[hash[i] & 15];
  }
  return result;
}

HallwayFix HallwayTrace(std::string_view json)
{
  const auto j = Json::parse(json);
  HallwayFix r;
  if (j.at("v") != 1 || j.at("frame") != "kinect2_rgb_optical_frame" || j.at("valid_stamp") != true)
    throw std::invalid_argument("Invalid registration trace");
  j.at("stamp_ns").get_to(r.ns);
  j.at("callback").get_to(r.callback);
  j.at("previous_ns").get_to(r.previous);
  j.at("support_ns").get_to(r.support);
  j.at("mount_state").get_to(r.state);
  j.at("predicted").get_to(r.predicted);
  j.at("outcome").get_to(r.outcome);
  j.at("accepted").get_to(r.accepted);
  j.at("callback_ns").get_to(r.entry);
  j.at("finished_ns").get_to(r.finished);
  return r;
}

namespace
{
Json Surface(const DepthSupport& s)
{
  return {{"rays", s.rays},
          {"hidden", s.hidden},
          {"missing", s.missing},
          {"foreground", s.foreground},
          {"emerging", s.emerging},
          {"inconsistent", s.inconsistent},
          {"static", s.staticMatch},
          {"unstable", s.unstable},
          {"unexpected", s.unexpected},
          {"roof", s.roof},
          {"side", s.side},
          {"end", s.end},
          {"residual_m", s.residual}};
}

void CorridorData(Json& j, const Strip& strip, bool compact)
{
  if (!compact)
  {
    auto& out = j["corridor"] = Json::array();
    for (const Slice& s : strip)
      for (double x : {s.match, s.blocked, s.coverage})
        out.push_back(x);
    return;
  }
  // Three unit fractions per sample make exactly four base64 characters
  std::vector<unsigned char> values;
  for (const Slice& s : strip)
    for (double x : {s.match, s.blocked, s.coverage})
      values.push_back(static_cast<unsigned char>(std::lround(x * 255)));
  std::string text(4 * strip.size() + 1, '\0');
  const int n =
      EVP_EncodeBlock(reinterpret_cast<unsigned char*>(text.data()), values.data(), values.size());
  text.resize(n);
  j["corridor_u8"] = text;
}
} // namespace

std::string HallwayPayload(const Scene& scene,
                           const HallwayStream& stream,
                           const HallwayRow& row,
                           int64_t publication,
                           const std::string& parent)
{
  if (row.replacement != !parent.empty())
    throw std::invalid_argument("Missing or spurious Hallway parent");
  const auto& lens = row.lens;
  const auto& f = row.fix;
  const auto& result = row.sample;
  const auto& e = result.event;
  const bool valid = row.valid && row.rejection.empty();
  const bool supported = valid && e.count > 0;
  if (row.provisional && !supported)
    throw std::invalid_argument("A provisional measurement requires a peak");
  const char* status = !valid            ? (row.replacement ? "retract" : "rejected")
                       : row.provisional ? "provisional"
                       : supported       ? "observed"
                                         : "missing";
  const auto id = "hallway/" + std::to_string(f.support);
  const Json intrinsics = {{"K", lens.k.val},
                           {"D", lens.d.val},
                           {"width", stream.depth ? 960 : 1920},
                           {"height", stream.depth ? 540 : 1080}};
  const Json registration = {
      {"id", id},
      {"valid", valid},
      {"confidence", nullptr},
      {"pose_ns", f.ns},
      {"closing_ns", row.closing},
      {"support_ns", f.support},
      {"age_ns", f.support > 0 ? std::max<int64_t>(0, row.ns - f.support) : 0},
      {"provenance", !valid                ? "unsupported"
                     : f.predicted         ? "prediction"
                     : f.ns != row.ns      ? "held"
                     : f.support != row.ns ? "confirmed"
                                           : "measured"},
      {"outcome", f.outcome},
      {"mount_state", f.state},
      {"callback", f.callback},
      {"accepted", f.accepted},
      {"callback_ns", f.entry},
      {"finished_ns", f.finished}};
  Json j = {{"schema", "oasis.hallway.optical/1"},
            {"source", "native"},
            {"source_id", stream.depth ? 8 : 2},
            {"camera", "hallway"},
            {"sensor", stream.depth ? "depth" : "color"},
            {"generation", stream.generation},
            {"publisher", std::string(stream.depth ? "nas/depth/" : "nas/color/") +
                              std::to_string(stream.generation)},
            {"sensor_ns", row.ns},
            {"exposure_ns", row.ns},
            {"clock", "ROS Unix SDK acquisition"},
            {"sequence", row.sequence},
            {"revision", row.replacement ? 2 : 1},
            {"parent", parent.empty() ? Json(nullptr) : Json(parent)},
            {"continuous", false},
            {"calibration", HallwayDigest(intrinsics.dump())},
            {"geometry_sha256", stream.geometry},
            {"track_sha256", stream.track},
            {"detector", "2i2-hallway-1"},
            {"registration", registration},
            {"intrinsics", intrinsics},
            {"timing_sd_ns", nullptr},
            {"aperture_ns", nullptr},
            {"receipt_local_ns", row.receipt},
            {"available_mono_ns", row.available},
            {"start_mono_ns", row.start},
            {"done_mono_ns", row.end},
            {"thread_cpu_ns", row.cpu},
            {"done_ns", row.done},
            {"publication_ns", publication},
            {"status", status},
            {"support", supported},
            {"dropped", row.dropped},
            {"reason", valid ? result.reason : row.rejection},
            {"candidates", Json::array()},
            {"frame", "T0"},
            {"uncertainty",
             "conditional search scales, common pose/survey/vehicle, unresolved clock and scale"}};
  if (valid)
  {
    j["registration"]["covariance"] = lens.covariance.val;
    j["registration"]["optical_from_T0"] = lens.optical.matrix.val;
    auto peak = [&](const Peak& p)
    {
      const auto pose = scene.Pose(p.s);
      // Project the same panel centre as the detector, in metres
      const auto uv = lens.Pixel(pose * cv::Vec3d(.079, 0, .080));
      const auto cov = scene.Covariance(p.s, true);
      Json corners = Json::array();
      // Side faces of the production 160 by 32 mm body, 41 to 120 mm high
      for (double y : {-.016, .016})
        for (double x : {-.001, .159})
          for (double z : {.041, .120})
          {
            const auto q = lens.Pixel(pose * cv::Vec3d(x, y, z));
            corners.push_back({q.x, q.y});
          }
      return Json{{"s_m", p.s},           {"score", p.score},
                  {"scale_m", p.scale},   {"support", p.support},
                  {"shared_m", p.shared}, {"variance_m2", p.scale * p.scale},
                  {"common_id", id},      {"u_px", uv.x},
                  {"v_px", uv.y},         {"survey_covariance_m2", cov.val},
                  {"body_px", corners}};
    };
    for (int i = 0; i < e.count; ++i)
    {
      auto c = peak(e.peaks[i]);
      if (stream.depth)
        c["surface"] = Surface(i ? result.hybrid.rival.support : result.hybrid.first.support);
      else
        c["xy_bgr"] = result.stripes[i];
      j["candidates"].push_back(c);
    }
    if (stream.depth)
    {
      j["background_sha256"] = stream.background;
      j["background_pose_ns"] = row.backgroundPose;
      j["changed_available"] = result.changed;
      j["volume"] = Json::array();
      for (int i = 0; i < result.count; ++i)
        j["volume"].push_back(peak(result.volume[i]));
      if (e.corridor)
        CorridorData(j, *e.corridor, stream.compact);
    }
  }
  auto wire = j.dump();
  if (wire.size() > 65536)
    throw std::length_error("Oversize Hallway measurement");
  return wire;
}
} // namespace OASIS::TRAIN
