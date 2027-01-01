/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "localization/camera.hpp"
#include "localization/station_features.hpp"
#include "ros/camera_history.hpp"
#include "ros/station_display.hpp"
#include "ros/station_result.hpp"
#include "train/station_diagnosis.hpp"
#include "train/station_queue.hpp"
#include "train/station_shadow.hpp"
#include "train/station_track.hpp"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>

using namespace OASIS::TRAIN;
using OASIS::LOCALIZATION::Grid;
using OASIS::LOCALIZATION::StationPose;
namespace
{
// Synthetic ledger, arbitrary monotonic ticks, real-sized integer epochs
using Json = nlohmann::json;
constexpr int64_t ns = 1798768664999787980;
const StationBinding binding{{9, std::string(64, 'a'), "writer"},
                             "test",
                             "sensor",
                             "video",
                             "K",
                             "crop",
                             "distorted",
                             "survey",
                             "map",
                             "yellow",
                             2,
                             3,
                             std::string(64, 'b'),
                             7,
                             true,
                             {}};
const StationFrame key{7, 74310, 11774758373000, ns, 50, 500};
Json Wire(StationFrame k = key)
{
  return {{"schema", "oasis.station.optical/1"},
          {"camera", "station"},
          {"source", "native"},
          {"exposure_ns", k.exposure},
          {"sequence", k.sequence},
          {"sensor_ns", k.sensor},
          {"detector", binding.detector},
          {"generation", 9},
          {"calibration", binding.camera.calibration},
          {"done_ns", k.exposure + 1},
          {"revision", 1},
          {"parent", nullptr},
          {"support", true},
          {"continuous", true},
          {"candidates", 1},
          {"stripes", 1},
          {"status", "observed"},
          {"grid_median_px", .2},
          {"grid_max_px", 1.},
          {"grid_contrast", 34},
          {"s_m", .28},
          {"aperture_ns", 7996000},
          {"timing_sd_ns", 100},
          {"variance_m2", .000004},
          {"shared_m", .002},
          {"replay_contact",
           {{"reference", "rear-J0-positive-left-m"},
            {"rear_m", .001},
            {"registration", binding.model},
            {"qualified", true},
            {"stock", binding.stock},
            {"clock", binding.clock},
            {"survey", binding.survey},
            {"scale_m", .001},
            {"shared_factors_m", {.002, -.002, 0, 0, 0, 0}},
            {"score", .96},
            {"fraction", 1.}}}};
}
StationRecord Read(Json j = Wire())
{
  return ReadStationRecord(j.dump(), "writer", j.at("done_ns").get<int64_t>() + 2, binding);
}
OpticalEvent PeakAt(int64_t t, uint8_t source, double x)
{
  OpticalEvent e;
  e.ns = t;
  e.source = source;
  e.count = 1;
  e.peaks[0] = {x, .002, .96, .003, 1};
  return e;
}
StationImage Image()
{
  return {key,
          ns,
          "video",
          std::string(64, 'e'),
          StationFinding::Measured,
          {StationPose::Measured, Grid::Conflict, ns, ns, ns + 1},
          true,
          true,
          true,
          PeakAt(ns, 1, -.001)};
}

TEST(StationReplay, ProductionAndV1StayIsolated)
{
  OpticalHistory production(10);
  StationShadow shadow(binding, production);
  auto v1 = Wire();
  v1.erase("replay_contact");
  EXPECT_TRUE(ReadContact(v1.dump(), 1, "writer", ns + 4).update.withheld);
  EXPECT_TRUE(Read(v1).row.withheld);
  v1["status"] = "grid";
  v1["grid_contrast"] = -101;
  v1["support"] = false;
  v1["s_m"] = nullptr;
  const auto rejected = Read(v1);
  EXPECT_EQ(rejected.raw, v1.dump());
  EXPECT_EQ(rejected.stripes, 1u);
  EXPECT_EQ(rejected.candidates, 1u);
  EXPECT_EQ(rejected.row.event.count, 0);
  EXPECT_THROW(ReadContact(v1.dump(), 1, "writer", ns + 4), std::invalid_argument);
  EXPECT_EQ(shadow.Native(key, rejected, 1).reason, "grid");
  EXPECT_TRUE(shadow.Decoded(Image(), 2).selected);
  EXPECT_EQ(shadow.Exact().Size(), 1u);
  EXPECT_FALSE(production.Insert(Read().row.event));
  EXPECT_EQ(production.Size(), 0u);
  EXPECT_TRUE(ReadContact(Wire().dump(), 1, "writer", ns + 4).update.withheld);
  v1["exposure_ns"] = double(ns);
  EXPECT_THROW(Read(v1), std::invalid_argument);
}

TEST(StationReplay, IndependentAssociationAndOneLikelihood)
{
  OpticalHistory control(10, {}, {}, false, true);
  StationShadow owner(binding, control);
  auto p = Read();
  EXPECT_DOUBLE_EQ(p.row.event.peaks[0].shared, .004);
  EXPECT_DOUBLE_EQ(p.row.event.peaks[0].scale, .002);
  ASSERT_TRUE(owner.Native(key, p, 1).selected);
  const auto early = owner.Combined().At(ns);
  ASSERT_TRUE(early);
  EXPECT_DOUBLE_EQ(early->mean[0], .001);
  EXPECT_FALSE(owner.Exact().At(ns));
  auto fragment = PeakAt(ns + 30000000, 2, 9.998);
  fragment.peaks[0].support = .5;
  owner.Other(fragment, 2);
  control.Insert(fragment);
  ASSERT_NE(owner.Exact().Find(fragment.ns, 2), nullptr);
  EXPECT_EQ(owner.Exact().Find(fragment.ns, 2)->selected, -1);
  auto rival = PeakAt(ns + 60000000, 4, .003);
  rival.count = 2;
  rival.peaks[1] = {4, .004, .97, .002, 1};
  owner.Other(rival, 3);
  control.Insert(rival);
  const auto exact = Image();
  EXPECT_EQ(owner.Decoded(exact, 4).reason, "replaced");
  ASSERT_TRUE(control.Insert(exact.event));
  for (const auto* history : {&owner.Exact(), &owner.Combined()})
  {
    ASSERT_EQ(history->Size(), control.Size());
    const auto a = history->At(rival.ns), b = control.At(rival.ns);
    ASSERT_TRUE(a && b);
    EXPECT_EQ(a->mean, b->mean);
    EXPECT_EQ(a->cov, b->cov);
    EXPECT_EQ(history->Find(rival.ns, 4)->selected, control.Find(rival.ns, 4)->selected);
  }
  EXPECT_EQ(owner.Native(key, p, 5).reason, "duplicate");
  EXPECT_EQ(owner.Decoded(exact, 6).reason, "duplicate");
  owner.Advance(501);
  EXPECT_EQ(owner.Combined().Size(), 3u);
  EXPECT_FALSE(owner.NativeOnly().Find(ns, 1));
}

TEST(StationReplay, NativeCannotDowngradeOrSupplyAMiss)
{
  StationShadow owner(binding, OpticalHistory(10));
  auto d = Image();
  d.stamp++;
  EXPECT_EQ(owner.Decoded(d, 1).reason, "video-binding");
  d = Image();
  d.event.count = 0;
  EXPECT_EQ(owner.Decoded(d, 2).reason, "unsupported");
  d.finding = StationFinding::VisibleMiss;
  d.fullSearch = false;
  EXPECT_EQ(owner.Decoded(d, 3).reason, "unsupported");
  d.fullSearch = true;
  d.camera.origin = StationPose::Rail;
  EXPECT_EQ(owner.Decoded(d, 4).reason, "mount");
  d.camera.origin = StationPose::Measured;
  EXPECT_EQ(owner.Decoded(d, 5).reason, "miss");
  EXPECT_EQ(owner.Native(key, Read(), 6).reason, "decoded-first");
  EXPECT_FALSE(owner.Combined().At(ns));
  EXPECT_TRUE(owner.NativeOnly().At(ns));
}

TEST(StationReplay, UnavailableExpiryAndStickyDisputes)
{
  StationShadow owner(binding, OpticalHistory(10));
  auto d = Image();
  d.finding = StationFinding::Unusable;
  auto packet = Read();
  owner.Native(key, packet, 1);
  owner.Decoded(d, 2);
  owner.Advance(50);
  EXPECT_TRUE(owner.Combined().Find(ns, 1));
  EXPECT_EQ(owner.Advance(51).reason, "expired");
  EXPECT_FALSE(owner.Combined().Find(ns, 1));
  EXPECT_TRUE(owner.Decoded(Image(), 52).selected);
  StationShadow denied(binding, OpticalHistory(10));
  denied.Native(key, packet, 1);
  d.finding = StationFinding::Disputed;
  EXPECT_EQ(denied.Decoded(d, 2).reason, "disputed");
  EXPECT_EQ(denied.Native(key, packet, 3).reason, "terminal");
  EXPECT_EQ(denied.Decoded(Image(), 4).reason, "terminal");
  EXPECT_FALSE(denied.Combined().At(ns));
  EXPECT_EQ(denied.Exact().Size(), 0u);
}

TEST(StationReplay, PinParentsSourcesAndDeadlines)
{
  StationShadow owner(binding, OpticalHistory(10));
  auto j = Wire();
  j["replay_contact"]["reference"] = "coupler";
  EXPECT_TRUE(Read(j).row.withheld);
  auto p = Read();
  owner.Native(key, p, 1);
  auto wrong = key;
  ++wrong.previewThrough;
  EXPECT_EQ(owner.Native(wrong, p, 2).reason, "identity");
  ++wrong.session;
  EXPECT_EQ(owner.Native(wrong, p, 3).reason, "epoch");
  j = Wire();
  j["revision"] = 2;
  j["parent"] = std::string(64, '0');
  j["status"] = "retract";
  EXPECT_EQ(owner.Native(key, Read(j), 4).reason, "parent");
  j["parent"] = p.row.digest;
  EXPECT_EQ(owner.Native(key, Read(j), 5).reason, "withdrawn");
  EXPECT_EQ(owner.Native(key, p, 6).reason, "terminal");
  EXPECT_FALSE(owner.Combined().At(ns));
  EXPECT_TRUE(owner.Decoded(Image(), 7).selected);
  StationShadow reset(binding, OpticalHistory(10));
  reset.Native(key, p, 9);
  EXPECT_EQ(reset.Advance(8).reason, "retired");
  EXPECT_EQ(reset.Native(key, p, 10).reason, "epoch");
  EXPECT_FALSE(reset.Combined().At(ns));
}

TEST(StationReplay, BackpressureAndEvictionNeverCommitAPreview)
{
  StationQueue<StationFrame, 1> work;
  ASSERT_TRUE(work.Offer(std::make_shared<StationFrame>(key)));
  EXPECT_FALSE(work.Offer(std::make_shared<StationFrame>(key)));
  EXPECT_EQ(work.Dropped(), 1u);
  StationShadow owner(binding, OpticalHistory(10));
  EXPECT_TRUE(owner.Native(key, Read(), 1).selected);
  EXPECT_TRUE(owner.Combined().At(ns));
  ASSERT_EQ(*work.Take(), key);
  for (int i = 1; i <= 475; i++)
  {
    auto miss = PeakAt(ns + i, 2, .1);
    miss.count = 0;
    owner.Other(miss, 2);
  }
  EXPECT_EQ(owner.Evicted(), 1u);
  EXPECT_FALSE(owner.Combined().At(ns + 475));
  EXPECT_EQ(owner.Native(key, Read(), 3).reason, "duplicate");
  owner.Other(PeakAt(ns + 3000000001, 2, .15), 4);
  EXPECT_EQ(owner.Decoded(Image(), 5).reason, "late");
}

TEST(StationReplay, CameraQueryAndSceneUseTheSameEvidence)
{
  using namespace OASIS::ROOM;
  using Camera = OASIS::ROOM::State;
  History history;
  Camera row;
  row.camera = "station";
  row.header.frame_id = BASE_FRAME;
  row.header.stamp = row.received = row.published = row.generation = row.map_revision =
      row.observation = rclcpp::Time(ns);
  row.valid_until = rclcpp::Time(ns + 135000000);
  row.pose.pose.orientation.w = 1;
  for (int i = 0; i < 6; i++)
    row.pose.covariance[7 * i] = .001;
  row.status = Camera::MOUNT;
  row.station_grid = Camera::GRID_CONFLICT;
  history.Map(row.map_revision);
  ASSERT_TRUE(history.Add(row));
  EXPECT_EQ(history.At("station", ns).status, Camera::MOUNT);
  const auto tick = history.At("station", ns + 1);
  EXPECT_EQ(tick.status, Camera::PREDICTED);
  EXPECT_EQ(tick.observation, row.observation);
  EXPECT_EQ(tick.station_grid, Camera::GRID_CONFLICT);
  const auto s = Image().camera;
  EXPECT_EQ(StationAt(s, ns + 1, true), StationPose::Absent);
  EXPECT_EQ(StationAt(s, ns + 1), StationPose::Held);
  EXPECT_EQ(StationAt(s, ns + 2), StationPose::Absent);
  for (int64_t offset : {0, 1, 135000000, 135000001})
  {
    Query::Response scene;
    scene.header.stamp = rclcpp::Time(ns + offset);
    history.Apply(scene);
    EXPECT_EQ(scene.station, history.Snapshot(scene.header.stamp).cameras[4].pose);
  }
  row.header.stamp = row.published = rclcpp::Time(ns + 2);
  row.status = Camera::PREDICTED;
  ASSERT_TRUE(history.Add(row));
  EXPECT_EQ(history.At("station", ns + 2).status, Camera::UNAVAILABLE);
  row.station_grid = Camera::GRID_ALIGNED;
  ASSERT_TRUE(history.Annotate(row));
  EXPECT_EQ(history.At("station", ns + 2).status, Camera::PREDICTED);
  row.status = Camera::UNAVAILABLE;
  row.header.stamp = row.published = rclcpp::Time(ns + 3);
  ASSERT_TRUE(history.Add(row));
  EXPECT_EQ(history.At("station", ns + 4).status, Camera::UNAVAILABLE);
}

TEST(StationReplay, IndexedFeaturesRequirePhaseSpreadAndHeldColumns)
{
  using namespace OASIS::LOCALIZATION;
  const cv::Matx33d k(440, 0, 320, 0, 440, 155, 0, 0, 1);
  const auto d = cv::Mat::zeros(1, 5, CV_64F);
  const cv::Affine3d seed(cv::Vec3d(CV_PI, 0, 0), cv::Vec3d(0, 0, .4));
  const OASIS::LOCALIZATION::Estimate board{cv::Affine3d::Identity(), Cov::eye() * .0001};
  std::array<StationCorner, 24> corners;
  for (int i = 0; i < 24; i++)
    corners[i] = {{float(320 + 27.5 * (i % 8 - 3.5)), float(155 - 27.5 * (2.5 - i / 8))}, 35, true};
  auto fit = [&] { return StationFeatures(corners, k, d, board, seed); };
  ASSERT_TRUE(fit());
  for (auto& c : corners)
    c.pixel.x += 27.5;
  EXPECT_FALSE(fit());
  for (auto& c : corners)
    c.pixel.x -= 27.5;
  corners[0].contrast = -30;
  EXPECT_FALSE(fit());
  corners[0].contrast = 35;
  corners[1].pixel.y += 3;
  EXPECT_FALSE(fit());
  corners[1].pixel.y -= 3;
  corners[5].visible = false;
  EXPECT_FALSE(fit());
}

TEST(StationReplay, PinTheLiveOriginAndForbidReplayOnTheWire)
{
  StationBinding live = binding;
  live.replay = false;
  live.origin = std::string(64, 'd');
  auto wire = Wire();
  auto parse = [&] { return ReadStationRecord(wire.dump(), "writer", ns + 5, live); };
  EXPECT_EQ(parse().reason, "replay");
  auto metric = wire.at("replay_contact");
  wire.erase("replay_contact");
  metric.update({{"origin", live.origin},
                 {"map", live.map},
                 {"room", live.room},
                 {"mount", live.mount},
                 {"lens", live.lens},
                 {"crop", live.crop},
                 {"pixels", live.pixels},
                 {"support_ns", ns},
                 {"rail_valid", true},
                 {"motion_qualified", true}});
  wire["metric_contact"] = metric;
  const auto observed = parse();
  ASSERT_FALSE(observed.row.withheld);
  EXPECT_EQ(observed.row.event.peaks[0].s, .001);
  StationShadow owner(live, OpticalHistory(10));
  EXPECT_TRUE(owner.Native(key, observed, 1).selected);
  for (const auto& field : {"rail_valid", "motion_qualified"})
  {
    wire["metric_contact"] = metric;
    wire["metric_contact"][field] = false;
    EXPECT_TRUE(parse().row.withheld);
  }
  wire["metric_contact"] = metric;
  wire["metric_contact"]["mount"] = 4;
  EXPECT_EQ(parse().reason, "origin");
  wire["metric_contact"] = metric;
  wire["metric_contact"]["support_ns"] = ns - 1;
  EXPECT_EQ(parse().reason, "origin");
  wire["metric_contact"] = metric;
  wire["metric_contact"]["origin"] = std::string(64, 'a');
  EXPECT_EQ(parse().reason, "origin");
  wire["status"] = "unsupported";
  EXPECT_EQ(parse().candidates, 1u);
  EXPECT_TRUE(parse().row.withheld);
  wire["status"] = "format";
  EXPECT_EQ(parse().reason, "format");
  EXPECT_EQ(parse().grid, Grid::Unknown);
  EXPECT_TRUE(parse().row.withheld);
  EXPECT_THROW(ReadContact(wire.dump(), 1, "writer", ns + 5), std::invalid_argument);
}

TEST(StationReplay, EveryRejectionIsReversibleAndAnAliasCannotResurrect)
{
  StationShadow owner(binding, OpticalHistory(10));
  auto a = Read();
  ASSERT_TRUE(owner.Native(key, a, 1).selected);
  auto v = Wire();
  v["s_m"] = .15;
  EXPECT_EQ(owner.Native(key, Read(v), 2).reason, "conflicting-copy");
  EXPECT_FALSE(owner.Combined().At(ns));
  EXPECT_EQ(owner.Native(key, a, 3).reason, "terminal");
  auto d = Image();
  ++d.frame.sensor;
  EXPECT_EQ(owner.Decoded(d, 4).reason, "identity");
  EXPECT_TRUE(owner.Decoded(Image(), 5).selected);
  StationShadow expired(binding, OpticalHistory(10));
  EXPECT_EQ(expired.Native(key, a, 51).reason, "late-preview");
  EXPECT_TRUE(expired.Decoded(Image(), 500).selected);
  EXPECT_EQ(expired.Decoded(Image(), 501).reason, "late");
}

TEST(StationReplay, CompactGridIsLossBoundedAndCanonical)
{
  using namespace OASIS::LOCALIZATION;
  StationPoints points{};
  points[0] = {{.01f, 11.69f}, -255, true};
  points[23] = {{639.5f, 479.5f}, 255, true};
  auto wire = PackStation(points);
  ASSERT_TRUE(wire);
  auto result = UnpackStation(*wire);
  ASSERT_TRUE(result);
  EXPECT_EQ((*result)[0].contrast, -255);
  EXPECT_EQ((*result)[23].contrast, 255);
  EXPECT_NEAR((*result)[0].pixel.x, .01, 1. / 128);
  EXPECT_FALSE((*result)[1].visible);
  EXPECT_FALSE(UnpackStation(std::span(*wire).first(147)));
  (*wire)[3] = 9;
  EXPECT_FALSE(UnpackStation(*wire));
  (*wire)[3] = 1;
  (*wire)[0] = 0;
  EXPECT_FALSE(UnpackStation(*wire));
  points[0].pixel.x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(PackStation(points));
}

TEST(StationReplay, IndependentMPPacketRevisesOnlyItsOriginalExposure)
{
  using namespace OASIS::ROOM;
  auto b = binding;
  b.replay = false;
  b.origin = std::string(64, 'c');
  StationResult p;
  p.version = p.VERSION;
  p.source_bit = p.STATION;
  p.generation = b.camera.generation;
  p.clock_id = b.clock;
  p.calibration = b.camera.calibration;
  p.publisher_id = b.videoWriter;
  p.detector = "StationSearch/1";
  p.track_sha256 = b.survey;
  p.registration_id = b.origin;
  p.registration_source = "independent/" + b.model;
  p.revision = 1;
  p.digest = std::string(64, 'd');
  p.frame_sequence = key.sequence;
  p.sensor_ns = key.sensor;
  p.exposure_ns = key.exposure;
  p.done_ns = p.published_ns = ns + 1;
  p.aperture_ns = 7996000;
  p.continuous = p.registered = p.supported = true;
  p.status = p.OBSERVED;
  p.candidates.resize(1);
  auto& peak = p.candidates[0];
  peak.s_m = .1;
  peak.scale_m = .002;
  peak.variance_m2 = .000009;
  peak.shared_m = .002;
  peak.support = 1;
  peak.score = .93;
  peak.common_id = b.model;
  auto read = [&] { return ReadStationResult(p, b, key, Image().camera, ns + 2); };
  auto im = read();
  ASSERT_TRUE(im);
  EXPECT_NEAR(im->event.peaks[0].scale, .003, 1e-10);
  StationShadow tracker(b, OpticalHistory(10));
  EXPECT_TRUE(tracker.Decoded(*im, 1).selected);
  EXPECT_EQ(tracker.Decoded(*im, 2).reason, "duplicate");
  p.native = true;
  EXPECT_FALSE(read());
  p.native = false;
  ++p.frame_sequence;
  EXPECT_FALSE(read());
  --p.frame_sequence;
  p.parent = p.digest;
  EXPECT_FALSE(read());
  p.parent.clear();
  p.registered = false;
  EXPECT_EQ(read()->finding, StationFinding::Unusable);
  p.registered = true;
  p.status = p.MISS;
  EXPECT_FALSE(read());
  p.candidates.clear();
  EXPECT_EQ(read()->finding, StationFinding::VisibleMiss);
}

TEST(StationReplay, PreserveOriginalHUDGateAndExplainIndependentFailures)
{
  const auto row = [](std::string rail, std::string survey = "known", int observed = 100)
  {
    return ReadStationDetail("v1 100 120 131 90 80 4 0 partial 32 " + std::to_string(observed) +
                             " 0 " + survey + " 640 480 440 0 320 0 440 155 0 0 1 0 0 0 0 0 " +
                             rail + " nan nan 140 280 0");
  };
  auto normal = row("normal_only");
  ASSERT_TRUE(normal);
  EXPECT_TRUE(normal->validLens);
  EXPECT_FALSE(normal->confirmed);
  EXPECT_EQ(normal->support.state, Localization::Measured);
  StationChecks c;
  c.exposure = 100;
  c.map = 80;
  c.generation = 90;
  c.mount = 4;
  c.survey = "known";
  c.lens = normal->lens;
  EXPECT_TRUE(StationReasons(c, normal).empty());
  auto check = [&](auto item, const char* gate)
  {
    const auto reasons = StationReasons(c, item);
    EXPECT_NE(std::ranges::find(reasons, std::string(gate)), reasons.end()) << gate;
  };
  check(row("insufficient"), "insufficient_visible_railway");
  check(row("conflict"), "localization_conflict");
  check(row("displaced"), "railway_displacement");
  check(row("normal_only", "unknown"), "incorrect_survey_identity");
  check(row("normal_only", "other"), "incorrect_survey_identity");
  check(row("normal_only", "known", 99), "stale_observation");
  check(std::nullopt, "missing_evidence");
  c.summary = Localization::Unavailable;
  check(std::nullopt, "support_unavailable_unresolved");
  c.summary.reset();
  c.poseUsable = false;
  c.geometry = false;
  c.observation = 99;
  ++c.mount;
  (*c.lens)[0] += 1;
  check(normal, "camera_pose_uncertainty");
  check(normal, "unsupported_vehicle_geometry");
  check(normal, "epoch_mismatch");
  check(normal, "calibration_disagreement");
  check(normal, "stale_observation");
  EXPECT_FALSE(ReadStationDetail("v1 100"));
  const auto partial = row("insufficient");
  ASSERT_TRUE(partial);
  EXPECT_EQ(partial->support.state, Localization::Unavailable);
  std::deque<StationSupport> history{partial->support};
  EXPECT_EQ(StationSupportAt(history, 100, 80), Localization::Unavailable);
  EXPECT_FALSE(StationSupportAt(history, 100, 81));
  EXPECT_EQ(StationLocation(100, true, true, 100, 100, true, StationSupportAt(history, 100, 80)),
            Localization::Unavailable);
  history.push_back(normal->support);
  EXPECT_EQ(StationSupportAt(history, 100, 80), Localization::Conflict);
  EXPECT_EQ(StationLocation(100, true, true, 99, 100, true, Localization::Measured),
            Localization::Unavailable);
}
} // namespace

TEST(StationRelay, SameExposureOrWithhold)
{
  using namespace OASIS::ROOM;
  using D = StationDisplay;
  OASIS::ROOM::State c;
  c.camera = "station";
  c.header.frame_id = BASE_FRAME;
  c.header.stamp = c.published = c.map_revision = c.generation = c.received = c.observation =
      rclcpp::Time(ns);
  c.valid_until = rclcpp::Time(ns + 135000000);
  c.status = OASIS::ROOM::State::MOUNT;
  c.station_grid = OASIS::ROOM::State::GRID_CONFLICT;
  c.pose.pose.orientation.w = 1.;
  for (int i = 0; i < 6; ++i)
    c.pose.covariance[7 * i] = .001;
  StationDetail p;
  p.support = {ns, Localization::Unavailable, ns, ns, 1};
  p.mode = "partial";
  p.observed = ns;
  p.validLens = true;
  p.rail = "insufficient";
  auto check = [&](bool direct = false, bool predict = false)
  {
    return SelectStationDisplay(c, ns, p.support.mapNs, direct ? &c.pose : nullptr, predict,
                                p.support.state, p);
  };
  EXPECT_EQ(check(), D::Relayed);
  EXPECT_EQ(check(true), D::Direct);
  EXPECT_EQ(check(false, true), D::Conflict);
  EXPECT_EQ(StationLocation(ns, true, true, ns, ns, true, p.support.state),
            Localization::Unavailable);
  EXPECT_EQ(SelectStationDisplay(c, ns + 1, ns, nullptr, false, p.support.state, p), D::Conflict);
  EXPECT_EQ(SelectStationDisplay(c, ns, ns, nullptr, false, {}, p), D::Missing);
  p.support.generationNs++;
  EXPECT_EQ(check(), D::Conflict);
  p.support.generationNs--;
  p.observed--;
  EXPECT_EQ(check(), D::Missing);
  p.observed++;
  auto direct = c.pose;
  direct.pose.orientation.w = -1.;
  auto pose = [&] { return SelectStationDisplay(c, ns, ns, &direct, false, p.support.state, p); };
  EXPECT_EQ(pose(), D::Direct);
  direct.pose.position.x += .000001;
  EXPECT_EQ(pose(), D::Conflict);
  direct = c.pose;
  direct.covariance[7] += .00001;
  EXPECT_EQ(pose(), D::Conflict);
  p.support.state = Localization::Conflict;
  // A rail veto alone does not erase an independent direct board fit.
  EXPECT_EQ(check(true), D::Direct);
  EXPECT_EQ(check(), D::Missing);
  p.changing = true;
  EXPECT_EQ(check(true), D::Conflict);
  p.changing = false;
  p.support.state = Localization::Unavailable;
  c.map_revision = rclcpp::Time(ns - 1);
  EXPECT_EQ(check(true), D::Conflict);
  c.map_revision = rclcpp::Time(ns);
  c.valid_until = rclcpp::Time(ns - 1);
  EXPECT_EQ(check(true), D::Withdrawn);
  c.valid_until = rclcpp::Time(ns + 134999999);
  c.pose.covariance[0] = -1.;
  EXPECT_EQ(check(), D::Withdrawn);
  c.pose.covariance[0] = .001;
  c.generation = c.map_revision = rclcpp::Time(ns - 1);
  p.support.generationNs = p.support.mapNs = ns - 1;
  p.observed--;
  c.status = OASIS::ROOM::State::PREDICTED;
  c.observation = rclcpp::Time(ns - 1);
  p.mode = "predicted";
  p.rail = "normal_only";
  EXPECT_EQ(check(false, true), D::Missing);
  c.station_grid = OASIS::ROOM::State::GRID_ALIGNED;
  EXPECT_EQ(check(false, true), D::AlignedPrediction);
  c.status = OASIS::ROOM::State::UNAVAILABLE;
  EXPECT_EQ(check(true), D::Withdrawn);
}

TEST(StationRelay, NeverPromoteAnUnverifiedMount)
{
  const auto p =
      ReadStationDetail("v1 100 112 114 90 80 1 0 partial 35 100 0 survey 640 480 "
                        "448 0 310 0 454 203 0 0 1 0 0 0 0 .03 normal_only 17 600 32 602 0");
  ASSERT_TRUE(p);
  StationChecks c;
  c.summary = Localization::Measured;
  c.map = 80;
  c.exposure = 100;
  c.generation = 90;
  c.survey = "survey";
  c.lens = p->lens;
  using L = Localization;
  using OASIS::ROOM::CheckedStationSupport;
  EXPECT_EQ(CheckedStationSupport(c, p), L::Measured);
  EXPECT_EQ(CheckedStationSupport(c, {}), L::Unavailable);
  c.generation++;
  EXPECT_EQ(CheckedStationSupport(c, p), L::Conflict);
  c.generation--;
  c.survey = "different";
  EXPECT_EQ(CheckedStationSupport(c, p), L::Conflict);
  c.survey = "survey";
  (*c.lens)[0] += .2;
  EXPECT_EQ(CheckedStationSupport(c, p), L::Conflict);
  c.lens.reset();
  EXPECT_EQ(CheckedStationSupport(c, p), L::Unavailable);
  c.lens = p->lens;
  c.summary.reset();
  EXPECT_FALSE(CheckedStationSupport(c, p));
  c.summary = L::Unavailable;
  EXPECT_EQ(CheckedStationSupport(c, p), L::Unavailable);
  c.conflictingCopies = true;
  EXPECT_EQ(CheckedStationSupport(c, p), L::Conflict);
}

TEST(StationRelay, RepeatedRoomRowsCannotResurrectAMeasurement)
{
  using Camera = OASIS::ROOM::State;
  using OASIS::ROOM::History;
  Camera c;
  c.camera = "station";
  c.header.frame_id = BASE_FRAME;
  c.header.stamp = c.observation = c.received = c.published = rclcpp::Time(ns);
  c.map_revision = c.generation = rclcpp::Time(ns - 2);
  c.valid_until = rclcpp::Time(ns + 135000000);
  c.status = Camera::MOUNT;
  c.pose.pose.orientation.w = 1.;
  for (int i = 0; i < 6; ++i)
    c.pose.covariance[7 * i] = .001;
  for (int variant = 0; variant < 4; ++variant)
  {
    History history;
    history.Map(c.map_revision);
    ASSERT_TRUE(history.Add(c));
    auto update = c;
    update.station_grid = Camera::GRID_CONFLICT;
    ASSERT_TRUE(history.Annotate(update));
    EXPECT_EQ(history.At("station", ns).status, Camera::MOUNT);
    if (variant == 0)
      History::Withdraw(update);
    else if (variant == 1)
      update.pose.pose.position.x += .001;
    else if (variant == 2)
      update.received = rclcpp::Time(ns + 1);
    else
      update.valid_until = rclcpp::Time(ns + 1);
    ASSERT_TRUE(history.Annotate(update));
    EXPECT_FALSE(history.Add(c));
    ASSERT_TRUE(history.Annotate(c));
    EXPECT_EQ(history.At("station", ns).status, Camera::UNAVAILABLE);
    auto rail = c;
    rail.status = Camera::PREDICTED;
    rail.observation = rclcpp::Time(ns - 1);
    rail.valid_until = rclcpp::Time(ns + 134999999);
    rail.station_grid = Camera::GRID_ALIGNED;
    ASSERT_TRUE(history.Annotate(rail));
    EXPECT_EQ(history.Snapshot(c.header.stamp).cameras[4].status, Camera::UNAVAILABLE);
    Query::Response scene;
    scene.header.stamp = c.header.stamp;
    history.Apply(scene);
    EXPECT_EQ(scene.station, Pose{});
  }
}

TEST(StationTrack, ImmediateCausalUseLateExactAndStickyRetirement)
{
  StationBinding b = binding;
  b.replay = false;
  b.origin = std::string(64, 'd');
  b.map = "1";
  auto j = Wire();
  auto metric = j["replay_contact"];
  j.erase("replay_contact");
  metric.update({{"origin", b.origin},
                 {"map", b.map},
                 {"room", b.room},
                 {"mount", b.mount},
                 {"lens", b.lens},
                 {"crop", b.crop},
                 {"pixels", b.pixels},
                 {"support_ns", ns},
                 {"rail_valid", true},
                 {"motion_qualified", true}});
  j["metric_contact"] = metric;
  const auto raw = j.dump();
  EXPECT_THROW(StationTrack(binding, "survey"), std::invalid_argument);
  EXPECT_THROW(StationTrack(b, "other"), std::invalid_argument);
  for (int i = 0; i < 10; ++i)
  {
    OpticalHistory history(10);
    StationTrack owner(b, "survey");
    EXPECT_EQ(owner.Contact(history, raw, "writer", ns + 100, 1100, 1), "selected");
    ASSERT_EQ(owner.Pending(), 1u);
    ASSERT_TRUE(history.At(ns));
    EXPECT_NEAR(history.At(ns)->mean[0], .001, 1e-8);
    EXPECT_EQ(owner.Contact(history, raw, "writer", ns + 110, 1110, 1), "duplicate");
    EXPECT_EQ(history.Size(), 1u);
    if (i == 0)
    {
      auto exact = PeakAt(ns, 1, .003);
      EXPECT_TRUE(history.Insert(exact));
      owner.Exact(ns);
      EXPECT_FALSE(history.Insert(exact));
      owner.Reset(history);
      ASSERT_EQ(history.Size(), 1u);
      EXPECT_NEAR(history.At(ns)->mean[0], .003, 1e-8);
      EXPECT_EQ(owner.Pending(), 0u);
      continue;
    }
    if (i == 1)
      owner.Advance(history, ns + 120, 250001001);
    if (i == 2)
      owner.Camera(history, 1, 2, ns, true);
    if (i == 3)
      owner.Camera(history, 1, 3, ns, false);
    if (i == 4)
      owner.Advance(history, ns + 99, 1120);
    if (i == 5)
      owner.Reset(history);
    if (i == 6)
      EXPECT_EQ(owner.Contact(history, raw, "other", ns + 120, 1120, 1), "identity");
    if (i == 7)
      EXPECT_EQ(owner.Contact(history, raw, "writer", ns + 120, 1120, 2), "identity");
    if (i == 8)
    {
      auto changed = j;
      changed["metric_contact"]["rear_m"] = .02;
      EXPECT_EQ(owner.Contact(history, changed.dump(), "writer", ns + 120, 1120, 1), "conflict");
    }
    if (i == 9)
    {
      auto alias = j;
      alias["exposure_ns"] = ns + 1;
      alias["metric_contact"]["support_ns"] = ns + 1;
      EXPECT_EQ(owner.Contact(history, alias.dump(), "writer", ns + 120, 1120, 1), "alias");
    }
    EXPECT_EQ(history.Size(), 0u);
    EXPECT_EQ(owner.Pending(), 0u);
    EXPECT_NE(owner.Contact(history, raw, "writer", ns + 130, 250001002, 1), "selected");
    EXPECT_FALSE(history.At(ns));
  }
  StationTrack unbound;
  OpticalHistory untouched(10);
  EXPECT_EQ(unbound.Contact(untouched, raw, "writer", ns + 3, 100, 1), "unbound");
  StationTrack owner(b, "survey");
  EXPECT_EQ(owner.Contact(untouched, Wire().dump(), "writer", ns + 3, 100, 1), "replay");
  EXPECT_EQ(untouched.Size(), 0u);
}
