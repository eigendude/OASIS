/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "apriltag/tag_overlay.hpp"
#include "localization/camera.hpp"
#include "localization/station.hpp"
#include "ros/falcon_zupt.hpp"
#include "train/falcon_view.hpp"
#include "train/messages.hpp"
#include "train/overlay.hpp"
#include "train/station_rim.hpp"

#include <algorithm>
#include <array>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/time.hpp>

using namespace OASIS::TRAIN;
namespace
{
State Observation(double t, double s)
{
  State fix;
  fix.time = t;
  fix.observedNs = static_cast<int64_t>(t * 1e9);
  fix.mean[0] = s;
  fix.views = 6;
  fix.cov = {.0001, 0, 0, -1};
  return fix;
}
void DrawSurvey(Overlay& station,
                cv::Mat& image,
                const Query::Response* scene,
                const std::vector<cv::Point2f>& corners = {})
{
  const auto& survey = station.Survey();
  const auto fromT0 = survey.station.inv();
  station.DrawStation(image, fromT0, fromT0.inv() * survey.stationFromBoard, scene, corners);
}
cv::Affine3d MovedStation()
{
  // Moved Station camera above the extended bridge, optical from T0
  return cv::Affine3d(cv::Matx33d(-.999977, .005299, .004182, -.001422, .440277, -.897861, -.006599,
                                  -.897846, -.440260),
                      {.240372, .058478, .442986});
}

void PaintRail(cv::Mat& image,
               const Scene& scene,
               const cv::Affine3d& pose,
               const Lens& lens,
               double side,
               double slope,
               double offset)
{
  std::vector<cv::Point> points;
  for (double s = 0; s < scene.Distance(4); s += .004)
  {
    auto p = lens.Project(pose * (scene.Contact(s) + cv::Vec3d(0, side, 0)));
    p.y += offset + slope * (p.x - lens.k(0, 2));
    points.emplace_back(p);
  }
  cv::polylines(image, points, false, cv::Scalar::all(90), 3);
}
} // namespace

TEST(TrainScene, StationRidgesRequireSpanAndRejectDisagreement)
{
  const Scene scene(SurveyPath());
  Rails rails(scene);
  const Lens lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  const auto pose = MovedStation();
  cv::Mat image = cv::Mat::zeros(480, 640, CV_8UC3);
  auto paint = [&](double side, double slope, double offset)
  { PaintRail(image, scene, pose, lens, side, slope, offset); };
  auto observe = [&] { return rails.StationLines(image, pose, lens, {}); };
  for (const double slope : {-.018, .018})
  {
    image.setTo(0);
    paint(.020, slope, -2);
    auto single = observe();
    ASSERT_TRUE(single.near);
    EXPECT_FALSE(single.far);
    EXPECT_NEAR(single.near->slope, slope, .002);
    EXPECT_NEAR(single.near->offset, -2, 1.);
    paint(-.020, slope, -2);
    image(cv::Rect(0, 350, 300, 48)).setTo(0);
    const auto pair = observe();
    ASSERT_TRUE(pair.near && pair.far);
    EXPECT_NEAR(pair.far->slope, slope, .003);
    EXPECT_NEAR(pair.far->offset, -2, 1.);
    image.setTo(0);
    EXPECT_EQ(observe().Count(), 0);
  }
  paint(.020, .015, -6);
  paint(-.020, .015, 6);
  EXPECT_TRUE(observe().conflict);
  image.setTo(0);
  paint(.020, .018, -2);
  paint(-.020, -.018, -2);
  EXPECT_TRUE(observe().conflict);
  image.setTo(0);
  paint(.020, .015, -2);
  paint(-.020, .015, -2);
  image.colRange(180, 640).setTo(0);
  EXPECT_FALSE(observe().near);
}

TEST(TrainScene, StationRechecksEachRidgeAtTheSearchLimit)
{
  const Scene scene(SurveyPath());
  Rails rails(scene);
  const Lens lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  const auto pose = MovedStation();
  auto exposure = [&](double offset, bool both = true)
  {
    cv::Mat image = cv::Mat::zeros(480, 640, CV_8UC3);
    PaintRail(image, scene, pose, lens, .020, .015, offset);
    if (both)
      PaintRail(image, scene, pose, lens, -.020, .015, offset);
    return image;
  };
  const auto inside = exposure(-8);
  const auto outside = exposure(-10);
  // The hidden end can extrapolate past 14 px. Only support within
  // the search contributes constraints. A full miss still fails.
  EXPECT_EQ(rails.StationLines(exposure(-25), pose, lens, {}).Count(), 0);
  const auto aligned = rails.StationLines(inside, pose, lens, {});
  ASSERT_EQ(aligned.Count(), 2);
  for (const auto& image : {outside, inside, exposure(-9), outside})
  {
    const auto next = rails.StationLines(image, pose, lens, aligned);
    ASSERT_EQ(next.Count(), 2);
    EXPECT_EQ(next.near->offset, aligned.near->offset);
    EXPECT_EQ(next.far->slope, aligned.far->slope);
  }
  const auto single = rails.StationLines(exposure(-8, false), pose, lens, aligned);
  EXPECT_TRUE(single.near);
  EXPECT_FALSE(single.far);
  const auto changed = rails.StationLines(exposure(3), pose, lens, aligned);
  ASSERT_EQ(changed.Count(), 2);
  EXPECT_NEAR(changed.near->offset, 3, 1.);
}

TEST(TrainScene, StationSeparatesTrackMotionFromTheBoardAndExpiresPredictions)
{
  using namespace OASIS::LOCALIZATION;
  const Scene scene(SurveyPath());
  const Lens lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  auto pose = MovedStation();
  // Remove truncation from the measured rotation before projecting.
  pose = cv::Affine3d(pose.rvec(), pose.translation());
  const auto board = scene.StationBoard(scene.board);
  auto observe = [&](const cv::Affine3d& optical, bool full)
  {
    StationFit fit{{optical.inv(), Cov::eye() * .0001}, {}, full};
    for (int y = 0; y < (full ? 6 : 4); ++y)
      for (int x = 0; x < 8; ++x)
      {
        const auto p = board * cv::Vec3d(.025 * (x - 3.5), .025 * (2.5 - y), 0);
        fit.support.xyz.emplace_back(p);
        fit.support.uv.emplace_back(lens.Project(optical * p));
      }
    return fit;
  };
  cv::Mat blank = cv::Mat::zeros(480, 640, CV_8UC3);
  const auto partial = observe(pose, false);
  // Three observations propose a stationary pose. A different fourth
  // exposure must support it. A blank breaks an unfinished proposal.
  StationCalibration review(scene);
  const auto full = observe(pose, true);
  for (int i = 1; i <= 3; ++i)
    ASSERT_TRUE(review.Update(i * 33000000LL, blank, full));
  EXPECT_EQ(review.Refined(), 0);
  EXPECT_FALSE(review.Update(132000000, blank, {}));
  for (int i = 5; i <= 7; ++i)
    ASSERT_TRUE(review.Update(i * 33000000LL, blank, full));
  EXPECT_EQ(review.Refined(), 0);
  ASSERT_TRUE(review.Update(264000000, blank, full));
  EXPECT_EQ(review.Refined(), 264000000);
  EXPECT_EQ(review.Revision(), 1u);
  const auto bumped = cv::Affine3d(cv::Vec3d(0, .04, 0), cv::Vec3d(.01, 0, 0)) * pose;
  ASSERT_TRUE(review.Update(297000000, blank, observe(bumped, true)));
  EXPECT_EQ(review.Revision(), 2u);
  EXPECT_EQ(review.Refined(), 0);

  StationCalibration median(scene);
  for (int i = 1; i <= 3; ++i)
    ASSERT_TRUE(median.Update(i * 33000000LL, blank, full));
  auto biased = full;
  for (size_t i = 0; i < biased.support.uv.size(); ++i)
    biased.support.uv[i].x += i % 2 ? .95 : -.95;
  ASSERT_TRUE(median.Update(132000000, blank, biased));
  EXPECT_EQ(median.Refined(), 0);
  for (int i = 5; i <= 8; ++i)
    ASSERT_TRUE(median.Update(i * 33000000LL, blank, full));
  EXPECT_EQ(median.Refined(), 264000000);
  EXPECT_TRUE(median.Confirmed(264000000, full));
  EXPECT_FALSE(median.Confirmed(264000001, full));
  // A recent validation cannot clear an inconsistent new exposure.
  ASSERT_TRUE(median.Update(297000000, blank, biased));
  EXPECT_FALSE(median.Confirmed(297000000, biased));
  ASSERT_TRUE(median.Update(600000000, blank, full));
  EXPECT_FALSE(median.Confirmed(600000000, full));
  EXPECT_EQ(median.Refined(), 0);

  // Reveal the track in stages. A single appearance cannot upgrade
  // support. Losing a rail cannot undo the stationary observation.
  StationCalibration staged(scene);
  int64_t ns = 0;
  auto next = [&](const cv::Mat& pixels) { return staged.Update(ns += 33000000, pixels, partial); };
  auto one = blank.clone();
  PaintRail(one, scene, pose, lens, .020, .002, -5);
  auto both = one.clone();
  PaintRail(both, scene, pose, lens, -.020, .002, -5);
  for (int i = 0; i < 3; ++i)
    ASSERT_TRUE(next(blank));
  ASSERT_EQ(staged.Quality(), 0);
  EXPECT_EQ(staged.RailStatus(), "insufficient");
  ASSERT_TRUE(next(both));
  ASSERT_TRUE(next(blank));
  EXPECT_EQ(staged.Quality(), 0);
  for (int i = 0; i < 3; ++i)
    ASSERT_TRUE(next(one));
  ASSERT_EQ(staged.Quality(), 1);
  for (int i = 0; i < 3; ++i)
    ASSERT_TRUE(next(both));
  ASSERT_EQ(staged.Quality(), 2);
  EXPECT_EQ(staged.RailStatus(), "displaced");
  const auto settled = staged.Refined();
  const auto fixed = next(both);
  ASSERT_TRUE(fixed);
  for (const auto& image : {one, blank, both, blank})
  {
    const auto value = next(image);
    ASSERT_TRUE(value);
    EXPECT_EQ(value->pose.matrix, fixed->pose.matrix);
    EXPECT_EQ(staged.Refined(), settled);
  }

  for (int mask : {0, 1, 2, 3})
  {
    SCOPED_TRACE(mask);
    StationCalibration mount(scene);
    cv::Mat image = blank.clone();
    if (mask & 1)
      PaintRail(image, scene, pose, lens, .020, .002, -5);
    if (mask & 2)
      PaintRail(image, scene, pose, lens, -.020, .002, -5);
    EXPECT_FALSE(mount.Update(1, image, {}));
    for (int i = 1; i <= 3; ++i)
      ASSERT_TRUE(mount.Update(i * 33000000LL, image, partial));
    EXPECT_EQ(mount.RailCount(), (mask & 1) + (mask >> 1));
    const auto locked = mount.Update(132000000, blank, partial);
    ASSERT_TRUE(locked);
    const auto aligned = locked->pose.inv();
    const auto centre = scene.Contact(.2);
    const auto delta = lens.Project(aligned * centre) - lens.Project(pose * centre);
    // A rail-only displacement must remain visible in the residual.
    EXPECT_NEAR(delta.y, 0, .01);
    EXPECT_GE(locked->covariance(1, 1), partial.camera.covariance(1, 1));
    const auto restored = mount.Update(165000000, image, partial);
    ASSERT_TRUE(restored);
    EXPECT_EQ(restored->pose.matrix, locked->pose.matrix);
    EXPECT_FALSE(mount.Update(165000000, blank, partial));
    EXPECT_FALSE(mount.Update(166000000, blank, {}));
    cv::Mat rail = blank.clone();
    PaintRail(rail, scene, aligned, lens, .020, 0, 0);
    const auto predicted = mount.Update(198000000, rail, {});
    ASSERT_TRUE(predicted);
    EXPECT_EQ(mount.Observed(), 165000000);
    EXPECT_GT(predicted->covariance(3, 3), restored->covariance(3, 3));
    EXPECT_FALSE(mount.Update(300000001, rail, {}));
    EXPECT_FALSE(mount.Update(333000000, rail, {}));
    ASSERT_TRUE(mount.Update(366000000, image, partial));
    const auto bumped = cv::Affine3d(cv::Vec3d(0, .02, 0), cv::Vec3d(.01, 0, 0)) * pose;
    const auto shifted = observe(bumped, false);
    const auto fresh = mount.Update(399000000, blank, shifted);
    ASSERT_TRUE(fresh);
    EXPECT_EQ(fresh->pose.matrix, shifted.camera.pose.matrix);
    const auto complete = observe(pose, true);
    EXPECT_EQ(mount.Update(432000000, blank, complete)->pose.matrix, complete.camera.pose.matrix);
  }
}

TEST(TrainScene, StationRevalidatesTheRefinedMountAfterFrameGaps)
{
  using namespace OASIS::LOCALIZATION;
  const Scene scene(SurveyPath());
  const Lens lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  const auto seed = MovedStation();
  const cv::Affine3d pose(seed.rvec(), seed.translation());
  const auto board = scene.StationBoard(scene.board);
  auto observe = [&](double shift)
  {
    const auto optical = cv::Affine3d(cv::Vec3d(), cv::Vec3d(shift, 0, 0)) * pose;
    StationFit fit{{optical.inv(), Cov::eye() * .0001}, {}, false};
    for (int y = 0; y < 5; ++y)
      for (int x = 0; x < 8; ++x)
      {
        const auto p = board * cv::Vec3d(.025 * (x - 3.5), .025 * (2.5 - y), 0);
        fit.support.xyz.emplace_back(p);
        fit.support.uv.emplace_back(lens.Project(optical * p));
      }
    return fit;
  };
  const auto partial = observe(0.);
  cv::Mat blank = cv::Mat::zeros(480, 640, CV_8UC3);
  auto rails = blank.clone();
  for (double side : {-.020, .020})
    PaintRail(rails, scene, pose, lens, side, .002, -5);

  StationCalibration mount(scene);
  int64_t ms = 0;
  auto frame = [&](int dt, const cv::Mat& image, const std::optional<StationFit>& fit)
  {
    ms += dt;
    return mount.Update(ms * 1000000, image, fit);
  };
  ASSERT_TRUE(frame(33, rails, partial));
  ASSERT_TRUE(frame(33, rails, partial));
  const auto fixed = frame(33, rails, partial);
  ASSERT_TRUE(fixed);
  ASSERT_EQ(mount.Quality(), 2);
  ASSERT_EQ(fixed->pose.matrix, partial.camera.pose.matrix);
  const auto refined = mount.Refined();
  // A late packet used to draw the provisional angle for two frames
  for (int dt : {300, 33, 33, 367, 33, 33, 233})
  {
    const auto registered = frame(dt, rails, partial);
    ASSERT_TRUE(registered);
    EXPECT_EQ(registered->pose.matrix, fixed->pose.matrix);
    EXPECT_EQ(mount.Refined(), refined);
    EXPECT_EQ(mount.Observed(), ms * 1000000);
  }

  // Confirm the prediction expires even when the old rails agree
  auto ridge = blank.clone();
  PaintRail(ridge, scene, fixed->pose.inv(), lens, .020, 0, 0);
  ASSERT_TRUE(frame(135, ridge, {}));
  EXPECT_FALSE(frame(1, ridge, {}));
  EXPECT_FALSE(frame(300, ridge, {}));
  const auto resumed = frame(33, blank, partial);
  ASSERT_TRUE(resumed);
  EXPECT_EQ(resumed->pose.matrix, fixed->pose.matrix);

  // Matching camera and track changes preserve rail agreement.
  auto centered = blank.clone();
  for (double side : {-.020, .020})
    PaintRail(centered, scene, pose, lens, side, 0, 0);
  ASSERT_TRUE(frame(33, centered, partial));
  EXPECT_EQ(mount.RailStatus(), "normal_only");

  // A displacement while frames are missing still invalidates the mount
  const auto moved = observe(.015);
  const auto fresh = frame(300, blank, moved);
  ASSERT_TRUE(fresh);
  EXPECT_EQ(fresh->pose.matrix, moved.camera.pose.matrix);
  EXPECT_EQ(mount.Refined(), 0);
}

TEST(TrainScene, OffscreenVerticesDoNotTiltTheVisibleStationStripe)
{
  Overlay station(Overlay::View::Station);
  const auto& scene = station.Survey();
  const Lens lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  const auto pose = MovedStation();
  auto reply = StaticScene(scene);
  SetCar(reply, scene, Observation(1, .320));
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(90));
  station.DrawStation(image, pose, scene.StationBoard(scene.board), &reply, {});

  // Check the center of the two-plate black course in the actual raster,
  // at the cropped edge and near the other end of the visible panel
  for (double x : {.067, .012})
  {
    const auto p = lens.Project(pose * Transform(reply.boxcar) * cv::Vec3d(x, .016, .0848));
    const cv::Point center(p);
    ASSERT_TRUE(cv::Rect(0, 10, image.cols, image.rows - 20).contains(center));
    // Scan from inside the dark course to the yellow shoulder on each side
    const auto dark = [&](int y) { return image.at<cv::Vec3b>(y, center.x)[2] < 60; };
    ASSERT_TRUE(dark(center.y));
    int top = center.y, bottom = center.y;
    while (top > center.y - 9 && dark(top - 1))
      --top;
    while (bottom < center.y + 9 && dark(bottom + 1))
      ++bottom;
    EXPECT_NEAR(.5 * (top + bottom), p.y, .8);
  }
}

TEST(TrainScene, DeskProjectionNeedsFreshWidePrintsAndNeverRenewsItself)
{
  // Recorded Desk solutions 15 frames apart. Both passed registration.
  const Scene scene(SurveyPath());
  const Lens lens{{1367.71, 0, 959.5, 0, 1367.71, 539.5, 0, 0, 1}};
  const cv::Affine3d full(cv::Vec3d(.51198059, -1.82016793, 1.91954144),
                          {.95037318, .47272779, 2.9031051});
  const cv::Affine3d subset(cv::Vec3d(.524028, -1.79437943, 1.94255531),
                            {.94243401, .47138193, 2.88803863});
  Corners tags(scene.prints.size());
  auto add = [&](int id, Quad q)
  {
    for (auto& p : q)
      p -= cv::Point2d(.5, .5);
    tags.at(scene.Find("tag36h11", id).value()) = q;
  };
  add(0, {{{1529.405, 630.865}, {1610.81, 634.644}, {1612.569, 557.679}, {1530.938, 556.491}}});
  add(1, {{{1718.897, 448.256}, {1798.556, 434.256}, {1788.493, 335.209}, {1717.793, 353.635}}});
  add(2, {{{110.64, 658.729}, {153.52, 658.692}, {154.545, 617.476}, {111.673, 616.641}}});
  add(8, {{{1093.908, 647.011}, {1148.561, 642.917}, {1144.931, 579.459}, {1089.581, 585.075}}});
  add(9, {{{828.822, 641.444}, {870.856, 649.483}, {878.218, 593.992}, {835.562, 587.4}}});
  DeskProjection display;
  auto at = [&](int ms, std::optional<cv::Affine3d> camera = {})
  { return display.At(scene, ms * 1000000LL, lens, &tags, camera); };
  EXPECT_FALSE(at(1));
  ASSERT_TRUE(at(67, subset));
  ASSERT_TRUE(at(134, full));
  auto held = at(201, subset);
  ASSERT_TRUE(held);
  EXPECT_EQ(held->matrix, full.matrix);
  EXPECT_TRUE(at(268));
  EXPECT_TRUE(at(335));
  EXPECT_FALSE(at(402));
  ASSERT_TRUE(at(469, full));
  EXPECT_FALSE(at(401));
  ASSERT_TRUE(at(535, full));
  Lens changed = lens;
  changed.k(0, 0) += 1;
  EXPECT_FALSE(display.At(scene, 602000000, changed, &tags, {}));
  // Dropped metadata needs an independent check of the current pixels.
  // Explicit empty detections, blank images and camera travel withdraw it.
  cv::Mat image(1080, 1920, CV_8UC3);
  cv::RNG rng(71);
  rng.fill(image, cv::RNG::UNIFORM, 0, 256);
  Corners missing(scene.prints.size());
  auto gap = [&](const cv::Mat& next, bool negative = false)
  {
    DeskProjection d;
    d.At(scene, 100000000, lens, &tags, full, image);
    return d.At(scene, 167000000, lens, negative ? &missing : nullptr, {}, next);
  };
  EXPECT_TRUE(gap(image));
  EXPECT_FALSE(gap(image, true));
  EXPECT_FALSE(gap(cv::Mat::zeros(image.size(), image.type())));
  cv::Mat shifted = image.clone();
  image.colRange(1, image.cols).copyTo(shifted.colRange(0, image.cols - 1));
  EXPECT_FALSE(gap(shifted));
  ASSERT_TRUE(at(669, full));
  for (auto& tag : tags)
    if (tag)
      for (auto& q : *tag)
        q.x += 1;
  EXPECT_FALSE(at(736));
  ASSERT_TRUE(at(803, subset));
  for (int id : {0, 1, 2})
    tags[scene.Find("tag36h11", id).value()].reset();
  EXPECT_FALSE(at(870));
  EXPECT_FALSE(display.At(scene, 937000000, lens, nullptr, {}));
}

TEST(TrainScene, SurveyFactorsRetainTheFullPoseCovarianceInRecordOrder)
{
  const Scene scene(SurveyPath());
  const auto reply = StaticScene(scene);
  OASIS::LOCALIZATION::Map map;
  map.header = reply.header;
  map.entries = reply.tags;
  map.pose_covariance = reply.tag_pose_covariance;
  const auto root = OASIS::LOCALIZATION::SurveyFactors(map);
  ASSERT_FALSE(root.empty());
  EXPECT_LT(cv::norm(root * root.t() - scene.tagPoseCov, cv::NORM_INF), 1e-11);
  for (size_t i = 0; i < map.entries.size(); ++i)
  {
    const auto& tag = map.entries[i];
    if (!tag.initialized)
      continue;
    const auto block = scene.tagPoseCov(cv::Rect(6 * i, 6 * i, 6, 6));
    EXPECT_LT(cv::norm(block - cv::Mat(tag.pose.covariance).reshape(1, 6)), 1e-12);
  }
  map.pose_covariance[0] = -1.;
  EXPECT_TRUE(OASIS::LOCALIZATION::SurveyFactors(map).empty());
  map.pose_covariance.clear();
  EXPECT_TRUE(OASIS::LOCALIZATION::SurveyFactors(map).empty());
}

TEST(TrainScene, RouteAndPose)
{
  Scene scene(SurveyPath());
  EXPECT_NEAR(scene.Length(), 9.909239, .000001);
  EXPECT_LT(cv::norm(scene.Contact(.128) - cv::Vec3d(.128, .180, .0192)), 1e-8);
  EXPECT_LT(cv::norm(scene.Contact(-.03) - scene.Contact(scene.Length() - .03)), 1e-8);
  EXPECT_NEAR(scene.Contact(0)[2], .0192, 1e-6);
  auto out = StaticScene(scene);
  SetCar(out, scene, Observation(10, .128));
  EXPECT_EQ(out.header.frame_id, "T0");
  EXPECT_NEAR(out.boxcar.pose.position.x, .128, 1e-8);
  EXPECT_NEAR(out.boxcar.pose.position.y, .180, 1e-8);
  EXPECT_NEAR(out.boxcar.pose.position.z, .0192, 1e-8);
  EXPECT_NEAR(out.boxcar_j1.pose.position.x, 0, 1e-6);
  EXPECT_GT(out.boxcar.covariance[0], out.boxcar_j1.covariance[0]);
  EXPECT_GT(cv::norm(Transform(out.tags[0].pose).translation()), .4);
  EXPECT_GT(out.tags[0].pose.covariance[0], 0.);
  EXPECT_EQ(out.tags[0].pose.covariance[35], out.tags[1].pose.covariance[35]);
  EXPECT_EQ(Transform(out.j1).rotation(), cv::Matx33d::eye());
  EXPECT_LT(cv::norm(Transform(out.boxcar).translation() - scene.Contact(.128)), .00001);
  EXPECT_NEAR(out.boxcar_j1.pose.position.z, RUNNING_HEIGHT, 1e-10);
}

TEST(TrainScene, SurveyClosesAndCarriesWorldUncertainty)
{
  Scene scene(SurveyPath());
  const auto survey = RailSurvey(scene);
  ASSERT_EQ(survey.header.frame_id, "T0");
  EXPECT_NEAR(survey.joints[1].center.z, BRICK_HEIGHT, 1e-12);
  EXPECT_NEAR(survey.joints[2].center.x, .256, 1e-8);
  EXPECT_NEAR(survey.joints[2].center.y, .180, 1e-8);
  EXPECT_NEAR(survey.joints[4].center.z, BRICK_HEIGHT, 1e-8);
  EXPECT_EQ(survey.joints[1].center, survey.j1.pose.position);
  EXPECT_EQ(survey.joints.front().center, survey.joints.back().center);
  EXPECT_NEAR(survey.joints.back().distance_m, scene.Length(), 1e-8);
  double previous = -1.;
  for (const auto& joint : survey.joints)
  {
    EXPECT_GT(joint.distance_m, previous);
    previous = joint.distance_m;
    EXPECT_GT(joint.covariance[0], 0.);
    EXPECT_GT(joint.covariance[4], 0.);
    EXPECT_GT(joint.covariance[8], 0.);
    const auto& v = joint.planar_tangent;
    EXPECT_NEAR(cv::norm(cv::Vec3d(v.x, v.y, v.z)), 1., .05);
  }
}

TEST(TrainScene, WallDatumAndPhysicalJointsHaveDistinctPoses)
{
  const Scene scene(SurveyPath());
  const auto survey = RailSurvey(scene);
  ASSERT_EQ(survey.center_covariance.size(), 237u * 237u);
  EXPECT_EQ(scene.Tabletop(0).matrix, cv::Matx44d::eye());
  EXPECT_EQ(scene.Tabletop(78).matrix, scene.Tabletop(0).matrix);
  EXPECT_EQ(scene.Joint(78).matrix, scene.Joint(0).matrix);
  EXPECT_NEAR(scene.Projection(0).translation()[1], .180, 1e-12);
  EXPECT_NEAR(scene.Joint(0).rotation()(2, 0), 0., 1e-12);
  EXPECT_NEAR(scene.Joint(1).rotation()(2, 0), 0., 1e-12);
  EXPECT_LT(scene.Joint(4).rotation()(2, 0), 0.);
  EXPECT_THROW(scene.Joint(-1), std::out_of_range);
  EXPECT_THROW(scene.Tabletop(79), std::out_of_range);
  for (int i = 0; i < scene.JointCount(); ++i)
  {
    const auto joint = scene.Joint(i);
    const auto level = scene.Projection(i);
    EXPECT_NEAR(cv::determinant(joint.rotation()), 1., 1e-12);
    EXPECT_NEAR(level.rotation()(2, 2), 1., 1e-12);
    EXPECT_EQ(level.translation()[2], 0.);
    EXPECT_EQ(level.translation()[0], joint.translation()[0]);
    EXPECT_EQ(level.translation()[1], joint.translation()[1]);
    if (i <= 30)
      EXPECT_NEAR(joint.translation()[1], .180, 1e-12);
    const auto& entry = survey.joints[i];
    EXPECT_EQ(entry.orientation, Distribution(joint, cv::Matx33d::zeros(), 0.).pose.orientation);
    for (int j = 0; j < 9; ++j)
      EXPECT_DOUBLE_EQ(entry.covariance[j],
                       survey.center_covariance[(3 * i + j / 3) * 237 + 3 * i + j % 3]);
    const auto pose = scene.Pose(entry.distance_m);
    const auto front = pose * cv::Vec3d(.160, 0, 0);
    EXPECT_NEAR(cv::norm(front - scene.Contact(entry.distance_m)), .160, 1e-12);
  }
  EXPECT_NEAR(survey.center_covariance[234], survey.center_covariance[0], 1e-14);
}

TEST(TrainScene, MountRailAndVehicleUseDistinctOrientations)
{
  const Scene scene(SurveyPath());
  const auto survey = RailSurvey(scene);
  const std::array<double, 6> heights{BRICK_HEIGHT, BRICK_HEIGHT, BRICK_HEIGHT,
                                      BRICK_HEIGHT, BRICK_HEIGHT, PLATE_HEIGHT};
  const std::array<double, 6> grades{0, 0, 0, 0, -.05, -.025};
  for (int i = 0; i < scene.JointCount(); ++i)
  {
    const auto& entry = survey.joints[i];
    const auto joint = scene.Joint(i);
    const auto x = joint.rotation() * cv::Vec3d(1, 0, 0);
    if (i < 30)
      EXPECT_NEAR(x[1], 0., 1e-12);
    if (i < 6)
    {
      EXPECT_NEAR(entry.center.z, heights[i], 1e-12);
      EXPECT_NEAR(std::atan2(x[2], x[0]), std::atan(grades[i]), 1e-12);
    }
    const auto offset = scene.RunningSurface(i) - joint.translation();
    for (const auto& frame : {joint, scene.Incoming(i)})
      EXPECT_NEAR(offset.dot(frame.rotation() * cv::Vec3d(0, 0, 1)), RUNNING_HEIGHT, 1e-12);
    const auto contact = scene.Contact(entry.distance_m);

    EXPECT_NEAR(entry.running_center.z, contact[2], 1e-12);
    if (i <= 6 || i >= 76)
      EXPECT_LT(cv::norm(contact - scene.RunningSurface(i)), 1e-12);
    else
      EXPECT_LT(cv::norm(contact - joint.translation() - cv::Vec3d(0, 0, RUNNING_HEIGHT)), 1e-12);
    EXPECT_LT(cv::norm(scene.Pose(entry.distance_m).translation() - contact), 1e-12);
  }
  EXPECT_NEAR(scene.Incoming(0).rotation()(2, 0), 0., 1e-12);
  EXPECT_NEAR(scene.Incoming(1).rotation()(2, 0), scene.Joint(0).rotation()(2, 0), 1e-12);
  EXPECT_NEAR(scene.Joint(30).rotation()(1, 0), 0., 1e-12);
  EXPECT_LT(scene.PlanDerivative(0)[1], -.05);
  EXPECT_GT(scene.PlanDerivative(1)[1], .01);
  EXPECT_NEAR(scene.Pose(.128).rotation()(2, 0), 0., 1e-12);
  // Returning to the old point cancels both transports, including XYZ-angle terms.
  const auto mount = OASIS::LOCALIZATION::Cov(survey.j1.covariance.data());
  const auto old = OASIS::LOCALIZATION::Transport(mount, cv::Vec3d(0, 0, RUNNING_HEIGHT));
  EXPECT_GT(std::abs(mount(0, 4)), 1e-8);
  EXPECT_NEAR(old(0, 4), 0., 1e-14);
  EXPECT_NEAR(old(0, 0), scene.Covariance(.128, true)(0, 0), 1e-14);
  EXPECT_NEAR(mount(0, 0), survey.joints[1].covariance[0], 1e-14);
}

TEST(TrainFilter, PredictionPreservesOriginalExposureToTheNanosecond)
{
  Scene scene(SurveyPath());
  Tracker filter(scene.Length());
  State obs = Observation(1797609600., .128);
  obs.observedNs += 23;
  ASSERT_TRUE(filter.Correct(obs));
  auto out = StaticScene(scene);
  auto future = filter.At(obs.time + .1);
  ASSERT_TRUE(future);
  SetCar(out, scene, *future);
  EXPECT_EQ(out.boxcar_observation.stamp.sec, 1797609600);
  EXPECT_EQ(out.boxcar_observation.stamp.nanosec, 23u);
}

TEST(TrainFilter, AnyCameraCanInitializeAndCorrectAlone)
{
  Scene scene(SurveyPath());
  Tracker filter(scene.Length());
  auto obs = Observation(10, .130);
  for (const auto mask : {1, 2, 4, 16, 17, 22, 23})
  {
    Tracker single(scene.Length());
    auto fix = obs;
    fix.views = mask;
    ASSERT_TRUE(single.Correct(fix));
    fix.time += .05;
    ASSERT_TRUE(single.Correct(fix));
    ASSERT_TRUE(single.At(fix.time));
    EXPECT_EQ(single.At(fix.time)->views, mask);
  }
  for (const auto mask : {0, 8, 9, 32})
  {
    obs.views = mask;
    EXPECT_FALSE(filter.Correct(obs));
  }
  obs.views = 1;
  obs.mean[0] = 4.;
  EXPECT_FALSE(filter.Correct(obs));
  obs.mean[0] = .130;
  obs.observedNs += 23;
  ASSERT_TRUE(filter.Correct(obs));
  EXPECT_FALSE(filter.Correct(obs));
  const auto state = filter.At(10.05);
  ASSERT_TRUE(state);
  auto reply = StaticScene(scene);
  SetCar(reply, scene, *state);
  EXPECT_TRUE(reply.boxcar_valid);
  EXPECT_EQ(reply.track.cameras, 1);
  EXPECT_EQ(reply.boxcar_observation.stamp.nanosec, 23u);
  EXPECT_NEAR(reply.track.position_m, .130, 1e-6);
  obs = Observation(10.1, .132);
  obs.views = 1;
  EXPECT_TRUE(filter.Correct(obs));
  EXPECT_FALSE(filter.At(12.2));
  obs = Observation(12.3, scene.Length() - .116);
  obs.views = 1;
  EXPECT_TRUE(filter.Correct(obs));
}

TEST(TrainFilter, HistoryIsCausalAndPredictionExpires)
{
  Tracker filter(10);
  State a = Observation(10, 9.98);
  a.views = 5;
  a.mean[1] = .4;
  a.cov(1, 1) = .01;
  ASSERT_TRUE(filter.Correct(a));
  EXPECT_FALSE(filter.At(9.99));
  const auto prediction = filter.At(10.08);
  ASSERT_TRUE(prediction);
  EXPECT_NEAR(prediction->mean[0], 10.012, 1e-5);
  EXPECT_TRUE(filter.Correct(Observation(10.1, .02)));
  EXPECT_NEAR(filter.At(10.08)->mean[0], prediction->mean[0], 1e-10);
  EXPECT_NEAR(filter.At(10.1)->mean[0], 10.02, .001);
  EXPECT_FALSE(filter.Correct(a));
  EXPECT_FALSE(filter.At(12.2));
  EXPECT_FALSE(filter.Correct(Observation(10.15, 4)));
  EXPECT_TRUE(filter.Correct(Observation(10.22, 4.01)));
  EXPECT_NEAR(filter.At(10.23)->mean[0], 4.01, .001);
}

TEST(TrainFilter, ReplayTraceRecordsSequentialUpdatesWithoutChangingTheFilter)
{
  using Event = TrackerTrace::Event;
  Tracker reference(10), replay(10);
  std::array<TrackerTrace::Step, 8> steps;
  TrackerTrace trace(steps);
  State obs = Observation(1, 9.99);
  const Drive drive{1, .4, 12, 4, .2, .8, true};
  for (auto* filter : {&reference, &replay})
    filter->Input(drive);
  ASSERT_TRUE(reference.Correct(obs));
  ASSERT_TRUE(replay.Correct(obs, &trace));
  EXPECT_EQ(trace.event, Event::INITIALIZED);
  ASSERT_TRUE(trace.posterior);
  EXPECT_FALSE(trace.last || trace.gate || trace.prior || trace.velocity);

  obs = Observation(1.08, .004);
  obs.mean[1] = .12;
  obs.cov(1, 1) = .01;
  ASSERT_TRUE(reference.Correct(obs));
  ASSERT_TRUE(replay.Correct(obs, &trace));
  EXPECT_EQ(trace.event, Event::CORRECTED);
  ASSERT_TRUE(trace.last && trace.measurement && trace.prior && trace.posterior);
  EXPECT_EQ(trace.last->observedNs, 1000000000);
  EXPECT_EQ(trace.measurement->observedNs, obs.observedNs);
  ASSERT_EQ(trace.count, 2u);
  ASSERT_TRUE(steps[0].drive && steps[1].drive);
  EXPECT_EQ(steps[0].drive->volts, drive.volts);
  EXPECT_NEAR(steps[0].duration + steps[1].duration, .08, 1e-12);
  ASSERT_TRUE(trace.gate && trace.position && trace.velocity);
  EXPECT_NEAR(trace.gate->residual, 10.004 - trace.prior->mean[0], 1e-12);
  EXPECT_EQ(trace.position->variance, trace.prior->cov(0, 0) + obs.cov(0, 0));
  const auto expected = trace.prior->mean + trace.position->gain * trace.position->residual +
                        trace.velocity->gain * trace.velocity->residual;
  EXPECT_LT(cv::norm(expected - trace.posterior->mean), 1e-12);
  ASSERT_TRUE(reference.At(obs.time));
  EXPECT_EQ(reference.At(obs.time)->cov, trace.posterior->cov);
  EXPECT_EQ(reference.At(obs.time)->mean, trace.posterior->mean);

  ASSERT_TRUE(replay.At(1.6, &trace));
  EXPECT_EQ(trace.event, Event::PREDICTED);
  EXPECT_GT(trace.count, steps.size());
  EXPECT_FALSE(trace.measurement || trace.posterior || trace.gate || trace.position ||
               trace.velocity);
  ASSERT_TRUE(replay.Correct(Observation(1.59, .02), &trace));
  EXPECT_FALSE(trace.velocity);
  ASSERT_TRUE(replay.At(1.65, &trace));
  ASSERT_GT(trace.count, 0u);
  EXPECT_FALSE(steps[0].drive);
  EXPECT_FALSE(replay.At(4, &trace));
  EXPECT_EQ(trace.event, Event::UNAVAILABLE);
  EXPECT_FALSE(trace.prior);
}

TEST(TrainFilter, ReplayDistinguishesInvalidCandidateAndReacquisition)
{
  using Event = TrackerTrace::Event;
  Tracker filter(10);
  TrackerTrace trace;
  ASSERT_TRUE(filter.Correct(Observation(1, 2), &trace));
  ASSERT_FALSE(filter.Correct(Observation(1, 3), &trace));
  EXPECT_EQ(trace.event, Event::REJECTED);
  ASSERT_FALSE(filter.Correct(Observation(1.05, 4), &trace));
  EXPECT_EQ(trace.event, Event::CANDIDATE);
  EXPECT_TRUE(trace.prior && trace.gate);
  EXPECT_FALSE(trace.posterior || trace.position);
  ASSERT_TRUE(filter.Correct(Observation(1.1, 4.01), &trace));
  EXPECT_EQ(trace.event, Event::REACQUIRED);
  ASSERT_TRUE(trace.last && trace.posterior);
  EXPECT_EQ(trace.last->mean[0], 2);
  EXPECT_EQ(trace.posterior->mean[0], 4.01);
  EXPECT_FALSE(trace.position);
}

TEST(TrainFilter, SlipAndStaleCommands)
{
  Tracker rolling(10), slipping(10), stale(10);
  auto obs = Observation(1, 2);
  obs.cov(1, 1) = .001;
  for (auto* k : {&rolling, &slipping, &stale})
    ASSERT_TRUE(k->Correct(obs));
  rolling.Input({1, .6, 12, 6, .05, .2, true});
  slipping.Input({1, .6, 12, 6, 1, 9, true});
  stale.Input({.1, .6, 12, 6, .1, .2, true});
  EXPECT_GT(rolling.At(1.3)->mean[0], slipping.At(1.3)->mean[0]);
  EXPECT_GT(slipping.At(1.3)->cov(0, 0), rolling.At(1.3)->cov(0, 0));
  EXPECT_NEAR(stale.At(1.3)->mean[0], 2, 1e-8);
  EXPECT_FALSE(rolling.At(5));
}

TEST(TrainScene, AnyConsistentPairVerifiesFalcon)
{
  Scene scene(SurveyPath());
  Corners tags(scene.prints.size());
  // A front-facing camera sees synthetic square sheets 2 m away.
  const auto add = [&](int id, double x)
  {
    Quad pixels{};
    for (int i = 0; i < 4; ++i)
    {
      const cv::Vec3d point(x + (i == 1 || i == 2 ? .15 : 0.), i < 2 ? .15 : 0., 2.);
      std::copy_n(point.val, 3, scene.opticalTags.ptr<double>(4 * id + i));
      const auto uv = scene.falconK * point;
      pixels[i] = {uv[0] / uv[2], uv[1] / uv[2]};
    }
    tags[id] = pixels;
  };
  const auto check = [&]() { return CheckFalcon(scene, tags, cv::Affine3d::Identity()); };
  add(2, -.7);
  add(4, .7);
  EXPECT_EQ(check().support, ProjectionSupport::Verified);
  add(0, 0.);
  tags[0]->front().x += 30;
  EXPECT_EQ(check().support, ProjectionSupport::Conflict);
  add(3, .2);
  EXPECT_EQ(check().support, ProjectionSupport::Verified);
  EXPECT_EQ(check().outlier, 0u);
  tags[2]->front().x += 30;
  EXPECT_EQ(check().support, ProjectionSupport::Conflict);
  const cv::Rect print(100, 100, 70, 70);
  EXPECT_EQ(OASIS::APRILTAG::LabelBounds({640, 480}, 0, print),
            OASIS::APRILTAG::LabelBounds({640, 480}, 1, print));
}

TEST(TrainOverlay, FalconRequiresStampedStationaryCovariance)
{
  geometry_msgs::msg::TwistWithCovarianceStamped msg;
  msg.header.frame_id = "imu_link";
  EXPECT_FALSE(FalconStationary(msg));
  for (size_t i = 0; i < 6; ++i)
    msg.twist.covariance[i * 7] = .0036;
  EXPECT_TRUE(FalconStationary(msg));
  for (size_t i = 0; i < 6; ++i)
  {
    msg.twist.covariance[i * 7] = 1.e6;
    EXPECT_FALSE(FalconStationary(msg));
    msg.twist.covariance[i * 7] = .0036;
  }
  msg.twist.twist.angular.z = .1;
  EXPECT_FALSE(FalconStationary(msg));
  msg.twist.twist.angular.z = 0.;
  msg.header.frame_id = "camera_link";
  EXPECT_FALSE(FalconStationary(msg));
}

TEST(TrainOverlay, StationaryIntervalEndsOnMotionStaleInputOrClockReset)
{
  using namespace std::chrono_literals;
  StationaryInterval rest;
  EXPECT_FALSE(rest.At(1s));
  for (int i = 0; i <= 300; ++i)
    rest.Observe(1s + i * 10ms, true);
  ASSERT_TRUE(rest.At(4s));
  EXPECT_EQ(rest.At(4s)->since, 1s);
  EXPECT_FALSE(rest.At(1s));
  EXPECT_TRUE(rest.At(4135ms));
  EXPECT_FALSE(rest.At(4136ms));
  rest.Observe(4200ms, true);
  ASSERT_TRUE(rest.At(4200ms));
  EXPECT_EQ(rest.At(4200ms)->since, 4200ms);
  rest.Observe(4210ms, false);
  rest.Observe(4220ms, true);
  EXPECT_TRUE(rest.At(4209ms));
  EXPECT_FALSE(rest.At(4215ms));
  ASSERT_TRUE(rest.At(4220ms));
  EXPECT_EQ(rest.At(4220ms)->since, 4220ms);
  rest.Observe(4210ms, true);
  EXPECT_FALSE(rest.At(4220ms));
}

namespace
{
void AddPrint(apriltag_msgs::msg::AprilTagDetectionArray& tags, int id, Quad quad)
{
  auto& d = tags.detections.emplace_back();
  d.family = "tag36h11";
  d.id = id;
  for (size_t i = 0; i < 4; ++i)
  {
    d.corners[i].x = quad[i].x;
    d.corners[i].y = quad[i].y;
  }
}

void FalconPair(Query::Response& reply, apriltag_msgs::msg::AprilTagDetectionArray& tags)
{
  reply.falcon_valid = true;
  // Recorded camera pose expressed in T0, in radians and metres
  reply.falcon = Distribution(cv::Affine3d(cv::Vec3d(-1.30513603, 1.23429243, -1.08359062),
                                           cv::Vec3d(-.79036023, .18977344, .40912604)),
                              cv::Matx33d::zeros(), 0);
  reply.falcon_observation.stamp.sec = 10;


  AddPrint(tags, 0, {{{1272, 655}, {1374, 741}, {1404, 464}, {1289, 452}}});
  AddPrint(tags, 3, {{{778.3, 500.5}, {797.9, 501}, {798, 480.7}, {777.7, 480}}});
}
} // namespace

TEST(TrainOverlay, DelayedPrintsCannotRestoreAWithdrawnFalcon)
{
  // Full survey fix followed by only tag 0 and 3 in dim light. The
  // detector is 300 ms behind the image presented for each scene query.
  Overlay renderer(Overlay::View::Falcon);
  Query::Response reply;
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  FalconPair(reply, tags);
  const cv::Mat raw(1080, 1920, CV_8UC3, cv::Scalar::all(42));
  const auto frame = [&](unsigned ms, unsigned detected)
  {
    const auto stamp = [](unsigned elapsed)
    { return rclcpp::Time(10, 0) + rclcpp::Duration::from_nanoseconds(1000000LL * elapsed); };
    reply.header.stamp = stamp(ms);
    tags.header.stamp = stamp(detected);
    auto image = raw.clone();
    renderer.Draw(image, &reply, &tags, stamp(ms).seconds());
    return image;
  };
  // A partial view cannot initialize a transform
  reply.falcon_valid = false;
  EXPECT_EQ(cv::norm(frame(200, 0), raw, cv::NORM_INF), 0.);
  reply.falcon_valid = true;
  const auto full = frame(300, 0);
  const cv::Rect board(1120, 609, 64, 180);
  const cv::Rect zero(1250, 420, 170, 350);
  ASSERT_GT(cv::norm(full(board), raw(board), cv::NORM_INF), 80.);
  ASSERT_EQ(cv::norm(full(zero), raw(zero), cv::NORM_INF), 0.);

  reply.falcon_valid = false;
  EXPECT_EQ(cv::norm(frame(800, 500), raw, cv::NORM_INF), 0.);
  EXPECT_EQ(cv::norm(frame(900, 900)(board), raw(board), cv::NORM_INF), 0.);
  tags.detections.clear();
  EXPECT_EQ(cv::norm(frame(1000, 1000), raw, cv::NORM_INF), 0.);
}

TEST(FalconView, StationaryKeepsOnlyAPairVerifiedInThisRun)
{
  using namespace std::chrono_literals;
  const Scene scene(SurveyPath());
  Query::Response reply;
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  FalconPair(reply, tags);
  const auto measured = OASIS::LOCALIZATION::Read(reply.falcon);
  Corners corners(scene.prints.size()), blank(scene.prints.size());
  for (const auto& tag : tags.detections)
  {
    auto& quad = corners[scene.Find(tag.family, tag.id).value()].emplace();
    for (size_t i = 0; i < 4; ++i)
      quad[i] = {tag.corners[i].x - .5, tag.corners[i].y - .5};
  }
  StationaryInterval rest;
  FalconView view;
  rest.Observe(10s, true);
  ASSERT_TRUE(view.Observe(scene, 10'000'000'000, corners, measured, rest.At(10s)));
  for (auto t = 10100ms; t <= 13000ms; t += 100ms)
    rest.Observe(t, true);
  auto held = view.Observe(scene, 13'000'000'000, blank, {}, rest.At(13s));
  ASSERT_TRUE(held);
  EXPECT_EQ(held->source, 10'000'000'000);
  EXPECT_GT(held->camera.covariance(0, 0), measured.covariance(0, 0));
  rest.Observe(13010ms, false);
  rest.Observe(13020ms, true);
  EXPECT_FALSE(view.Observe(scene, 13'020'000'000, blank, {}, rest.At(13020ms)));
  ASSERT_TRUE(view.Observe(scene, 13'030'000'000, corners, measured, rest.At(13030ms)));
  for (auto& quad : corners)
    if (quad)
      (*quad)[0].x += 25;
  EXPECT_FALSE(view.Observe(scene, 13'040'000'000, corners, {}, rest.At(13040ms)));
  EXPECT_FALSE(view.Observe(scene, 13'050'000'000, blank, {}, rest.At(13050ms)));
}

TEST(TrainOverlay, FalconRejectsDelayedPrintsDuringAPoseGap)
{
  // Falcon exposure 1797817822010441710. The last scene fix is 800 ms
  // old, but the renderer has four prints from 267 ms before the image.
  Overlay renderer(Overlay::View::Falcon);
  Query::Response reply;
  // Recorded camera pose expressed in T0, in radians and metres
  reply.falcon = Distribution(cv::Affine3d(cv::Vec3d(-1.3066226, 1.23318521, -1.08048337),
                                           cv::Vec3d(-.78949372, .18789897, .40957929)),
                              cv::Matx33d::zeros(), 0);
  reply.falcon_valid = true;
  reply.header.stamp.sec = reply.falcon_observation.stamp.sec = 10;
  const cv::Mat raw(1080, 1920, CV_8UC3, cv::Scalar::all(42));
  cv::Mat image = raw.clone();
  renderer.Draw(image, &reply, nullptr, 10.);
  reply.falcon_valid = false;
  reply.header.stamp.nanosec = 800000000;
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  tags.header.stamp.sec = 10;
  tags.header.stamp.nanosec = 533000000;
  const auto print = [&](int id, Quad corners)
  {
    auto& tag = tags.detections.emplace_back();
    tag.family = "tag36h11";
    tag.id = id;
    for (size_t j = 0; j < corners.size(); ++j)
    {
      tag.corners[j].x = corners[j].x;
      tag.corners[j].y = corners[j].y;
    }
  };
  print(0, {{{1272, 655}, {1373.8, 741.2}, {1403.1, 463.6}, {1289.3, 452.2}}});
  print(3, {{{778.3, 500.5}, {797.9, 501}, {798, 480.7}, {777.7, 480}}});
  print(4, {{{335.5, 349.1}, {374.9, 357.5}, {372.2, 317.2}, {332, 306.2}}});
  print(7, {{{1001, 487.6}, {1026.7, 487.5}, {1026.5, 456.1}, {1002.2, 457.2}}});
  const auto render = [&]()
  {
    image = raw.clone();
    renderer.Draw(image, &reply, &tags, 10.8);
  };
  render();
  EXPECT_EQ(cv::norm(image, raw, cv::NORM_INF), 0.);
  tags.detections.pop_back();
  render();
  EXPECT_EQ(cv::norm(image, raw, cv::NORM_INF), 0.);
}

TEST(TrainOverlay, FalconPreservesCurrentInkWhenDetectionMovesInsideFilterGate)
{
  Overlay renderer(Overlay::View::Falcon);
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  auto& tag = tags.detections.emplace_back();
  tag.family = "tag36h11";
  tag.id = 0;
  cv::Mat raw(1080, 1920, CV_8UC3);
  cv::randu(raw, 5, 80);
  double time = 1.;
  for (int shift : {0, 2, 1})
  {
    // An 80 px print with ten pixels of real ink on each side
    const int left = 64 + shift;
    for (int i = 0; i < 4; ++i)
    {
      tag.corners[i].x = left + (i == 0 || i == 3 ? .25 : 80.25);
      tag.corners[i].y = i < 2 ? 144.25 : 64.25;
    }
    auto frame = raw.clone();
    renderer.Draw(frame, nullptr, &tags, time += .05);
    for (const cv::Rect band : {cv::Rect(left, 64, 80, 10), cv::Rect(left, 134, 80, 10),
                                cv::Rect(left, 74, 10, 60), cv::Rect(left + 70, 74, 10, 60)})
      EXPECT_EQ(cv::norm(raw(band), frame(band), cv::NORM_INF), 0.);
    EXPECT_EQ(frame.at<cv::Vec3b>(104, left - 2), cv::Vec3b(208, 224, 64));
    EXPECT_EQ(frame.at<cv::Vec3b>(79, left + 15), cv::Vec3b(255, 255, 255));
    EXPECT_EQ(frame.at<cv::Vec3b>(79, left + 35), cv::Vec3b(0, 0, 0));
  }
}

TEST(TrainOverlay, ProjectedInkToleratesOnePixelOfMotion)
{
  const std::array<cv::Point2d, 4> tag{
      {{39.75, 119.75}, {119.75, 119.75}, {119.75, 39.75}, {39.75, 39.75}}};
  cv::Mat frame(160, 160, CV_8UC3, cv::Scalar(9, 10, 11));
  OASIS::APRILTAG::DrawCells(frame, 0, tag, true);
  for (int x : {39, 40, 49, 50, 109, 110, 119, 120})
    EXPECT_EQ(frame.at<cv::Vec3b>(85, x), cv::Vec3b(9, 10, 11));
  EXPECT_EQ(frame.at<cv::Vec3b>(85, 38), cv::Vec3b(208, 224, 64));
  EXPECT_EQ(frame.at<cv::Vec3b>(55, 55), cv::Vec3b(255, 255, 255));
}

TEST(TrainOverlay, StationaryTagRemainsAndInkIsUntouched)
{
  Overlay hallway(Overlay::View::Hallway);
  cv::Mat pixels(1080, 1920, CV_8UC3, cv::Scalar(43, 42, 41));
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  auto& tag = tags.detections.emplace_back();
  tag.family = "tag36h11";
  tag.id = 0;
  for (int i = 0; i < 4; ++i)
  {
    tag.corners[i].x = (i == 0 || i == 3) ? 64.5 : 144.5;
    tag.corners[i].y = i < 2 ? 144.5 : 64.5;
  }
  Query::Response pose;
  pose.hallway_valid = true;
  pose.hallway =
      Distribution(cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(0, 0, -2)), cv::Matx33d::zeros(), 0);
  hallway.Draw(pixels, &pose, &tags, 1.);
  EXPECT_EQ(pixels.at<cv::Vec3b>(104, 68), cv::Vec3b(43, 42, 41));
  EXPECT_EQ(pixels.at<cv::Vec3b>(104, 62), cv::Vec3b(208, 224, 64));
  EXPECT_EQ(pixels.at<cv::Vec3b>(79, 79), cv::Vec3b(255, 255, 255));
  EXPECT_EQ(pixels.at<cv::Vec3b>(79, 99), cv::Vec3b(0, 0, 0));
  cv::Mat next(1080, 1920, CV_8UC3, cv::Scalar(43, 42, 41));
  hallway.Draw(next, &pose, nullptr, 1.5);
  EXPECT_EQ(cv::norm(pixels, next, cv::NORM_INF), 0.);
}

TEST(TrainOverlay, HallwayRendersOnlyValidCarOverDepth)
{
  Scene scene(SurveyPath());
  auto state = Observation(10, .128);
  auto reply = StaticScene(scene);
  Overlay hallway(Overlay::View::Hallway);
  cv::Mat pixels(1080, 1920, CV_8UC3, cv::Scalar(71, 44, 28));
  cv::Mat original = pixels.clone();
  hallway.Draw(pixels, &reply, nullptr, 10.);
  EXPECT_EQ(cv::norm(pixels, original, cv::NORM_INF), 0.);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  hallway.Draw(pixels, &reply, nullptr, 10.);
  EXPECT_GT(cv::norm(pixels, original, cv::NORM_INF), 0.);
  original = pixels.clone();
  pixels.setTo(cv::Scalar(71, 44, 28));
  SetCar(reply, scene, state);
  hallway.Draw(pixels, &reply, nullptr, 10.);
  const cv::Rect car(1520, 440, 95, 95);
  // Observation provenance must not propagate the Station palette.
  reply.track.cameras = reply.track.STATION;
  auto fromStation = cv::Mat(pixels.size(), pixels.type(), cv::Scalar(71, 44, 28));
  hallway.Draw(fromStation, &reply, nullptr, 10.);
  EXPECT_EQ(cv::norm(fromStation, pixels, cv::NORM_INF), 0.);
  cv::Mat turquoise;
  cv::inRange(pixels(car), cv::Scalar(208, 224, 64), cv::Scalar(208, 224, 64), turquoise);
  EXPECT_GT(cv::countNonZero(turquoise), 0);
  EXPECT_GT(cv::norm(pixels(car), original(car), cv::NORM_INF), 50.);
  original(car).copyTo(pixels(car));
  EXPECT_EQ(cv::norm(pixels, original, cv::NORM_INF), 0.);
}

TEST(TrainScene, HangingPrintCannotEstablishOrConfirmCameraRegistration)
{
  Scene scene(SurveyPath());
  const auto pose = scene.hallway;
  Corners observed(scene.prints.size());
  auto& paper = observed[7].emplace();
  for (int j = 0; j < 4; ++j)
    paper[j] =
        Lens{scene.hallwayK}.Project(pose * cv::Vec3d(scene.hallwayTags.ptr<double>(28 + j)));
  EXPECT_FALSE(ConfirmsHallway(scene, observed, pose));
  auto& fixed = observed[1].emplace();
  for (int j = 0; j < 4; ++j)
    fixed[j] = Lens{scene.hallwayK}.Project(pose * cv::Vec3d(scene.hallwayTags.ptr<double>(4 + j)));
  EXPECT_FALSE(RegisterHallway(scene, observed, pose));
  for (auto& p : paper)
    p.x += 70.;
  EXPECT_TRUE(ConfirmsHallway(scene, observed, pose));
}

TEST(TrainScene, HallwayTracksARelocatedCameraWithoutTagZero)
{
  Scene scene(SurveyPath());
  const auto initial = scene.hallway;
  const cv::Affine3d motion(cv::Vec3d(.03, -.055, .04), cv::Vec3d(.125, -.04, .035));
  const auto moved = motion * initial;
  Corners detections(scene.prints.size());
  for (int id : {1, 5, 8, 9})
  {
    auto& quad = detections[id].emplace();
    for (int j = 0; j < 4; ++j)
      quad[j] = Lens{scene.hallwayK}.Project(moved *
                                             cv::Vec3d(scene.hallwayTags.ptr<double>(id * 4 + j)));
  }
  auto pose = RegisterHallway(scene, detections, initial);
  ASSERT_TRUE(pose);
  EXPECT_LT(cv::norm(pose->matrix - moved.matrix), 1e-5);
  for (auto& p : *detections[9])
    p.x += 85;
  pose = RegisterHallway(scene, detections, initial);
  ASSERT_TRUE(pose);
  EXPECT_LT(cv::norm(pose->matrix - moved.matrix), 1e-5);
  detections[9].reset();
  detections[8].reset();
  EXPECT_TRUE(RegisterHallway(scene, detections, initial));
  detections[5].reset();
  EXPECT_FALSE(RegisterHallway(scene, detections, initial));
}

TEST(TrainScene, HallwayCanConfirmButNotRelocateFromOnePrint)
{
  Scene scene(SurveyPath());
  const auto optical = scene.hallway;
  Corners seen(scene.prints.size());
  for (int id : {1, 5, 8})
  {
    auto& quad = seen[id].emplace();
    for (int j = 0; j < 4; ++j)
      quad[j] = Lens{scene.hallwayK}.Project(optical *
                                             cv::Vec3d(scene.hallwayTags.ptr<double>(4 * id + j)));
  }
  // Covering 9 still leaves enough baseline for a fresh solution
  const auto pose = RegisterHallway(scene, seen, {});
  ASSERT_TRUE(pose);
  seen[5].reset();
  seen[8].reset();
  EXPECT_FALSE(RegisterHallway(scene, seen, {}));
  (*seen[1])[0].x += .5;
  EXPECT_TRUE(ConfirmsHallway(scene, seen, *pose));
  (*seen[1])[2].y += 8;
  EXPECT_FALSE(ConfirmsHallway(scene, seen, *pose));
  seen[1].reset();
  EXPECT_FALSE(ConfirmsHallway(scene, seen, *pose));
}

TEST(TrainOverlay, RailroadTieFootprintsAndJointSeparatorsFollowEveryPiece)
{
  Scene scene(SurveyPath());
  Rails rails(scene);
  // Look down at each piece at about two pixels per mm. Use the surveyed
  // quarter points even on bends, including the last return to J0.
  const Lens lens{{2000, 0, 200, 0, 2000, 200, 0, 0, 1}};
  const cv::Matx33d down(1, 0, 0, 0, -1, 0, 0, 0, -1);
  for (int i = 0; i + 1 < scene.JointCount(); ++i)
  {
    SCOPED_TRACE(i);
    const double start = scene.Distance(i);
    const double length = scene.Distance(i + 1) - start;
    const auto eye = scene.Contact(start + length / 2) + cv::Vec3d(0, 0, 1);
    const cv::Affine3d camera(down, -down * eye);
    cv::Mat image = cv::Mat::zeros(400, 400, CV_8UC3);
    rails.Draw(image, camera, lens);
    // Each running surface passes over the amber line at the joint
    const auto tangent = scene.PlanDerivative(i);
    const auto across = cv::normalize(cv::Vec3d(-tangent[1], tangent[0], 0));
    for (const double offset : {-.020, .020})
    {
      const auto contact = scene.Contact(start) + across * offset;
      const auto pixel = cv::Point(lens.Project(camera * contact));
      EXPECT_GT(image.at<cv::Vec3b>(pixel)[0], 160);
    }
    auto sample = [&](double s)
    {
      // Tie tops sit two plates below the wheel contact
      const auto top = scene.Contact(s) - cv::Vec3d(0, 0, .0064);
      return image.at<cv::Vec3b>(cv::Point(lens.Project(camera * top)));
    };
    for (int j = 0; j < 4; ++j)
    {
      SCOPED_TRACE(j);
      const double s = start + length * j / 4;
      const auto center = sample(s);
      // Only the joint has an amber line through the tie
      EXPECT_EQ(center[2] > center[0] + 60, j == 0);
      // A 16 mm tie extends 8 mm either side, including both ends
      // where successive pieces each contribute a single stud row.
      for (const double side : {-1., 1.})
      {
        EXPECT_GT(sample(s + side * .006)[0], 40);
        EXPECT_EQ(sample(s + side * .011), cv::Vec3b());
      }
    }
  }
}

TEST(TrainOverlay, StationDrawsCellsAndRailsBelowBrightOutlinedCar)
{
  Scene scene(SurveyPath());
  auto reply = StaticScene(scene);
  Overlay station(Overlay::View::Station);
  const cv::Scalar background(24, 24, 24);
  cv::Mat empty(480, 640, CV_8UC3, background);
  cv::Mat rails = empty.clone();
  DrawSurvey(station, rails, &reply);
  EXPECT_GT(rails.at<cv::Vec3b>(58, 203)[0], 120);
  EXPECT_LT(rails.at<cv::Vec3b>(58, 174)[0], 30);
  EXPECT_GT(rails.at<cv::Vec3b>(219, 239)[0], 120);
  EXPECT_LT(rails.at<cv::Vec3b>(219, 213)[0], 30);
  EXPECT_GT(cv::norm(rails.rowRange(350, 450), empty.rowRange(350, 450), cv::NORM_INF), 90);
  auto car = empty.clone();
  SetCar(reply, scene, Observation(1, .128));
  DrawSurvey(station, car, &reply);
  cv::Mat mask;
  const auto rim = cv::Scalar(208, 224, 64);
  cv::inRange(car, rim, rim, mask);
  EXPECT_GT(cv::countNonZero(mask.rowRange(255, 460)), 1200);
  cv::inRange(car, cv::Scalar(0, 140, 190), cv::Scalar(65, 255, 255), mask);
  EXPECT_GT(cv::countNonZero(mask), 10000);
  EXPECT_GT(cv::norm(rails.rowRange(350, 450), car.rowRange(350, 450), cv::NORM_INF), 100);
}

TEST(TrainOverlay, ViridisFallbackIsConservativeAndIgnoresUnknownColors)
{
  cv::Mat ramp(1, 256, CV_8U), colors;
  for (int i = 0; i < 256; ++i)
    ramp.at<uint8_t>(0, i) = i;
  cv::applyColorMap(255 - ramp, colors, cv::COLORMAP_VIRIDIS);
  colors.at<cv::Vec3b>(0, 0) = {0, 0, 0};
  colors.at<cv::Vec3b>(0, 1) = {208, 224, 64};
  const auto depth = DepthFromViridis(colors);
  for (int i : {0, 1, 255})
    EXPECT_EQ(depth.at<uint16_t>(0, i), 0);
  for (int i = 2; i < 255; ++i)
  {
    // At most two adjacent bins share a color, each about 18 mm wide
    EXPECT_GE(depth.at<uint16_t>(0, i), (i + .5) * 4500. / 255.);
    EXPECT_LE(depth.at<uint16_t>(0, i), cvCeil((i + 1.5) * 4500. / 255.));
  }
}

TEST(TrainOverlay, HallwayDepthClipsMeasuredAndReprojectedTagsIncludingLabels)
{
  Scene scene(SurveyPath());
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0.);
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  auto& tag = tags.detections.emplace_back();
  tag.id = 9;
  tag.family = "tag36h11";
  const auto camera = Transform(reply.hallway).inv();
  for (int j = 0; j < 4; ++j)
  {
    const auto point = camera * cv::Vec3d(scene.hallwayTags.ptr<double>(4 * tag.id + j));
    const auto pixel = Lens{scene.hallwayK}.Project(point);
    tag.corners[j].x = pixel.x + .5;
    tag.corners[j].y = pixel.y + .5;
  }
  const cv::Mat original(1080, 1920, CV_8UC3, cv::Scalar(32, 74, 126));
  const cv::Rect area(1280, 339, 65, 115);
  const cv::Rect label(1280, 339, 65, 39);
  for (bool registered : {false, true})
  {
    Overlay renderer(Overlay::View::Hallway);
    cv::Mat depth(original.size(), CV_16U, cv::Scalar(8000));
    auto draw = [&](bool detected)
    {
      auto image = original.clone();
      renderer.Draw(image, registered ? &reply : nullptr, detected ? &tags : nullptr, 1., {},
                    depth);
      return image;
    };
    const auto clear = draw(true);
    EXPECT_GT(cv::norm(clear(label), original(label), cv::NORM_INF), 100);
    depth.setTo(600);
    EXPECT_EQ(cv::norm(draw(true), original, cv::NORM_INF), 0);
    if (registered)
      EXPECT_EQ(cv::norm(draw(false), original, cv::NORM_INF), 0);
    depth.colRange(1306, 1920).setTo(0);
    auto expected = clear.clone();
    original.colRange(0, 1306).copyTo(expected.colRange(0, 1306));
    const auto split = draw(true);
    EXPECT_EQ(cv::norm(split(area), expected(area), cv::NORM_INF), 0);
    if (registered)
      EXPECT_EQ(cv::norm(draw(false)(area), expected(area), cv::NORM_INF), 0);
  }
}

TEST(TrainOverlay, ObliquePrintsKeepTheirWholeLabelsInFrontOfTheWall)
{
  Scene scene(SurveyPath());
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0.);
  Overlay renderer(Overlay::View::Hallway);
  cv::Mat depth = cv::Mat::zeros(1080, 1920, CV_16U);
  auto render = [&]()
  {
    cv::Mat image = cv::Mat::zeros(depth.size(), CV_8UC3);
    renderer.Draw(image, &reply, nullptr, 1., {}, depth);
    return image;
  };
  // ID 7 spans 2.19 to 2.36 m. Extending its almost edge-on plane across
  // the numeral would put its right strokes behind the 2.44 m wall.
  const cv::Rect seven(1035, 438, 40, 36);
  // The nearest corner of ID 9 is 3.09 m away. A 3.01 m wall return is
  // within the 90 mm allowance there, but not at its 3.14 m centre.
  const cv::Rect nine(1280, 345, 40, 35);
  const auto clear = render();
  depth(seven).setTo(2440);
  depth(nine).setTo(3010);
  const auto wall = render();
  depth(seven).setTo(1200);
  depth(nine).setTo(1200);
  const auto foreground = render();
  for (const auto label : {seven, nine})
  {
    EXPECT_GT(cv::norm(clear(label), cv::NORM_INF), 150);
    EXPECT_EQ(cv::norm(wall(label), clear(label), cv::NORM_INF), 0);
    EXPECT_EQ(cv::norm(foreground(label), cv::NORM_INF), 0);
  }
}

TEST(TrainOverlay, RegisteredForegroundOccludesRailsCarAndRim)
{
  Scene scene(SurveyPath());
  Overlay renderer(Overlay::View::Hallway);
  auto sceneAt = StaticScene(scene);
  sceneAt.hallway_valid = true;
  sceneAt.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0.);
  const cv::Mat original(1080, 1920, CV_8UC3, cv::Scalar(25, 80, 131));
  cv::Mat depth = cv::Mat::zeros(original.size(), CV_16U);
  auto draw = [&]()
  {
    auto image = original.clone();
    renderer.Draw(image, &sceneAt, nullptr, 10., {}, depth);
    return image;
  };
  const auto unknown = draw();
  EXPECT_GT(cv::norm(unknown, original, cv::NORM_INF), 100);
  depth.setTo(8000);
  EXPECT_EQ(cv::norm(draw(), unknown, cv::NORM_INF), 0);
  depth.colRange(0, 960).setTo(400);
  const auto split = draw();
  EXPECT_EQ(cv::norm(split.colRange(0, 960), original.colRange(0, 960), cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(split.colRange(960, 1920), unknown.colRange(960, 1920), cv::NORM_INF), 0);
  depth.setTo(400);
  EXPECT_EQ(cv::norm(draw(), original, cv::NORM_INF), 0);
  SetCar(sceneAt, scene, Observation(10, .128));
  EXPECT_EQ(cv::norm(draw(), original, cv::NORM_INF), 0);

  // A foreground edge must clip the body and its existing rim, without
  // tracing a new turquoise line where the person crosses the car.
  const cv::Rect car(1520, 440, 95, 95);
  depth.setTo(0);
  const auto full = draw();
  depth.setTo(8000);
  EXPECT_EQ(cv::norm(draw(), full, cv::NORM_INF), 0);
  cv::Mat rim;
  cv::inRange(full(car), cv::Scalar(208, 224, 64), cv::Scalar(208, 224, 64), rim);
  const auto outline = cv::boundingRect(rim);
  ASSERT_GT(outline.width, 12);
  const int cut = car.x + outline.x + outline.width / 2;
  depth.colRange(0, cut).setTo(400);
  const auto partial = draw();
  EXPECT_EQ(cv::norm(partial.colRange(0, cut), original.colRange(0, cut), cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(partial.colRange(cut, 1920), full.colRange(cut, 1920), cv::NORM_INF), 0);
}

TEST(TrainOverlay, OnlyFullBoardAddsOpenCvMarkers)
{
  Overlay station(Overlay::View::Station);
  cv::Mat base(480, 640, CV_8UC3, cv::Scalar::all(24));
  auto expected = base.clone();
  DrawSurvey(station, expected, nullptr);
  // Leave a clear scanline between the antialiased 13 px outlines
  std::vector<cv::Point2f> corners;
  for (int y = 1; y < 7; ++y)
    for (int x = 1; x < 9; ++x)
      corners.emplace_back(160 + 30 * x, 40 + 30 * y);
  auto complete = base.clone();
  DrawSurvey(station, complete, nullptr, corners);
  auto partial = base.clone();
  DrawSurvey(station, partial, nullptr, {corners.begin(), corners.end() - 1});
  EXPECT_EQ(cv::norm(partial, expected, cv::NORM_INF), 0);
  cv::drawChessboardCorners(expected, {8, 6}, corners, true);
  // The inset scales 640 pixels down to 500. All six connecting strokes
  // need a solid core with a dark edge and a miniature checkerboard corner.
  for (int y = 70; y <= 220; y += 30)
  {
    const auto color = complete.at<cv::Vec3b>(y, 205);
    for (int offset = -3; offset <= 3; ++offset)
      EXPECT_EQ(complete.at<cv::Vec3b>(y + offset, 205), color);
    EXPECT_GT(cv::norm(color, cv::NORM_INF), 240);
    EXPECT_LT(cv::norm(complete.at<cv::Vec3b>(y + 6, 205), cv::NORM_INF), 40);
    for (int x = 190; x <= 400; x += 30)
    {
      const cv::Point center(x, y);
      const bool even = ((x - 190) / 30 + (y - 70) / 30) % 2 == 0;
      for (int dx : {-1, 1})
        for (int dy : {-1, 1})
        {
          const bool black = (dx == dy) == even;
          for (int distance : {1, 4})
            EXPECT_EQ(complete.at<cv::Vec3b>(center + distance * cv::Point(dx, dy)),
                      cv::Vec3b::all(black ? 0 : 255));
        }
      // The 11 px color disk leaves a 4 px ring around the 7 px checker
      for (const auto& axis :
           {cv::Point(1, 0), cv::Point(-1, 0), cv::Point(0, 1), cv::Point(0, -1)})
        for (int radius : {8, 9, 10, 11})
          EXPECT_EQ(complete.at<cv::Vec3b>(center + radius * axis), color);
    }
  }
  // No colored return stroke through the gap between adjacent rows.
  for (int y = 85; y < 220; y += 30)
    EXPECT_EQ(cv::norm(complete.row(y), partial.row(y), cv::NORM_INF), 0.);
  EXPECT_GT(cv::norm(complete, partial, cv::NORM_L1),
            2.5 * cv::norm(expected, partial, cv::NORM_L1));
  EXPECT_GT(cv::norm(complete, partial, cv::NORM_INF), 150);
}

TEST(TrainOverlay, CornerQuartersTurnWithTheGrid)
{
  // At 45 degrees the first corner's black squares lie above and below it
  std::vector<cv::Point2f> corners;
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 8; ++x)
      corners.emplace_back(200 + 20 * (x - y), 80 + 20 * (x + y));
  Overlay station(Overlay::View::Station);
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(60, 90, 30));
  DrawSurvey(station, image, nullptr, corners);
  for (int sign : {-1, 1})
  {
    EXPECT_EQ(image.at<cv::Vec3b>(80 + sign * 6, 200), cv::Vec3b::all(0));
    EXPECT_EQ(image.at<cv::Vec3b>(80, 200 + sign * 6), cv::Vec3b::all(255));
    // Only the perimeter of the 7 px disk blends with the red stroke
    const auto edge = image.at<cv::Vec3b>(80 + sign * 7, 200);
    EXPECT_GT(edge[2], 0);
    EXPECT_LT(edge[2], 255);
    for (int radius : {8, 9, 10, 11})
      EXPECT_EQ(image.at<cv::Vec3b>(80 + sign * radius, 200), cv::Vec3b(32, 36, 255));
    EXPECT_LT(cv::norm(image.at<cv::Vec3b>(80 + sign * 13, 200), cv::NORM_INF), 40);
  }
}

TEST(TrainOverlay, ProjectedCheckerboardRowsStaySeparate)
{
  Scene scene(SurveyPath());
  const Lens station{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  std::vector<cv::Point2f> corners(48);
  // Move only Station by more than a square, leaving the viewing
  // camera and print fixed. The same corners must land on the print.
  const auto moved =
      cv::Affine3d(cv::Vec3d(.01, .03, .02), cv::Vec3d(.02, .005, 0)) * scene.stationFromBoard;
  for (int i = 0; i < 48; ++i)
    corners[i] = station.Project(moved * cv::Vec3d((i % 8 - 3.5) * .025, (2.5 - i / 8) * .025, 0));

  // A frontal projection gives exactly 40 pixels between corner rows.
  const Lens lens{cv::Matx33d(800, 0, 320, 0, 800, 240, 0, 0, 1)};
  const cv::Affine3d camera(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(0, 0, .5));
  for (auto style : {BoardStyle::Train, BoardStyle::Hallway})
  {
    cv::Mat plain(480, 640, CV_8UC3, cv::Scalar::all(50));
    auto marked = plain.clone();
    DrawProjectedBoard(plain, camera, lens, scene, style, {});
    DrawProjectedBoard(marked, camera, lens, scene, style, corners);
    for (int y = 140; y <= 340; y += 40)
    {
      EXPECT_GT(cv::norm(marked.at<cv::Vec3b>(y, 320), plain.at<cv::Vec3b>(y, 320), cv::NORM_INF),
                80.);
      for (int x = 180; x <= 460; x += 40)
      {
        // Match the underlying cells, even when the colored stroke hides them
        for (int dx : {-1, 1})
          for (int dy : {-1, 1})
          {
            const bool dark = plain.at<cv::Vec3b>(y + 12 * dy, x + 12 * dx)[0] < 128;
            EXPECT_EQ(marked.at<cv::Vec3b>(y + 5 * dy, x + 5 * dx), cv::Vec3b::all(dark ? 0 : 255));
          }
        EXPECT_NE(marked.at<cv::Vec3b>(y, x + 9), cv::Vec3b::all(255));
      }
      if (y < 340)
        EXPECT_EQ(cv::norm(marked.row(y + 20), plain.row(y + 20), cv::NORM_INF), 0.);
    }
  }
}

TEST(TrainOverlay, ProjectedRowsRequireAConsistentPlaneButNoRigidCameraFit)
{
  const Scene scene(SurveyPath());
  const Lens station{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  std::vector<cv::Point2f> corners;
  // A 3% horizontal stretch and a 1.6 px shift at the sixth corner put
  // just that corner outside the rigid fit while the grid remains planar.
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 8; ++x)
      corners.emplace_back(station.Project(
          scene.stationFromBoard * cv::Vec3d((x - 3.5) * .025 * 1.03, (2.5 - y) * .025, 0)));
  corners[5].y += 1.6f;
  ASSERT_FALSE(OASIS::LOCALIZATION::StationGrid(corners, scene.stationK, scene.stationD, {}));

  // The six rows of the frontal print run from y=140 to 340 in 40 px steps
  const Lens lens{cv::Matx33d(800, 0, 320, 0, 800, 240, 0, 0, 1)};
  const cv::Affine3d camera(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(0, 0, .5));
  auto render = [&](const std::vector<cv::Point2f>& points)
  {
    cv::Mat image(480, 640, CV_8UC3, cv::Scalar::all(50));
    DrawProjectedBoard(image, camera, lens, scene, BoardStyle::Train, points);
    return image;
  };
  const auto plain = render({});
  const auto marked = render(corners);
  for (int y = 140; y <= 340; y += 40)
    EXPECT_GT(cv::norm(marked.at<cv::Vec3b>(y, 320), plain.at<cv::Vec3b>(y, 320), cv::NORM_INF),
              80.);
  std::reverse(corners.begin(), corners.end());
  EXPECT_EQ(cv::norm(render(corners), marked, cv::NORM_INF), 0.);
  std::reverse(corners.begin(), corners.end());

  // Never fill in or retain an inconsistent observation
  corners[5].y += 2.f;
  EXPECT_EQ(cv::norm(render(corners), plain, cv::NORM_INF), 0.);
  std::fill(corners.begin(), corners.end(), cv::Point2f(300, 200));
  EXPECT_EQ(cv::norm(render(corners), plain, cv::NORM_INF), 0.);
  corners.pop_back();
  EXPECT_EQ(cv::norm(render(corners), plain, cv::NORM_INF), 0.);
}

TEST(TrainOverlay, StationCornersReprojectAtBothLiveWallLocations)
{
  Scene scene(SurveyPath());
  auto reply = StaticScene(scene);
  reply.hallway_valid = reply.falcon_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0.);
  // December 18 side-on Falcon pose expressed in T0
  const cv::Affine3d falcon(cv::Vec3d(-1.28267737725, 1.27137352326, -1.11807775444),
                            cv::Vec3d(-0.79526492762, 0.19131555118, 0.40888808408));
  reply.falcon = Distribution(falcon, cv::Matx33d::zeros(), 0.);
  const Lens lens{scene.stationK, cv::Vec<double, 5>(scene.stationD.ptr<double>())};
  std::vector<cv::Point2f> corners;
  for (int y = 1; y <= 6; ++y)
    for (int x = 1; x <= 8; ++x)
      corners.emplace_back(
          lens.Project(scene.stationFromBoard * cv::Vec3d((x - 4.5) * .025, (3.5 - y) * .025, 0)));
  for (auto view : {Overlay::View::Falcon, Overlay::View::Hallway})
  {
    Overlay renderer(view);
    const cv::Rect wall =
        view == Overlay::View::Falcon ? cv::Rect(1095, 611, 44, 162) : cv::Rect(1494, 443, 43, 68);
    const cv::Mat base(1080, 1920, CV_8UC3, cv::Scalar::all(58));
    auto fixed = base.clone(), marked = base.clone(), missed = base.clone();
    renderer.Draw(fixed, &reply, nullptr, 10.);
    renderer.Draw(marked, &reply, nullptr, 10.1, corners);
    renderer.Draw(missed, &reply, nullptr, 10.2);
    EXPECT_GT(cv::norm(fixed(wall), base(wall), cv::NORM_INF), 120);
    EXPECT_GT(cv::norm(marked(wall), fixed(wall), cv::NORM_INF), 80);
    // Each distant marker must retain both diagonals of a 2x2 checker
    cv::Mat black, white;
    cv::inRange(marked(wall), cv::Scalar::all(0), cv::Scalar::all(0), black);
    cv::inRange(marked(wall), cv::Scalar::all(255), cv::Scalar::all(255), white);
    int markers = 0;
    for (int y = 1; y < wall.height; ++y)
      for (int x = 1; x < wall.width; ++x)
      {
        const cv::Rect block(x - 1, y - 1, 2, 2);
        if (cv::countNonZero(black(block)) == 2 && cv::countNonZero(white(block)) == 2 &&
            black.at<uchar>(y, x) == black.at<uchar>(y - 1, x - 1))
          ++markers;
      }
    EXPECT_EQ(markers, 48);
    if (view == Overlay::View::Falcon)
    {
      cv::Mat red;
      cv::inRange(marked(wall), cv::Scalar(0, 0, 248), cv::Scalar(50, 50, 255), red);
      EXPECT_GT(cv::countNonZero(red), 100);
    }
    if (view == Overlay::View::Hallway)
    {
      // Clip the detected RGB rows, dots and board at the same edge
      cv::Mat near(base.size(), CV_16U, cv::Scalar(500));
      auto covered = base.clone();
      renderer.Draw(covered, &reply, nullptr, 10.3, corners, near);
      EXPECT_EQ(cv::norm(covered, base, cv::NORM_INF), 0);
      near.colRange(1515, 1920).setTo(0);
      auto partial = base.clone();
      renderer.Draw(partial, &reply, nullptr, 10.4, corners, near);
      EXPECT_EQ(cv::norm(partial.colRange(0, 1515), base.colRange(0, 1515), cv::NORM_INF), 0);
      EXPECT_EQ(cv::norm(partial.colRange(1515, 1920), marked.colRange(1515, 1920), cv::NORM_INF),
                0);
    }
    EXPECT_EQ(cv::norm(missed, fixed, cv::NORM_INF), 0);
    fixed(wall).copyTo(marked(wall));
    EXPECT_EQ(cv::norm(marked, fixed, cv::NORM_INF), 0);
  }
}

TEST(TrainOverlay, ObliqueViewKeepsBothLampFacesInFrontOfCabinet)
{
  Scene scene(SurveyPath());
  auto reply = StaticScene(scene);
  SetCar(reply, scene, Observation(1, .128));
  // Look along the instrument wall from the red end, with the rightmost
  // lamp farther from the camera than the centre of the underlying brick.
  const cv::Affine3d fromCar(cv::Matx33d(.8, -.6, 0, 0, 0, -1, .6, .8, 0),
                             cv::Vec3d(-.0632, .072, .30));
  reply.falcon_valid = true;
  reply.falcon = Distribution(Transform(reply.boxcar) * fromCar.inv(), cv::Matx33d::zeros(), 0.);
  Overlay renderer(Overlay::View::Falcon);
  cv::Mat frame(1080, 1920, CV_8UC3, cv::Scalar::all(24));
  renderer.Draw(frame, &reply, nullptr, 1.);
  const auto lamp = [&](double x)
  {
    const cv::Point pixel = Lens{scene.falconK}.Project(fromCar * cv::Vec3d(x, -.0189, .0576));
    return frame.at<cv::Vec3b>(pixel);
  };
  const auto red = lamp(.123), green = lamp(.147);
  EXPECT_GT(red[2], 3 * red[1]);
  EXPECT_GT(green[1], 3 * green[2]);
  EXPECT_GT(green[1], 85);
}

TEST(StationInset, StateRequiresCurrentImageAndIndependentPhysicalEvidence)
{
  const int64_t ns = 1000000000;
  StationObserver observer;
  cv::Mat blank(480, 640, CV_8UC3, cv::Scalar::all(18));
  cv::Mat panel = blank.clone();
  panel(cv::Rect(132, 201, 306, 173)).setTo(cv::Scalar(12, 110, 165));
  for (int y : {291, 355})
    panel(cv::Rect(132, y - 5, 306, 10)).setTo(cv::Scalar::all(9));
  for (int x : {182, 347})
    panel(cv::Rect(x, 255, 21, 27)).setTo(cv::Scalar::all(25));
  const auto direct = observer.Observe(panel, ns);
  ASSERT_EQ(direct.kind, Sight::Direct);
  EXPECT_EQ(Interpret(direct, ns, Localization::Measured), Outline::Localized);
  EXPECT_EQ(Interpret(direct, ns, Localization::Absent), Outline::None);
  EXPECT_EQ(Interpret(direct, ns + 1, Localization::Measured), Outline::None);
  for (const auto& [state, color] :
       std::vector<std::pair<Localization, cv::Vec3b>>{{Localization::Conflict, {48, 59, 255}},
                                                       {Localization::Measured, {118, 230, 0}},
                                                       {Localization::Unavailable, {0, 214, 255}}})
  {
    cv::Mat actual = panel.clone();
    DrawStationSight(actual, direct, ns, state, direct.silhouette);
    cv::Mat expected = panel.clone(), rim;
    cv::dilate(direct.silhouette, rim, RimBrush());
    cv::subtract(rim, direct.silhouette, rim);
    expected.setTo(cv::Scalar(color), rim);
    EXPECT_EQ(cv::norm(expected, actual, cv::NORM_INF), 0.);
  }
  auto conflict = panel.clone();
  DrawStationSight(conflict, direct, ns, Localization::Measured,
                   cv::Mat::zeros(panel.size(), CV_8U));
  auto expected = panel.clone();
  PaintImageSight(expected, direct, ns, Localization::Conflict);
  EXPECT_EQ(cv::norm(expected, conflict, cv::NORM_INF), 0.);
  // Attenuate below the direct contrast test without moving either texture.
  cv::Mat dim;
  panel.convertTo(dim, CV_8U, .08);
  auto prediction = observer.Observe(dim, ns + 66000000);
  ASSERT_EQ(prediction.kind, Sight::Associated);
  EXPECT_EQ(Interpret(prediction, prediction.exposureNs, Localization::Measured),
            Outline::Prediction);
  EXPECT_EQ(Interpret(prediction, prediction.exposureNs, Localization::Conflict), Outline::None);
  cv::Mat tracked = dim.clone(), orange, yellow;
  DrawStationSight(tracked, prediction, prediction.exposureNs, Localization::Unavailable, {});
  cv::inRange(tracked, cv::Scalar(0, 145, 255), cv::Scalar(0, 145, 255), orange);
  cv::inRange(tracked, cv::Scalar(0, 214, 255), cv::Scalar(0, 214, 255), yellow);
  EXPECT_GT(cv::countNonZero(orange), 0);
  EXPECT_EQ(cv::countNonZero(yellow), 0);
  prediction.exposureNs = ns + 135000000;
  EXPECT_EQ(Interpret(prediction, prediction.exposureNs, Localization::Unavailable),
            Outline::Prediction);
  ++prediction.exposureNs;
  EXPECT_EQ(Interpret(prediction, prediction.exposureNs, Localization::Unavailable), Outline::None);
  EXPECT_EQ(observer.Observe(dim, ns + 135000001).kind, Sight::Expired);
  EXPECT_EQ(observer.Observe(panel, ns + 160000000).kind, Sight::Direct);
  EXPECT_EQ(observer.Observe(blank, ns + 190000000).kind, Sight::Unknown);
  EXPECT_EQ(observer.Observe(panel, ns + 190000000).kind, Sight::Unknown);
  EXPECT_EQ(observer.Observe(panel, ns + 220000000).kind, Sight::Direct);
}

TEST(StationInset, EvidenceMayFollowPoseButMustMatchMapAndExposure)
{
  constexpr int64_t ns = 1000000000;
  constexpr int64_t map = 1000000;
  std::deque<StationSupport> history;
  const auto support = [&] { return StationSupportAt(history, ns, map); };
  const auto qualified = [&] { return StationLocation(ns, true, true, ns, ns, true, support()); };
  // Pose and board have arrived, but only yesterday's evidence is ready
  history.push_front({ns - 1, Localization::Measured, map, 2, 1});
  history.push_front({ns, Localization::Measured, map - 1, 2, 1});
  EXPECT_TRUE(AwaitStationEvidence(true, false, true, support()));
  EXPECT_EQ(qualified(), Localization::Unavailable);
  EXPECT_FALSE(AwaitStationEvidence(false, true, true, support()));
  history.push_front({ns, Localization::Measured, map, 2, 1});
  EXPECT_FALSE(AwaitStationEvidence(true, false, true, support()));
  EXPECT_EQ(qualified(), Localization::Measured);
  EXPECT_EQ(StationLocation(ns, false, true, ns, ns, true, support()), Localization::Unavailable);
  EXPECT_EQ(StationLocation(ns, true, false, ns, ns, true, support()), Localization::Unavailable);
  EXPECT_EQ(StationLocation(ns, true, true, ns - 1, ns, true, support()),
            Localization::Unavailable);
  EXPECT_EQ(StationLocation(ns, true, true, ns, ns + 1, true, support()),
            Localization::Unavailable);
  EXPECT_EQ(StationLocation(ns, true, true, ns, ns, false, support()), Localization::Unavailable);
  history.push_front({ns, Localization::Measured, map, 2, 2});
  EXPECT_EQ(qualified(), Localization::Conflict);
  history.pop_front();
  history.push_back({ns, Localization::Conflict, map, 2, 1});
  EXPECT_EQ(qualified(), Localization::Conflict);
}

TEST(StationInset, MeshCannotMoveOrSubstituteForTheVisibleCar)
{
  StationSight direct;
  direct.kind = Sight::Direct;
  direct.observedNs = direct.exposureNs = 100;
  direct.panel = {120, 180, 300, 200};
  direct.silhouette = cv::Mat::zeros(480, 640, CV_8U);
  direct.silhouette(direct.panel).setTo(255);
  const auto render = [&](Localization state, const cv::Mat& mesh)
  {
    cv::Mat canvas = cv::Mat::zeros(480, 640, CV_8UC3);
    DrawStationSight(canvas, direct, 100, state, mesh);
    return canvas;
  };
  cv::Mat good = cv::Mat::zeros(480, 640, CV_8U);
  good(direct.panel + cv::Point(8, 0)).setTo(255);
  ASSERT_TRUE(StationAgreement(direct, good));
  const auto yellow = render(Localization::Unavailable, {});
  EXPECT_EQ(cv::norm(yellow, render(Localization::Unavailable, good), cv::NORM_INF), 0);
  const auto green = render(Localization::Measured, direct.silhouette);
  EXPECT_EQ(cv::norm(green, render(Localization::Measured, good), cv::NORM_INF), 0);
  cv::Mat hollow = cv::Mat::zeros(good.size(), CV_8U);
  cv::rectangle(hollow, direct.panel, cv::Scalar(255), 3);
  const auto conflict = render(Localization::Conflict, {});
  EXPECT_FALSE(StationAgreement(direct, hollow));
  EXPECT_EQ(cv::norm(conflict, render(Localization::Measured, hollow), cv::NORM_INF), 0);
  EXPECT_FALSE(StationAgreement(direct, cv::Mat(good.size(), CV_8U, cv::Scalar(255))));
  direct.kind = Sight::Associated;
  direct.observedNs = 80;
  EXPECT_EQ(cv::norm(render(Localization::Unavailable, good), render(Localization::Unavailable, {}),
                     cv::NORM_INF),
            0);
}

TEST(StationInset, FaceEdgesDoNotFollowTheGrilleOrPreviousImage)
{
  StationObserver observer;
  int64_t ns = 1000000000;
  for (auto color : {cv::Scalar(25, 118, 180), cv::Scalar(76, 22, 131), cv::Scalar(92, 41, 98)})
  {
    for (int x : {70, 99, 143, 205})
    {
      cv::Mat im(480, 640, CV_8UC3, cv::Scalar(100, 45, 80));
      im.rowRange(260, 480).setTo(cv::Scalar::all(9));
      const cv::Rect body(x, 197, 306, 182);
      im(body).setTo(color);
      for (int y : {291, 355})
        im(cv::Rect(x, y - 5, 306, 10)).setTo(cv::Scalar::all(8));
      im(cv::Rect(x, 321, 66, 14)).setTo(cv::Scalar::all(10));
      im(cv::Rect(x + 120, 171, 70, 26)).setTo(color);
      const auto hit = observer.Observe(im, ns += 33000000);
      ASSERT_EQ(hit.kind, Sight::Direct);
      const auto box = cv::boundingRect(hit.silhouette);
      EXPECT_NEAR(box.x, x, 4);
      EXPECT_NEAR(box.br().x, body.br().x, 4);
      EXPECT_NEAR(box.y, 171, 4);
      EXPECT_NEAR(box.br().y, body.br().y, 4);
    }
  }
  const cv::Mat blank(480, 640, CV_8UC3, cv::Scalar::all(9));
  EXPECT_EQ(observer.Observe(blank, ns + 33000000).kind, Sight::Unknown);
}


TEST(StationInset, AClippedCabAndRailingKeepTheirSupportedCorners)
{
  const cv::Scalar paint(25, 118, 180);
  for (bool flip : {false, true})
  {
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar::all(9));
    // Only the raised part reaches the frame boundary at roof height.
    // A little paint from the side precedes the outer railing.
    frame(cv::Rect(0, 189, 172, 189)).setTo(paint);
    frame(cv::Rect(0, 165, 37, 24)).setTo(paint);
    frame(cv::Rect(172, 297, 14, 15)).setTo(paint);
    frame(cv::Rect(196, 312, 10, 63)).setTo(paint);
    frame(cv::Rect(201, 312, 20, 19)).setTo(paint);
    if (flip)
      cv::flip(frame, frame, 1);
    auto mask = StationBody(frame, {flip ? 500 : 30, 200, 110, 160}, 284).Fit();
    ASSERT_FALSE(mask.empty());
    if (flip)
      cv::flip(mask, mask, 1);
    EXPECT_NEAR(cv::boundingRect(mask).y, 165, 3);
    EXPECT_NEAR(cv::boundingRect(mask).br().x, 221, 3);
    EXPECT_NE(mask.at<uchar>(173, 16), 0);
    EXPECT_EQ(mask.at<uchar>(173, 65), 0);
  }
}

TEST(StationInset, SparseReflectionsCannotRemoveOrDuplicateTheCab)
{
  for (bool flip : {false, true})
  {
    const cv::Scalar yellow(25, 118, 180);
    cv::Mat frame(480, 640, CV_8UC3, cv::Scalar::all(9));
    frame(cv::Rect(105, 197, 306, 182)).setTo(yellow);
    frame(cv::Rect(225, 171, 70, 26)).setTo(yellow);
    const auto draw = [&]()
    {
      cv::Mat view;
      if (flip)
        cv::flip(frame, view, 1);
      else
        view = frame;
      auto mask = StationBody(view, {flip ? 270 : 150, 200, 220, 170}, 291).Fit();
      if (flip && !mask.empty())
        cv::flip(mask, mask, 1);
      return mask;
    };
    auto clear = draw();
    ASSERT_FALSE(clear.empty());
    ASSERT_NE(clear.at<uchar>(178, 258), 0);
    // A single bright fitting over a lower deck, far from the raised cab.
    frame(cv::Rect(135, 168, 6, 12)).setTo(yellow);
    auto glint = draw();
    ASSERT_FALSE(glint.empty());
    EXPECT_NE(glint.at<uchar>(178, 258), 0);
    EXPECT_EQ(glint.at<uchar>(178, 137), 0);
    // Substantial competing evidence must not be joined into a false roof.
    frame(cv::Rect(135, 168, 36, 28)).setTo(yellow);
    auto competing = draw();
    ASSERT_FALSE(competing.empty());
    EXPECT_EQ(competing.at<uchar>(178, 200), 0);
  }
}

TEST(StationInset, BoundedPaintingMatchesTheWholeFrameAtEveryBorder)
{
  for (int x : {0, 2, 197, 601})
    for (int y : {0, 3, 302, 429})
    {
      StationSight s;
      s.kind = Sight::Direct;
      s.observedNs = s.exposureNs = 300000000;
      s.panel = {x + 10, y + 8, 20, 31};
      s.silhouette = cv::Mat::zeros(480, 640, CV_8U);
      s.silhouette(cv::Rect(x, y, 39, 51)).setTo(255);
      s.silhouette(cv::Rect(x + 5, y + 14, 17, 8)).setTo(0);
      for (auto state : {Localization::Unavailable, Localization::Measured, Localization::Conflict})
      {
        cv::Mat actual(480, 640, CV_8UC3, cv::Scalar(4, 66, 107));
        auto expected = actual.clone();
        cv::Mat rim;
        cv::dilate(s.silhouette, rim, RimBrush());
        cv::subtract(rim, s.silhouette, rim);
        PaintStationRim(expected, rim, Interpret(s, s.exposureNs, state), 0);
        PaintImageSight(actual, s, s.exposureNs, state);
        EXPECT_EQ(cv::norm(actual, expected, cv::NORM_INF), 0);
      }
    }
}

TEST(StationInset, AClippedRailNeedsDarkSpaceAboveTheGrip)
{
  for (bool right : {false, true})
  {
    cv::Mat red(480, 640, CV_8U, cv::Scalar(10));
    const int x = right ? 640 - 24 : 0;
    red(cv::Rect(x, 316, 24, 36)).setTo(100);
    EXPECT_FALSE(StationTip(red, right).empty());
    // Wide foreground covers the aperture and the top of the grip.
    red(cv::Rect(right ? 590 : 0, 280, 50, 36)).setTo(100);
    EXPECT_TRUE(StationTip(red, right).empty());
  }
}

TEST(StationInset, RegistrationOutcomesRemainDistinct)
{
  const auto sample = [](const std::string& mode, const std::string& rail)
  {
    return ReadStationSupport("v1 71 72 73 5 8 6 0 " + mode +
                              " 8 71 1 survey 640 480 500 0 310 0 510 290 0 0 1 0 0 0 0 0 " + rail +
                              " nan nan nan nan 0");
  };
  EXPECT_FALSE(ReadStationSupport("v2 71 rejected"));
  ASSERT_TRUE(sample("full", "normal_only"));
  EXPECT_EQ(sample("full", "normal_only")->state, Localization::Measured);
  EXPECT_EQ(sample("missing", "insufficient")->state, Localization::Unavailable);
  EXPECT_EQ(sample("predicted", "normal_only")->state, Localization::Unavailable);
  EXPECT_EQ(sample("rejected", "insufficient")->state, Localization::Conflict);
  EXPECT_EQ(sample("partial", "displaced")->state, Localization::Conflict);
}

TEST(StationInset, EndRailingRequiresFreshSupportAndCannotSupplyAWorldFix)
{
  const int64_t ns = 1000000000;
  cv::Mat clear(480, 640, CV_8UC3, cv::Scalar::all(15));
  auto left = clear.clone();
  auto right = clear.clone();
  const cv::Scalar yellow(18, 110, 172);
  cv::fillConvexPoly(
      left, std::vector<cv::Point>{{45, 312}, {61, 312}, {61, 321}, {21, 381}, {1, 381}, {17, 349}},
      yellow);
  cv::fillConvexPoly(
      right, std::vector<cv::Point>{{610, 316}, {622, 316}, {634, 381}, {614, 381}, {606, 324}},
      yellow);
  for (const auto& frame : {left, right})
  {
    StationObserver observer;
    auto s = observer.Observe(frame, ns);
    ASSERT_EQ(s.kind, Sight::Direct);
    EXPECT_TRUE(s.endOnly);
    EXPECT_EQ(s.columns, 0);
    EXPECT_EQ(Interpret(s, ns, Localization::Measured), Outline::Image);
    EXPECT_EQ(Interpret(s, ns, Localization::Conflict), Outline::Conflict);
    EXPECT_EQ(Interpret(s, ns, Localization::Absent), Outline::None);
    EXPECT_EQ(Interpret(s, ns + 1, Localization::Measured), Outline::None);
    auto actual = frame.clone(), expected = frame.clone();
    DrawStationSight(actual, s, ns, Localization::Measured,
                     cv::Mat(frame.size(), CV_8U, cv::Scalar(255)));
    PaintImageSight(expected, s, ns, Localization::Unavailable);
    EXPECT_EQ(cv::norm(expected, actual, cv::NORM_INF), 0.);
  }
  StationObserver observer;
  cv::Mat both;
  cv::max(left, right, both);
  EXPECT_EQ(observer.Observe(both, ns).kind, Sight::Ambiguous);
  auto tip = clear.clone();
  left(cv::Rect(48, 0, 32, 480)).copyTo(tip(cv::Rect(0, 0, 32, 480)));
  EXPECT_EQ(observer.Observe(tip, ns + 1).kind, Sight::Unknown);
  ASSERT_EQ(observer.Observe(left, ns + 2).kind, Sight::Direct);
  const auto last = observer.Observe(tip, ns + 66000000);
  EXPECT_EQ(last.kind, Sight::Associated);
  EXPECT_EQ(last.observedNs, ns + 2);
  EXPECT_EQ(observer.Observe(tip, ns + 100000000).kind, Sight::Unknown);
  EXPECT_EQ(observer.Observe(right, ns + 110000000).kind, Sight::Direct);
  EXPECT_EQ(observer.Observe(tip, ns + 120000000).kind, Sight::Unknown);
}
