/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/hallway_view.hpp"
#include "train/orbit_playback.hpp"
#include "train/overlay.hpp"

#include <gtest/gtest.h>

namespace
{
using namespace OASIS::TRAIN;
using namespace std::chrono_literals;
using Camera = OASIS::LOCALIZATION::Estimate;

constexpr int64_t MS = 1'000'000;
const cv::Vec3d UP(-.37, -9.66, -1.57);
const cv::Matx33d COV = cv::Matx33d::eye();

class HallwayViewTest : public testing::Test
{
protected:
  const Scene scene{SurveyPath()};
  const cv::Affine3d home = scene.hallway;
  const Camera camera{home.inv(), OASIS::LOCALIZATION::Cov::eye() * .001};
  HallwayView view;

  Corners See(const cv::Affine3d& optical, std::initializer_list<int> ids)
  {
    Corners corners(scene.prints.size());
    for (int id : ids)
    {
      const auto slot = scene.Find("tag36h11", id).value();
      auto& quad = corners[slot].emplace();
      for (int i = 0; i < 4; ++i)
        quad[i] = Lens{scene.hallwayK}.Project(
            optical * cv::Vec3d(scene.hallwayTags.ptr<double>(4 * slot + i)));
    }
    return corners;
  }

  void Acquire()
  {
    view.Force(100 * MS, UP, COV);
    view.Force(200 * MS, UP, COV);
    view.Observe(scene, 210 * MS, See(home, {5, 9}), camera);
  }
};

TEST_F(HallwayViewTest, KeepsReferenceWithoutTimeLimitWhileQuiet)
{
  Acquire();
  const auto empty = See(home, {});
  const auto paper = See(home, {7});
  const auto five = See(home, {5});
  for (int64_t i = 3; i <= 36000; ++i)
  {
    const int64_t ns = i * 100 * MS;
    view.Force(ns, UP + cv::Vec3d(0, .02 * (i % 2), 0), COV);
    view.Observe(scene, ns, i % 3 ? empty : i % 2 ? paper : five, {});
    const auto sample = view.At(ns);
    ASSERT_TRUE(sample);
    ASSERT_EQ(sample->source, 210 * MS);
    ASSERT_EQ(sample->camera.pose.matrix, camera.pose.matrix);
    EXPECT_GT(sample->camera.covariance(0, 0), camera.covariance(0, 0));
  }
  EXPECT_EQ(view.RejectedThrough(), 0);
}

TEST_F(HallwayViewTest, LatchesMovementAndSensorLossUntilVisualReacquisition)
{
  for (int reason = 0; reason < 5; ++reason)
  {
    SCOPED_TRACE(reason);
    view = {};
    Acquire();
    if (reason == 0)
      view.Force(300 * MS, UP + cv::Vec3d(.4, 0, 0), COV);
    if (reason == 1)
      view.Force(300 * MS, UP, cv::Matx33d::zeros());
    if (reason == 2)
      view.Force(300 * MS, {NAN, 0, 0}, COV);
    if (reason == 3)
      view.Force(401 * MS, UP, COV);
    EXPECT_FALSE(view.At(401 * MS));
    view.Force(500 * MS, UP, COV);
    view.Force(600 * MS, UP, COV);
    view.Observe(scene, 610 * MS, See(home, {7}), {});
    EXPECT_FALSE(view.At(610 * MS));
    view.Observe(scene, 620 * MS, See(home, {5}), {});
    ASSERT_TRUE(view.At(620 * MS));
    EXPECT_EQ(view.At(620 * MS)->source, 620 * MS);
  }
}

TEST_F(HallwayViewTest, HandMoveUsesFirstQuadWithoutWaitingForInertiaOrAnotherTag)
{
  for (int id : {1, 5, 8, 9})
  {
    SCOPED_TRACE(id);
    view = {};
    Acquire();
    const auto moved =
        cv::Affine3d(cv::Vec3d(.006, -.012, .004), cv::Vec3d(.01, -.005, .015)) * home;
    const auto seen = See(moved, {id});
    // A stale conditional pose must never hide the first displaced quad
    view.Observe(scene, 277 * MS, seen, camera);
    const auto result = view.At(277 * MS);
    HallwayFit first;
    RegisterHallway(scene, seen, {}, nullptr, nullptr, 0, &first);
    ASSERT_TRUE(result) << first.independent.result;
    EXPECT_TRUE(result->single);
    EXPECT_EQ(result->source, 277 * MS);
    EXPECT_LT(cv::norm(result->camera.pose.inv().matrix - moved.matrix), 1e-4);
    EXPECT_TRUE(ConfirmsHallway(scene, seen, result->camera.pose.inv()));
    if (id == 5)
      EXPECT_FALSE(RegisterHallway(scene, seen, home));
    view.Force(300 * MS, UP + cv::Vec3d(.7, 0, 0), COV);
    // A bump between RGB and depth ends the quiet hold, while the
    // just-fitted image remains drawable for the rest of its period.
    ASSERT_TRUE(view.At(315 * MS));
    EXPECT_EQ(view.At(315 * MS)->source, 277 * MS);
    const auto next = cv::Affine3d(cv::Vec3d(.01, -.025, .01), cv::Vec3d(.02, -.008, .03)) * home;
    view.Observe(scene, 344 * MS, See(next, {id}), {});
    HallwayFit trace;
    RegisterHallway(scene, See(next, {id}), {}, nullptr, nullptr, 0, &trace);
    ASSERT_TRUE(view.At(344 * MS)) << trace.independent.result;
    EXPECT_LT(cv::norm(view.At(344 * MS)->camera.pose.inv().matrix - next.matrix), 1e-4);
  }
}

TEST_F(HallwayViewTest, SingleFollowsSmallMovesWithoutChangingTheJointReference)
{
  view.Force(100 * MS, UP, COV);
  view.Force(200 * MS, UP, COV);
  const auto seen = [&](double pan, bool both)
  {
    const auto pose = cv::Affine3d(cv::Vec3d(0, pan, 0), cv::Vec3d()) * home;
    auto corners = See(pose, {5, 9});
    if (!both)
      corners[9].reset();
    // Fixed subpixel corner errors on the observed paper
    (*corners[5])[0].x += .25;
    (*corners[5])[1].y -= .27;
    (*corners[5])[2].x -= .20;
    return corners;
  };
  view.Observe(scene, 210 * MS, seen(0, true), camera);
  for (int step : {1, 2, 3})
  {
    // About one pixel per step, inside the optical confirmation gate
    const double pan = step * .001;
    const int64_t ns = (210 + 67 * step) * MS;
    if (step > 1)
      view.Force((100 + 100 * step) * MS, UP, COV);
    view.Observe(scene, ns, seen(pan, false), camera);
    const auto sample = view.At(ns);
    ASSERT_TRUE(sample);
    EXPECT_EQ(sample->source, ns);
    const auto movement = sample->camera.pose.inv() * camera.pose;
    EXPECT_LT(cv::norm(movement.translation()), 1e-4);
    EXPECT_NEAR(movement.rvec()[1], pan, 1e-5);
  }
}

TEST_F(HallwayViewTest, BumpEndsDirectViewOnTheFirstMissOrNextImageDeadline)
{
  for (bool missing : {false, true})
  {
    view = {};
    Acquire();
    const auto moved = cv::Affine3d(cv::Vec3d(0, .02, 0), cv::Vec3d()) * home;
    view.Observe(scene, 277 * MS, See(moved, {5}), {});
    view.Force(300 * MS, UP + cv::Vec3d(.6, 0, 0), COV);
    ASSERT_TRUE(view.At(315 * MS));
    if (missing)
      view.Observe(scene, 340 * MS, See(moved, {}), {});
    EXPECT_EQ(view.At(340 * MS).has_value(), !missing);
    EXPECT_FALSE(view.At(345 * MS));
  }
}

TEST_F(HallwayViewTest, InvalidSingleCancelsAndTvNeverInitializes)
{
  Acquire();
  auto corners = See(home, {5});
  auto& q = *corners[scene.Find("tag36h11", 5).value()];
  std::reverse(q.begin(), q.end());
  view.Observe(scene, 277 * MS, corners, {});
  EXPECT_FALSE(view.At(277 * MS));
  view.Observe(scene, 310 * MS, See(home, {7}), {});
  EXPECT_FALSE(view.At(310 * MS));
}

TEST_F(HallwayViewTest, StaleSceneAndOrbitCannotHideMotion)
{
  HallwayDisplay display;
  OrbitPlayback playback;
  const OrbitPlayback::Time now{};
  playback.SetHudOpen(true);
  playback.Start(now);
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;
  using Imu = sensor_msgs::msg::Imu;
  const auto header = [](int ms)
  {
    std_msgs::msg::Header h;
    h.frame_id = "kinect2_rgb_optical_frame";
    h.stamp = rclcpp::Time(ms * MS);
    return h;
  };
  auto force = [&](int ms, double x)
  {
    auto imu = std::make_shared<Imu>();
    imu->header = header(ms);
    imu->linear_acceleration.x = x;
    imu->linear_acceleration.y = -9.8;
    imu->linear_acceleration_covariance[0] = imu->linear_acceleration_covariance[4] =
        imu->linear_acceleration_covariance[8] = 1.;
    display.Add(imu);
  };
  const auto moved = cv::Affine3d(cv::Vec3d(.01, -.02, 0), cv::Vec3d()) * home;
  const auto tag = [&](int ms, const cv::Affine3d& pose)
  {
    auto msg = std::make_shared<Tags>();
    msg->header = header(ms);
    auto& d = msg->detections.emplace_back();
    d.family = "tag36h11";
    d.id = 5;
    const auto corners = See(pose, {5});
    for (size_t j = 0; j < 4; ++j)
    {
      const auto p = (*corners[5])[j];
      d.corners[j].x = p.x + .5;
      d.corners[j].y = p.y + .5;
    }
    display.Add(msg);
  };
  force(100, 0);
  force(200, 0);
  tag(210, home);
  tag(277, moved);
  auto reply = std::make_shared<Query::Response>();
  reply->hallway_valid = true;
  reply->hallway_observation = header(205);
  reply->hallway = OASIS::LOCALIZATION::Message(camera);
  EXPECT_FALSE(display.Apply(scene, header(276), {}, reply));
  EXPECT_LT(cv::norm(Transform(reply->hallway).matrix - camera.pose.matrix), 1e-4);
  ASSERT_TRUE(display.Apply(scene, header(277), {}, reply));
  playback.Live(now);
  EXPECT_FALSE(playback.Update(now, true));
  EXPECT_TRUE(reply->hallway_valid);
  EXPECT_LT(cv::norm(Transform(reply->hallway).inv().matrix - moved.matrix), 1e-4);
  // The intermediate bump must survive even when the next sample is quiet
  force(300, .6);
  force(400, 0);
  ASSERT_TRUE(display.Apply(scene, header(400), {}, reply));
  EXPECT_FALSE(reply->hallway_valid);
  EXPECT_FALSE(reply->boxcar_valid);
  EXPECT_EQ(playback.Update(now + 3s, true), 0.);
}
} // namespace
