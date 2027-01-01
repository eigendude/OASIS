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

TEST_F(HallwayViewTest, QuietHoldSurvivesOcclusionWithoutRenewingVisualSupport)
{
  Acquire();
  const auto empty = See(home, {});
  const auto paper = See(home, {7});
  const auto five = See(home, {5});
  for (int64_t i = 3; i <= 150; ++i)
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
  // A silent IMU must still release the pose on the first stale depth frame
  EXPECT_TRUE(view.At(15200 * MS));
  EXPECT_FALSE(view.At(15200 * MS + 1));
  EXPECT_EQ(view.RejectedThrough(), 15200 * MS + 1);
}

TEST_F(HallwayViewTest, AQuietIntervalCannotStartFromAnOldPair)
{
  view.Force(100 * MS, UP, COV);
  view.Observe(scene, 110 * MS, See(home, {5, 9}), camera);
  view.Force(200 * MS, UP, COV);
  EXPECT_TRUE(view.At(245 * MS));
  EXPECT_FALSE(view.At(245 * MS + 1));
  view.Force(300 * MS, UP, COV);
  EXPECT_FALSE(view.At(300 * MS));
}

TEST_F(HallwayViewTest, QuietHoldStillChecksTheOriginalCorners)
{
  Acquire();
  for (int i = 3; i <= 12; ++i)
    view.Force(i * 100 * MS, UP, COV);
  auto five = See(home, {5});
  auto& quad = *five[scene.Find("tag36h11", 5).value()];
  quad[0].x += .3;
  quad[1].x += .3;
  view.Observe(scene, 1210 * MS, five, {});
  ASSERT_TRUE(view.At(1210 * MS));
  EXPECT_EQ(view.At(1210 * MS)->source, 210 * MS);
  quad[0].x += .3;
  quad[1].x += .3;
  view.Observe(scene, 1277 * MS, five, {});
  EXPECT_FALSE(view.At(1277 * MS));
}

TEST_F(HallwayViewTest, OneClippedCornerDoesNotReleaseThePair)
{
  Acquire();
  // Rectified pixel changes from the last joint exposure during a walk
  // across the Kinect. The two prints reappeared separately.
  const auto partial = [&](int id, const Quad& delta)
  {
    auto corners = See(home, {id});
    auto& q = *corners[scene.Find("tag36h11", id).value()];
    for (size_t i = 0; i < q.size(); ++i)
      q[i] += delta[i];
    return corners;
  };
  const auto nine = partial(9, {{{-.295, .225}, {.201, .514}, {.293, -.353}, {-.119, -.247}}});
  auto five = partial(5, {{{-.330, -.131}, {-.108, -.030}, {-.245, -.409}, {1.163, 1.758}}});
  view.Observe(scene, 277 * MS, nine, {});
  ASSERT_TRUE(view.At(277 * MS));
  view.Force(300 * MS, UP, COV);
  view.Observe(scene, 344 * MS, five, {});
  for (int i = 4; i <= 100; ++i)
    view.Force(i * 100 * MS, UP, COV);
  ASSERT_TRUE(view.At(10000 * MS));
  EXPECT_EQ(view.At(10000 * MS)->source, 210 * MS);
  EXPECT_EQ(view.RejectedThrough(), 0);
  // Even one corner outside the full projection gate is a conflict
  five[scene.Find("tag36h11", 5).value()]->back().x += 4;
  view.Observe(scene, 10010 * MS, five, {});
  EXPECT_FALSE(view.At(10010 * MS));
}

TEST_F(HallwayViewTest, ClippedEdgeIsMissingEvidenceButACoherentShiftCancels)
{
  Acquire();
  auto five = See(home, {5});
  auto& q = *five[scene.Find("tag36h11", 5).value()];
  // Changes in rectified pixels on tag 5 just before it disappeared
  const Quad delta{{{.033, -.099}, {-.023, -.061}, {-.037, -1.758}, {.278, 6.253}}};
  for (size_t i = 0; i < q.size(); ++i)
    q[i] += delta[i];
  view.Observe(scene, 277 * MS, five, {});
  view.Force(300 * MS, UP, COV);
  view.Observe(scene, 344 * MS, See(home, {}), {});
  ASSERT_TRUE(view.At(344 * MS));
  EXPECT_EQ(view.At(344 * MS)->source, 210 * MS);
  EXPECT_EQ(view.RejectedThrough(), 0);
  q[2].y += 2 * 1.758;
  view.Observe(scene, 410 * MS, five, {});
  EXPECT_FALSE(view.At(410 * MS));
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
    EXPECT_FALSE(view.At(620 * MS));
    view.Observe(scene, 630 * MS, See(home, {5, 9}), camera);
    ASSERT_TRUE(view.At(630 * MS));
    EXPECT_EQ(view.At(630 * MS)->source, 630 * MS);
  }
}

TEST_F(HallwayViewTest, ADisplacedSingletonCancelsAndTwoSheetsRecover)
{
  for (int id : {1, 5, 8, 9})
  {
    view = {};
    Acquire();
    const auto moved =
        cv::Affine3d(cv::Vec3d(.006, -.012, .004), cv::Vec3d(.01, -.005, .015)) * home;
    view.Observe(scene, 277 * MS, See(moved, {id}), camera);
    EXPECT_FALSE(view.At(277 * MS));
    EXPECT_GE(view.RejectedThrough(), 277 * MS);
    const Camera updated{moved.inv(), camera.covariance};
    view.Observe(scene, 344 * MS, See(moved, {5, 9}), updated);
    ASSERT_TRUE(view.At(344 * MS));
    EXPECT_EQ(view.At(344 * MS)->camera.pose.matrix, updated.pose.matrix);
  }
}

TEST_F(HallwayViewTest, AQuietSingletonCanNeitherInitializeNorRenew)
{
  view.Force(100 * MS, UP, COV);
  view.Force(200 * MS, UP, COV);
  view.Observe(scene, 210 * MS, See(home, {5}), camera);
  EXPECT_FALSE(view.At(210 * MS));
  view.Observe(scene, 235 * MS, See(home, {5, 9}), camera);
  view.Observe(scene, 277 * MS, See(home, {5}), camera);
  ASSERT_TRUE(view.At(277 * MS));
  EXPECT_EQ(view.At(277 * MS)->source, 235 * MS);
  view.Force(300 * MS, UP + cv::Vec3d(.7, 0, 0), COV);
  EXPECT_FALSE(view.At(300 * MS));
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
  EXPECT_FALSE(reply->hallway_valid);
  // The intermediate bump must survive even when the next sample is quiet
  force(300, .6);
  force(400, 0);
  ASSERT_TRUE(display.Apply(scene, header(400), {}, reply));
  EXPECT_FALSE(reply->hallway_valid);
  EXPECT_FALSE(reply->boxcar_valid);
  EXPECT_EQ(playback.Update(now + 3s, true), 0.);
}
} // namespace
