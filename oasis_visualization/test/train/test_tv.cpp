/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "train/tv.hpp"

#include <bit>
#include <sstream>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

using namespace OASIS::TRAIN;
namespace
{
TEST(Display, LegacyStateNeedsAnExplicitSourceAndConvertsOnce)
{
  const std::string record = "1797657163053068069 2.64892 .32907 .87481 0 0 .6 .8";
  std::istringstream old(record), ambiguous(record), extra(record + " 12");
  EXPECT_THROW(ReadDisplay(ambiguous, false), std::invalid_argument);
  EXPECT_THROW(ReadDisplay(extra, true), std::invalid_argument);
  const auto value = ReadDisplay(old, true);
  EXPECT_LT(cv::norm(value.panel.translation() - cv::Vec3d(2.77692, .50907, .89401)), 1e-12);
  std::stringstream saved;
  WriteDisplay(saved, value);
  const auto restored = ReadDisplay(saved, false);
  EXPECT_EQ(restored.stamp, 1797657163053068069LL);
  EXPECT_LT(cv::norm(restored.panel.matrix - value.panel.matrix), 1e-12);
  std::istringstream wrong("oasis.tv/2 J1_base " + record);
  EXPECT_THROW(ReadDisplay(wrong, false), std::invalid_argument);
}

TEST(Display, FrontOnlyWithForeground)
{
  cv::Mat frame(240, 320, CV_8UC3, cv::Scalar::all(0));
  cv::Mat depth = cv::Mat::zeros(frame.size(), CV_16U);
  cv::Mat texture(90, 160, CV_8UC3, cv::Scalar(12, 34, 56));
  texture(cv::Rect(0, 0, 80, 45)).setTo(cv::Scalar(25, 75, 125));
  const cv::Matx33d k(300, 0, 160, 0, 300, 120, 0, 0, 1);
  const Display screen{cv::Affine3d{}, texture};
  const cv::Affine3d front(cv::Vec3d(CV_PI, 0, 0), cv::Vec3d(0, 0, 2));
  const cv::Affine3d back(cv::Vec3d(0, 0, CV_PI), cv::Vec3d(0, 0, 2));
  depth.col(130).setTo(1500);
  DrawDisplay(frame, screen, k, front, depth);
  EXPECT_EQ(frame.at<cv::Vec3b>(100, 120), cv::Vec3b(25, 75, 125));
  EXPECT_EQ(frame.at<cv::Vec3b>(100, 130), cv::Vec3b());
  EXPECT_EQ(frame.at<cv::Vec3b>(100, 200), cv::Vec3b(12, 34, 56));
  EXPECT_EQ(frame.at<cv::Vec3b>(140, 120), cv::Vec3b(12, 34, 56));
  EXPECT_EQ(frame.at<cv::Vec3b>(60, 120), cv::Vec3b());
  std::vector<uint64_t> cells(frame.total());
  const uint64_t near = (uint64_t{std::bit_cast<uint32_t>(1.f)} << 32) | 3;
  cells[100 * 320 + 210] = near;
  DrawDisplay(frame, screen, k, front, {}, cells);
  EXPECT_EQ(cells[100 * 320 + 210], near);
  EXPECT_EQ(cells[100 * 320 + 200] & 255, 12u);
  EXPECT_EQ(cells[100 * 320 + 120] & 255, 25u);
  EXPECT_EQ(cells[140 * 320 + 120] & 255, 12u);
  EXPECT_EQ(cells[140 * 320 + 200] & 255, 12u);
  EXPECT_EQ(cells[60 * 320 + 200], 0u);
  frame.setTo(0);
  DrawDisplay(frame, screen, k, back, depth);
  EXPECT_EQ(cv::countNonZero(frame.reshape(1)), 0);
  std::vector<uint64_t> rear(frame.total());
  DrawDisplay(frame, screen, k, back, {}, rear);
  EXPECT_EQ(rear, std::vector<uint64_t>(frame.total()));
  DrawDisplay(frame, screen, k, cv::Affine3d(cv::Vec3d(), cv::Vec3d(0, 0, -2)), {});
  EXPECT_EQ(cv::countNonZero(frame.reshape(1)), 0);
}

cv::Mat GridView()
{
  cv::Mat board(1080, 1920, CV_8UC3, cv::Scalar::all(210));
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 10; ++x)
      if ((x + y) % 2 == 0)
        board(cv::Rect(210 + x * 150, 90 + y * 150, 150, 150)).setTo(0);
  cv::Mat falcon(540, 960, CV_8UC3, cv::Scalar::all(0));
  cv::resize(board, falcon(cv::Rect(320, 180, 320, 180)), {320, 180});
  return falcon;
}

TEST(Display, NeedsBothGridAndVerticalDepthSupport)
{
  const auto falcon = GridView();
  const double focal = 320 * 2 / TV_WIDTH;
  const cv::Matx33d k(focal, 0, 479.5, 0, focal, 269.5, 0, 0, 1);
  const cv::Affine3d eye(cv::Vec3d(-CV_PI / 2, 0, 0), cv::Vec3d(0, 0, 1));
  // Hallway looks down the width of the panel from one metre past
  // its left edge. Increasing image X points out towards Falcon.
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const cv::Matx33d lens(1000, 0, 480, 0, 1000, 270, 0, 0, 1);
  const auto side = panel * cv::Affine3d(cv::Matx33d(0, 0, 1, 0, -1, 0, 1, 0, 0),
                                         cv::Vec3d(-TV_WIDTH / 2 - 1, 0, 0));
  cv::Mat depth = cv::Mat::zeros(falcon.size(), CV_16U);
  // Behind the bezel there is a separate strip on the back of the set.
  // The visible case is 20 mm nearer than Falcon predicts. Its leading
  // edge is 40 px right of the prediction and leans by 1 in 50.
  for (int y = 120; y < 420; ++y)
  {
    const int end = 520 + cvRound((270 - y) / 50.);
    depth.row(y).colRange(450, 470).setTo(1050);
    depth.row(y).colRange(end - (y < 260 ? 29 : 15), end + 1).setTo(980);
    depth.at<uint16_t>(y, 537) = 980;
    if (y % 10 == 0)
      depth.row(y).colRange(540, 552).setTo(990);
  }
  const auto fix = LocateDisplay(falcon, k, eye, depth, lens, side);
  ASSERT_TRUE(fix);
  EXPECT_LT(fix->rms, .5);
  const auto corrected = panel.inv() * fix->inT0;
  EXPECT_NEAR(corrected.translation()[0], -.020, .002);
  EXPECT_NEAR(corrected.translation()[2], .0392, .002);
  EXPECT_NEAR(corrected.rotation()(2, 1), .020, .003);
  EXPECT_LT(cv::norm(corrected.rotation().col(0) - cv::Matx33d::eye().col(0)), .005);
  EXPECT_LT(fix->edge, .002);
  EXPECT_FALSE(LocateDisplay(cv::Mat::zeros(falcon.size(), CV_8UC3), k, eye, depth, lens, side));

  // A shifted patch around just one corner can hide under 1 px RMS
  auto damaged = falcon.clone();
  falcon(cv::Rect(464, 243, 32, 45)).copyTo(damaged(cv::Rect(464, 247, 32, 45)));
  EXPECT_FALSE(LocateDisplay(damaged, k, eye, depth, lens, side));

  // A corner, an isolated vertical line or a continuous wall crossing
  // the search cylinder cannot identify the front edge of the bezel.
  depth.setTo(0);
  depth(cv::Rect(480, 264, 24, 12)).setTo(1000);
  EXPECT_FALSE(LocateDisplay(falcon, k, eye, depth, lens, side));
  depth.col(520).setTo(980);
  EXPECT_FALSE(LocateDisplay(falcon, k, eye, depth, lens, side));
  depth.setTo(980);
  EXPECT_FALSE(LocateDisplay(falcon, k, eye, depth, lens, side));
  depth.setTo(3400);
  EXPECT_FALSE(LocateDisplay(falcon, k, eye, depth, lens, side));
}

TEST(Display, SeparatesRangeDriftFromLeanWhenTheScreenTurnsTowardsHallway)
{
  auto falcon = GridView();
  // Darken the top of the panel without moving its corners
  falcon.rowRange(180, 240) *= .4;
  const double focal = 320 * 2 / TV_WIDTH;
  const cv::Matx33d k(focal, 0, 479.5, 0, focal, 269.5, 0, 0, 1);
  const cv::Affine3d eye(cv::Vec3d(-CV_PI / 2, 0, 0), cv::Vec3d(0, 0, 1));
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const cv::Matx33d lens(1000, 0, 480, 0, 1000, 270, 0, 0, 1);
  // The camera is 1 m left and 750 mm forward of the edge. The
  // principal ray reaches the rim after 1.25 m (a 3:4:5 triangle).
  const auto side = panel * cv::Affine3d(cv::Matx33d(.6, 0, .8, 0, -1, 0, .8, 0, -.6),
                                         cv::Vec3d(-TV_WIDTH / 2 - 1, 0, .75));
  cv::Mat depth = cv::Mat::zeros(falcon.size(), CV_16U);
  // Changing range along a vertical line implies over three degrees
  // of apparent lean in the raw panel YZ coordinates
  for (int y = 120; y < 420; ++y)
    depth.row(y).colRange(465, 481).setTo(1250 + cvRound(.14 * (y - 270)));

  // Move the search window off centre. Its offset must not enter PnP.
  const cv::Affine3d previous(panel.rotation(), cv::Vec3d(.3, 2, 1));
  const auto fix = LocateDisplay(falcon, k, eye, depth, lens, side, previous);
  ASSERT_TRUE(fix);
  const auto correction = panel.inv() * fix->inT0;
  EXPECT_LT(cv::norm(correction.translation()), .004);
  EXPECT_LT(cv::norm(correction.rvec()), .01);

  // A stale prior outside the frame must still allow full discovery
  const cv::Affine3d stale(panel.rotation(), cv::Vec3d(4, 2, 1));
  EXPECT_TRUE(LocateDisplay(falcon, k, eye, depth, lens, side, stale));

  // An actual slope across the rays must fail the lean check
  depth.setTo(0);
  for (int y = 120; y < 420; ++y)
  {
    const int end = 480 + cvRound(.08 * (270 - y));
    depth.row(y).colRange(end - 15, end + 1).setTo(1250);
  }
  EXPECT_FALSE(LocateDisplay(falcon, k, eye, depth, lens, side, previous));
}

TEST(Display, AllowsRangeScatterOnlyAlongOneSupportedSilhouette)
{
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const cv::Matx33d k(1000, 0, 480, 0, 1000, 270, 0, 0, 1);
  const auto eye = panel * cv::Affine3d(cv::Matx33d(0, 0, 1, 0, -1, 0, 1, 0, 0),
                                        cv::Vec3d(-TV_WIDTH / 2 - 1, 0, 0));
  cv::Mat depth = cv::Mat::zeros(540, 960, CV_16U);
  // At a new swivel the strip runs diagonally in the previous axes.
  // Three rows in five agree in 3D. The others have 40 mm range error.
  for (int offset : {0, 35})
  {
    depth.setTo(0);
    for (int y = 150; y < 390; ++y)
    {
      const int drift = y % 5 == 0 ? -40 : (y % 5 == 1 ? 40 : 0);
      const int end = 480 + (drift ? offset : 0);
      for (int x = 0; x <= 16; ++x)
        depth.at<uint16_t>(y, end - x) = 1100 + drift + 2 * x;
    }
    const auto shift = BezelShift(panel, depth, k, eye);
    if (offset)
      EXPECT_FALSE(shift);
    else
    {
      ASSERT_TRUE(shift);
      EXPECT_NEAR((*shift)[0], .1, .001);
      EXPECT_NEAR((*shift)[1], 0, .001);
    }
  }
}

TEST(Display, DetectsHorizontalMotionIncludingRangeAlongTheSameImageColumn)
{
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const cv::Matx33d k(1000, 0, 480, 0, 1000, 270, 0, 0, 1);
  const auto eye = panel * cv::Affine3d(cv::Matx33d(0, 0, 1, 0, -1, 0, 1, 0, 0),
                                        cv::Vec3d(-TV_WIDTH / 2 - 1, 0, 0));
  cv::Mat depth = cv::Mat::zeros(540, 960, CV_16U);
  for (int dx : {-120, 0, 120})
  {
    for (int dy : {-160, 0, 160})
    {
      const int range = 1000 + dx;
      const int end = 480 - cvRound(1000. * dy / range);
      depth.setTo(0);
      // A second strip behind the bezel and isolated nearer returns
      depth(cv::Rect(end - 60, 140, 15, 240)).setTo(range + 60);
      depth(cv::Rect(end - 19, 140, 20, 240)).setTo(range);
      depth.col(end + 5).setTo(range);
      auto shift = BezelShift(panel, depth, k, eye);
      ASSERT_TRUE(shift);
      EXPECT_NEAR((*shift)[0], .001 * dx, .001);
      EXPECT_NEAR((*shift)[1], .001 * dy, .001);
    }
  }

  // Return to the same leaning edge. A partial view or a vertical
  // offset along the edge should not turn its lean into a swivel.
  const auto tilted = panel * cv::Affine3d(cv::Vec3d(.05, 0, 0), cv::Vec3d());
  depth.setTo(0);
  for (int y = 75; y < 270; ++y)
  {
    const int end = 480 + cvRound(.05 * (270 - y));
    depth.row(y).colRange(end - 19, end + 1).setTo(1000);
  }
  auto still = BezelShift(tilted, depth, k, eye);
  ASSERT_TRUE(still);
  EXPECT_LT(cv::norm(*still), .001);
  depth.rowRange(140, 540).setTo(0);
  EXPECT_FALSE(BezelShift(tilted, depth, k, eye));
  depth.setTo(1000);
  EXPECT_FALSE(BezelShift(tilted, depth, k, eye));
  depth.setTo(0);
  EXPECT_FALSE(BezelShift(tilted, depth, k, eye));
}

TEST(Display, FindsTheBezelBehindScatteredRightHandReturns)
{
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const cv::Matx33d k(1000, 0, 480, 0, 1000, 270, 0, 0, 1);
  const auto eye = panel * cv::Affine3d(cv::Matx33d(0, 0, 1, 0, -1, 0, 1, 0, 0),
                                        cv::Vec3d(-TV_WIDTH / 2 - 1, 0, 0));
  cv::Mat depth = cv::Mat::zeros(540, 960, CV_16U);
  // Three adjacent strips on each of half the rows. Counting strips
  // instead of rows would let this cluster outvote the true bezel.
  for (int y = 150; y < 390; y += 2)
    for (int x : {560, 570, 580})
      depth.row(y).colRange(x, x + 8).setTo(1200);
  // In the remaining rows the last apparent strip wanders in range
  for (int y = 151; y < 390; y += 2)
    depth.row(y).colRange(590, 600).setTo(950 + (y % 8) * 50);
  EXPECT_FALSE(BezelShift(panel, depth, k, eye));

  // At the new pose the front edge is 100 mm nearer and 207 mm
  // sideways. A second full-height strip is behind it.
  depth(cv::Rect(176, 150, 18, 240)).setTo(960);
  depth(cv::Rect(233, 150, 18, 240)).setTo(900);
  const auto shift = BezelShift(panel, depth, k, eye);
  ASSERT_TRUE(shift);
  EXPECT_NEAR((*shift)[0], -.100, .001);
  EXPECT_NEAR((*shift)[1], .207, .001);
  const cv::Affine3d moved(panel.rotation(), panel.translation() + cv::Vec3d(-.100, .207, 0));
  const auto rest = BezelShift(moved, depth, k, eye);
  ASSERT_TRUE(rest);
  EXPECT_LT(cv::norm(*rest), .001);
}

TEST(Display, CoversTheLongSwivelBetweenTheTwoExtremePositions)
{
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const cv::Matx33d k(1000, 0, 480, 0, 1000, 270, 0, 0, 1);
  const auto eye = panel * cv::Affine3d(cv::Matx33d(0, 0, 1, 0, -1, 0, 1, 0, 0),
                                        cv::Vec3d(-TV_WIDTH / 2 - 1, 0, 0));
  cv::Mat depth = cv::Mat::zeros(540, 960, CV_16U);
  // The edge moves 600 mm along the viewing ray at the same column
  depth(cv::Rect(460, 150, 21, 240)).setTo(1600);
  const auto shift = BezelShift(panel, depth, k, eye);
  ASSERT_TRUE(shift);
  EXPECT_NEAR((*shift)[0], .600, .001);

  // A distant wall detail beyond the swivel search stays excluded
  depth(cv::Rect(460, 150, 21, 240)).setTo(1850);
  EXPECT_FALSE(BezelShift(panel, depth, k, eye));
}

TEST(Display, CameraRegistrationAloneCannotMoveTheBezel)
{
  using namespace std::chrono_literals;
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const cv::Matx33d k(1000, 0, 480, 0, 1000, 270, 0, 0, 1);
  const auto eye = panel * cv::Affine3d(cv::Matx33d(0, 0, 1, 0, -1, 0, 1, 0, 0),
                                        cv::Vec3d(-TV_WIDTH / 2 - 1, 0, 0));
  cv::Mat depth = cv::Mat::zeros(540, 960, CV_16U);
  auto rim = depth(cv::Rect(461, 150, 20, 240));
  rim.setTo(1000);

  // A change of fixed-print support can shift the T0 estimate by
  // 36 mm. Include a yaw change around the optical centre as well.
  const cv::Affine3d other(cv::Affine3d(cv::Vec3d(0, 0, .02)).rotation() * eye.rotation(),
                           eye.translation() + cv::Vec3d(.023, .028, .004));
  const auto apparent = BezelShift(panel, depth, k, other);
  ASSERT_TRUE(apparent);
  EXPECT_GT(cv::norm(*apparent), .035);
  DisplayMotion motion;
  auto t = 1s + 0ms;
  // Restore from the saved panel, then lose and regain the camera
  ASSERT_FALSE(motion.Update(t, BezelShift(panel, depth, k, eye), panel, eye));
  motion.Interrupt();
  for (int i = 0; i < 16; ++i)
    EXPECT_FALSE(motion.Update(t += 250ms, apparent, panel, other));

  // The same image column at a different range is real movement
  rim.setTo(1018);
  const auto moved = BezelShift(panel, depth, k, other);
  ASSERT_TRUE(moved);
  for (int i = 0; i < 8; ++i)
    EXPECT_FALSE(motion.Update(t += 250ms, moved, panel, other));
  EXPECT_TRUE(motion.Update(t += 250ms, moved, panel, other));

  // The accepted survey binds its own camera even if the next exposure
  // immediately switches back to the first registration
  const cv::Affine3d updated(panel.rotation(),
                             panel.translation() + cv::Vec3d((*moved)[0], (*moved)[1], 0));
  motion.Calibrated(other);
  const auto back = BezelShift(updated, depth, k, eye);
  ASSERT_TRUE(back);
  EXPECT_GT(cv::norm(*back), .035);
  for (int i = 0; i < 16; ++i)
    EXPECT_FALSE(motion.Update(t += 250ms, back, updated, eye));
}

TEST(Display, DisplacedFirstFrameCannotSeedTheReference)
{
  using namespace std::chrono_literals;
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const cv::Affine3d eye;
  DisplayMotion motion;
  const cv::Vec2d moved(.023, .028);
  for (int i = 1; i <= 8; ++i)
    EXPECT_FALSE(motion.Update(i * 250ms, moved, panel, eye));
  EXPECT_TRUE(motion.Update(2250ms, moved, panel, eye));
}

TEST(Display, RequiresFreshSettledMovementAndRearmsAtTheNewPose)
{
  using namespace std::chrono_literals;
  DisplayMotion motion;
  const cv::Affine3d panel(cv::Vec3d(CV_PI / 2, 0, 0), cv::Vec3d(0, 2, 1));
  const auto update = [&](std::chrono::nanoseconds stamp, std::optional<cv::Vec2d> shift)
  { return motion.Update(stamp, shift, panel, cv::Affine3d{}); };
  auto t = 1s + 0ms;
  for (int i = 0; i < 20; ++i)
  {
    t += 250ms;
    EXPECT_FALSE(update(t, cv::Vec2d(.008, -.006)));
  }
  // Drift by less than the jitter allowance on every sample
  for (int i = 0; i < 20; ++i)
  {
    t += 250ms;
    EXPECT_FALSE(update(t, cv::Vec2d(.025 + .004 * i, 0)));
  }
  const cv::Vec2d moved(.012, -.012);
  for (int i = 0; i < 8; ++i)
    EXPECT_FALSE(update(t += 250ms, moved));
  EXPECT_FALSE(update(t += 250ms, {}));
  EXPECT_FALSE(update(t += 250ms, moved));
  EXPECT_FALSE(update(t += 3s, moved));
  EXPECT_FALSE(update(t - 2s, moved));
  for (int i = 0; i < 7; ++i)
  {
    EXPECT_FALSE(update(t += 250ms, moved));
    EXPECT_FALSE(update(t, moved));
  }
  EXPECT_TRUE(update(t += 250ms, moved));
  for (int i = 0; i < 12; ++i)
    EXPECT_FALSE(update(t += 250ms, cv::Vec2d()));
}
} // namespace
