/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/Timing.hpp"
#include "camera/desk/Measurement.hpp"

#include <gtest/gtest.h>

using namespace OASIS;
using namespace Camera::Desk;
namespace
{
class DeskMeasurement : public testing::Test
{
protected:
  int64_t now = 1000000000;
  std::vector<std::string> rows;
  Measurement detector{DESK_TEST_SURVEY, [this] { return now; },
                       [this](auto& row) { rows.push_back(row); }};
  Exposure Sample(int n)
  {
    Exposure f;
    f.stamp = now;
    f.available = f.packed = Camera::Tick();
    f.clock.sequence = n;
    f.clock.generation = 1;
    f.clock.wall = now;
    f.clock.sensor = now;
    f.calibration = Sha256("test");
    f.lens.k = cv::Matx33d(1367, 0, 959.5, 0, 1367, 539.5, 0, 0, 1);
    f.image = cv::Mat(1620, 1920, CV_8U, cv::Scalar(128));
    return f;
  }
  LOCALIZATION::ExposureEstimate Pose()
  {
    LOCALIZATION::ExposureEstimate fix;
    fix.state = "filtered";
    fix.id = "desk";
    fix.exposure = fix.support = fix.published = now;
    fix.revision = fix.generation = 1;
    fix.movable = true;
    fix.seen = 1;
    fix.landmarks = {"fixture"};
    auto& pose = fix.camera.emplace();
    pose.pose = cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(0, 0, -3));
    pose.covariance = LOCALIZATION::Cov::eye() * .0001;
    return fix;
  }
};
} // namespace

TEST(DeskFormat, RejectsAmbiguousMatrixRangeOrChroma)
{
  Camera::Color c{false, "ITU_R_709_2", "ITU_R_709_2", "ITU_R_709_2", "TopLeft", ""};
  EXPECT_TRUE(Supported(c));
  c.chromaTop = "Left";
  EXPECT_FALSE(Supported(c));
  c.chromaTop = "TopLeft";
  c.fullRange = true;
  EXPECT_FALSE(Supported(c));
  c.fullRange = false;
  c.matrix = "";
  EXPECT_FALSE(Supported(c));
}

TEST_F(DeskMeasurement, ExactMissOnceAndNoCrossCameraOrConditionalFix)
{
  detector.Push(Sample(1));
  auto fix = Pose();
  fix.id = "satellite";
  detector.Register(fix.Encode(), now);
  ASSERT_TRUE(rows.empty());
  fix.id = "desk";
  detector.Register(fix.Encode(), now);
  detector.Register(fix.Encode(), now);
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_NE(rows[0].find(R"("status":"missing")"), std::string::npos);
  EXPECT_NE(rows[0].find(R"("candidates":[])"), std::string::npos);
  now += 33333333;
  detector.Push(Sample(2));
  fix.exposure = now;
  fix.state = "predicted";
  detector.Register(fix.Encode(), now);
  ASSERT_EQ(rows.size(), 2u);
  EXPECT_NE(rows[1].find(R"("status":"unsupported")"), std::string::npos);
}

TEST_F(DeskMeasurement, ExpiryCapacityAndCameraReset)
{
  for (int i = 1; i <= 9; ++i)
  {
    detector.Push(Sample(i));
    now += 10000000;
  }
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_NE(rows[0].find("capacity"), std::string::npos);
  now += 250000000;
  detector.Expire();
  ASSERT_EQ(rows.size(), 9u);
  EXPECT_NE(rows.back().find("expired"), std::string::npos);
  auto f = Sample(1);
  f.clock.generation++;
  f.lens.k(0, 0) = NAN;
  detector.Push(f);
  ASSERT_EQ(rows.size(), 10u);
  EXPECT_NE(rows.back().find("rejected"), std::string::npos);
  EXPECT_NE(rows.back().find(R"("continuous":false)"), std::string::npos);
}

TEST_F(DeskMeasurement, CalibrationChangeFlushesPendingAndRejectsOldLens)
{
  detector.Push(Sample(1));
  auto old = Pose();
  now += 66666667;
  auto f = Sample(2);
  f.calibration = Sha256("changed");
  detector.Push(f);
  detector.Register(old.Encode(), now);
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_NE(rows[0].find("reset"), std::string::npos);
  detector.Register(Pose().Encode(), now);
  ASSERT_EQ(rows.size(), 2u);
  EXPECT_NE(rows[1].find(f.calibration), std::string::npos);
}

TEST_F(DeskMeasurement, RegistrationBeforeFirstWorkerKeepsExactTimestamp)
{
  detector.Register(Pose().Encode(), now);
  detector.Push(Sample(1));
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_NE(rows[0].find(R"("status":"missing")"), std::string::npos);
  now += 100000000;
  auto next = Sample(2);
  next.clock.duration = 33333333;
  detector.Push(next);
  detector.Register(Pose().Encode(), now);
  ASSERT_EQ(rows.size(), 2u);
  EXPECT_NE(rows[1].find(R"("continuous":false)"), std::string::npos);
}
