/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "apriltag/tag_overlay.hpp"
#include "ros/landmarks.hpp"
#include "ros/wall_prints.hpp"
#include "train/overlay.hpp"

#include <bit>
#include <filesystem>

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

using namespace OASIS::TRAIN;
using namespace OASIS::LOCALIZATION;

namespace
{
TEST(OrbitPlayback, RepeatsAfterLivePauseAndWaitsForRegistration)
{
  using namespace std::chrono_literals;
  OrbitPlayback playback;
  const OrbitPlayback::Time t{};
  EXPECT_FALSE(playback.Update(t, true));
  playback.SetHudOpen(true);
  EXPECT_FALSE(playback.Update(t + 1s, false));
  EXPECT_EQ(playback.Update(t + 5s, true), 0.);
  playback.SetHudOpen(true);
  EXPECT_EQ(playback.Update(t + 13s, false), 8.);
  EXPECT_FALSE(playback.Update(t + 21s, true));
  playback.SetHudOpen(true);
  EXPECT_FALSE(playback.Update(t + 22s, true));

  EXPECT_FALSE(playback.Update(t + 23999ms, true));
  EXPECT_EQ(playback.Update(t + 24s, true), 0.);
  EXPECT_EQ(playback.Update(t + 39s, true), 15.);
  EXPECT_FALSE(playback.Update(t + 40s, true));
  EXPECT_FALSE(playback.Update(t + 43s, false));
  EXPECT_EQ(playback.Update(t + 46s, true), 0.);
}

TEST(OrbitPlayback, ClosingCancelsPlaybackAndManualTurnsRemainSingle)
{
  using namespace std::chrono_literals;
  OrbitPlayback playback;
  const OrbitPlayback::Time t{};
  playback.SetHudOpen(true);
  EXPECT_EQ(playback.Update(t, true), 0.);
  playback.SetHudOpen(false);
  EXPECT_FALSE(playback.Update(t + 1s, true));
  playback.Start(t + 2s);
  EXPECT_EQ(playback.Update(t + 3s, true), 1.);
  EXPECT_FALSE(playback.Update(t + 18s, true));
  EXPECT_FALSE(playback.Update(t + 21s, true));
  playback.SetHudOpen(true);
  EXPECT_EQ(playback.Update(t + 22s, true), 0.);
}

class OrbitTest : public testing::Test
{
protected:
  const Scene scene{SurveyPath()};
  const DeskPoses desks = *ReadDesks(DeskLandmarks(DESK_SURVEY));
  const Lens lens{scene.hallwayK};
  const cv::Affine3d wall = scene.hallwayBoard;
  cv::Mat source = cv::Mat::zeros(1080, 1920, CV_8UC3);
  cv::Mat depth = cv::Mat::zeros(source.size(), CV_16U);
  HudDepth paint{source.size()};
};

// IR exposure 1798059404926590970, registered by Kinect2 CPU into the
// rectified RGB grid. The 100 x 120 tile includes the full 18 px collar.
// Optical pose from 1798059404914836341, converted to the fixed T0.
class WallPrintTest : public OrbitTest
{
protected:
  const cv::Affine3d pose{cv::Matx44d(-.79738798332,
                                      .10002701006,
                                      -.59511931687,
                                      4.17982747668,
                                      .60346630413,
                                      .13068676071,
                                      -.78660624861,
                                      1.88397779679,
                                      -.00090765538,
                                      -.98636482492,
                                      -.16457098264,
                                      .52479805486,
                                      0,
                                      0,
                                      0,
                                      1)};
  TagCorners tag;

  void SetUp() override
  {
    const auto path = std::filesystem::path(__FILE__).parent_path() / "hallway_w0_8.png";
    const auto raw = cv::imread(path.string(), cv::IMREAD_UNCHANGED);
    ASSERT_EQ(raw.type(), CV_16U);
    ASSERT_EQ(raw.size(), cv::Size(100, 120));
    raw.copyTo(depth(cv::Rect(1400, 350, 100, 120)));
    const auto slot = scene.Find("tag36h11", 8);
    ASSERT_TRUE(slot);
    tag.info = scene.prints[*slot];
    for (int j = 0; j < 4; ++j)
    {
      tag[j] = cv::Vec3d(scene.hallwayTags.ptr<double>(4 * *slot + j));
      tag.physical[j] = cv::Vec3d(scene.tags.ptr<double>(4 * *slot + j));
    }
  }
};

TEST_F(WallPrintTest, UsesLocalWallWithoutChangingSourcePixelsOrSurvey)
{
  const auto original = tag;
  const auto before = depth.clone();
  ASSERT_TRUE(AttachWallPrint(tag, depth, pose.inv(), lens));
  EXPECT_EQ(tag.physical, original.physical);
  EXPECT_EQ(cv::norm(before, depth, cv::NORM_INF), 0.);
  EXPECT_TRUE(tag.attached);
  for (int j = 0; j < 4; ++j)
  {
    EXPECT_NEAR(tag[j][1], .050, .009);
    EXPECT_NEAR(tag[j][1], tag[0][1], 1e-9);
    EXPECT_NEAR(
        cv::norm(lens.Project(pose.inv() * tag[j]) - lens.Project(pose.inv() * original[j])), 0.,
        1e-7);
  }
  // Oblique rays require a substantial X change, not just a Y shift
  EXPECT_GT(tag[0][0] - original[0][0], .07);
  // The ink itself cannot drag the estimate toward a vehicle or reflection
  depth(cv::Rect(1445, 400, 15, 20)).setTo(1000);
  auto other = original;
  ASSERT_TRUE(AttachWallPrint(other, depth, pose.inv(), lens));
  EXPECT_EQ(other.points, tag.points);
}

// Cinder OpenCL image_depth_rect, 1798683054820828953 ns. The raw patch
// crosses the oblique wall and its dropout at the Station end.
TEST_F(WallPrintTest, GrazingViewUsesConsistentBackingAndPreservesForeground)
{
  const cv::Affine3d live(cv::Matx44d(-.79275553638, .09980307429, -.60131356703, 4.18108077544,
                                      .60953834432, .13189084433, -.78170826526, 1.87021741129,
                                      .00129086599, -.98622723119, -.1653909977, .5194725018, 0, 0,
                                      0, 1));
  const auto path = std::filesystem::path(__FILE__).parent_path() / "hallway_w0_gpu.png";
  const auto raw = cv::imread(path.string(), cv::IMREAD_UNCHANGED);
  ASSERT_EQ(raw.type(), CV_16U);
  ASSERT_EQ(raw.size(), cv::Size(170, 140));
  depth.setTo(0);
  raw.copyTo(depth(cv::Rect(1360, 335, 170, 140)));
  const auto old = tag;
  const auto before = depth.clone();
  ASSERT_TRUE(AttachWallPrint(tag, depth, live.inv(), lens, &paint));
  EXPECT_EQ(cv::norm(before, depth, cv::NORM_INF), 0.);
  EXPECT_GT(tag.wallPixels, 4000);
  EXPECT_EQ(cv::countNonZero((paint.mm != 0) & (depth == 0)), 0);

  // Count surviving pattern pixels at the original six-and-a-half second
  // view using the same resolved corners with and without wall support.
  HallwayOrbit path3d(live.inv(), desks, lens);
  auto visible = [&](const HudDepth& backing)
  {
    cv::Mat image(source.size(), CV_8UC3, cv::Scalar(90, 80, 70));
    path3d.Render(image, depth, backing, live.inv(), 6.494203515, wall, {}, {}, std::span(&tag, 1));
    cv::Mat white;
    cv::inRange(image, cv::Scalar::all(255), cv::Scalar::all(255), white);
    return cv::countNonZero(white);
  };
  const int clipped = visible(HudDepth(source.size()));
  const int supported = visible(paint);
  EXPECT_GT(supported, clipped * 1.5);

  // A projected object, near return and a 40 mm step toward the camera
  // must retain ownership even inside an otherwise supported footprint.
  const auto mm = paint.mm.at<uint16_t>(408, 1446);
  const auto uv = cv::Point(1446, 408);
  EXPECT_GT(mm, 0);
  HudDepth layers(source.size());
  layers.mm.at<uint16_t>(uv) = 1300;
  layers.surface.at<uchar>(uv) = HudDepth::Boxcar;
  depth(cv::Rect(1440, 413, 5, 5)).setTo(1250);
  const cv::Rect step(1446, 415, 5, 5);
  depth(step).setTo(mm - 80); // ray Y is about -0.51 m per optical metre
  auto other = old;
  ASSERT_TRUE(AttachWallPrint(other, depth, live.inv(), lens, &layers));
  EXPECT_EQ(other.points, tag.points);
  EXPECT_EQ(layers.mm.at<uint16_t>(uv), 1300);
  EXPECT_EQ(layers.surface.at<uchar>(uv), HudDepth::Boxcar);
  EXPECT_EQ(cv::countNonZero(layers.mm(cv::Rect(1440, 413, 5, 5))), 0);
  EXPECT_EQ(cv::countNonZero(layers.mm(step)), 0);
}

TEST_F(WallPrintTest, RejectsUnsupportedOrMovedSurfaces)
{
  auto unchanged = [&](TagCorners trial, const cv::Mat& z)
  {
    const auto old = trial.points;
    EXPECT_FALSE(AttachWallPrint(trial, z, pose.inv(), lens));
    EXPECT_EQ(old, trial.points);
    EXPECT_FALSE(trial.attached);
  };
  unchanged(tag, {});
  unchanged(tag, source);
  auto other = tag;
  other.info.television = true;
  unchanged(other, depth);
  other = tag;
  other.info.surface = "W1";
  unchanged(other, depth);
  other = tag;
  other.physical[0][1] += .025;
  unchanged(other, depth);
  other = tag;
  other.info.valid = false;
  unchanged(other, depth);
  depth.colRange(1453, 1500).setTo(0);
  unchanged(tag, depth);
  depth.colRange(1453, 1500).setTo(1600);
  unchanged(tag, depth);
}

TEST_F(WallPrintTest, DeferredDrawUsesOnlyThisExposureAndMap)
{
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(pose, cv::Matx33d::zeros(), 0);
  Map map;
  map.header.frame_id = "T0";
  map.entries = reply.tags;
  const auto poses = ReadTags(map);
  ASSERT_TRUE(poses);
  Overlay renderer(Overlay::View::Hallway);
  renderer.SetHallwayTags(*poses);
  bool expected = false;
  auto draw = [&](const cv::Mat& ranges, double elapsed)
  {
    auto image = source.clone();
    Overlay::Finish finish;
    renderer.Draw(image, &reply, nullptr, 1., {}, ranges, desks, {}, elapsed, {}, {}, {}, {},
                  &finish);
    const auto result = finish();
    EXPECT_TRUE(result);
    if (result)
    {
      EXPECT_EQ(result->orbit.has_value(), elapsed > 0.);
      if (result->orbit)
      {
        const auto& frame = *result->orbit;
        EXPECT_EQ(frame.metric, !ranges.empty());
        EXPECT_EQ(frame.seconds, elapsed);
        EXPECT_LT(cv::norm(frame.sourceFromT0.matrix - pose.inv().matrix), 1e-9);
        EXPECT_EQ(frame.prints.at(*scene.Find("tag36h11", 8)).attached, expected && frame.metric);
      }
    }
    return image;
  };
  const auto live = draw(depth, 0.);
  expected = true;
  const auto missing = draw({}, 6.);
  const auto attached = draw(depth, 6.);
  EXPECT_EQ(cv::norm(draw({}, 6.), missing, cv::NORM_INF), 0.);
  // An updated mount off W0 must stop using the local surface. Even a
  // tiny change that leaves the optical projection essentially identical
  // must release the attachment.
  for (auto& entry : map.entries)
    if (entry.id == 8)
      entry.pose.pose.position.y += .00001;
  const auto moved = ReadTags(map);
  ASSERT_TRUE(moved);
  renderer.SetHallwayTags(*moved);
  expected = false;
  EXPECT_GT(cv::norm(draw(depth, 6.), attached, cv::NORM_L1), 50000.);
  renderer.SetHallwayTags(*poses);
  expected = true;
  EXPECT_EQ(cv::norm(draw(depth, 6.), attached, cv::NORM_INF), 0.);
  EXPECT_EQ(cv::norm(draw(depth, 0.), live, cv::NORM_INF), 0.);
}

TEST_F(WallPrintTest, TraceIdentifiesDepthPoseAndFallbackOnTheDeliveredFrame)
{
  constexpr int64_t stamp = 1798059404926590970;
  OrbitPrints frame{pose.inv(), 6., false, {tag}};
  const auto read = [&](int64_t observation)
  { return nlohmann::json::parse(WallPrintTrace(stamp, observation, frame).data); };
  EXPECT_EQ(read(0)["prints"][0]["state"], "no_pose");
  EXPECT_EQ(read(stamp)["prints"][0]["state"], "no_metric");
  frame.metric = true;
  EXPECT_EQ(read(stamp)["prints"][0]["state"], "optical");
  ASSERT_TRUE(AttachWallPrint(frame.prints.front(), depth, frame.sourceFromT0, lens));
  const auto result = read(stamp - 100);
  EXPECT_EQ(result["exposure_ns"], stamp);
  EXPECT_EQ(result["observation_ns"], stamp - 100);
  EXPECT_EQ(result["source_from_t0"].size(), 16u);
  const auto& print = result["prints"][0];
  EXPECT_EQ(print["state"], "attached");
  EXPECT_EQ(print["id"], 8);
  EXPECT_EQ(print["corners_t0_m"][0][1], frame.prints.front()[0][1]);
  frame.prints.front() = tag;
  frame.prints.front().info.television = true;
  EXPECT_EQ(read(stamp)["prints"][0]["state"], "tv");
}

TEST_F(WallPrintTest, DestinationClipsRealForegroundOnSupportedPrint)
{
  ASSERT_TRUE(AttachWallPrint(tag, depth, pose.inv(), lens));
  // Look perpendicular to the wall from 2 m, with a 40 mm occluder
  const auto center = (tag[0] + tag[1] + tag[2] + tag[3]) * .25;
  const cv::Affine3d eye(cv::Matx33d(-1, 0, 0, 0, 0, -1, 0, -1, 0), center + cv::Vec3d(0, 2, 0));
  const Lens k{cv::Matx33d(800, 0, 160, 0, 800, 120, 0, 0, 1)};
  cv::Mat image(240, 320, CV_8UC3, cv::Scalar::all(80));
  std::vector<uint64_t> z(image.total(), uint64_t{std::bit_cast<uint32_t>(1.f / 2.f)} << 32);
  for (int y = 0; y < image.rows; ++y)
    for (int x = 0; x < 160; ++x)
      z[y * image.cols + x] = uint64_t{std::bit_cast<uint32_t>(1.f / 1.96f)} << 32;
  const auto before = image.clone();
  DrawOrbitTags(image, std::span(&tag, 1), eye.inv(), k, z);
  const cv::Rect near(115, 80, 45, 80), far(160, 80, 45, 80);
  EXPECT_EQ(cv::norm(image(near), before(near), cv::NORM_INF), 0.);
  EXPECT_GT(cv::norm(image(far), before(far), cv::NORM_INF), 100.);
}

TEST_F(OrbitTest, WorldTranslationPreservesTheOrbitAndTrainFraming)
{
  const auto shift = FromLegacyJ1();
  auto oldDesks = desks;
  for (auto& desk : oldDesks)
    desk = shift.inv() * desk;
  const HallwayOrbit old(scene.hallway * shift, oldDesks, lens);
  const HallwayOrbit current(scene.hallway, desks, lens);
  for (int i = 0; i <= 480; ++i)
  {
    const double t = i / 30.;
    const auto target = scene.Pose(scene.Length() * i / 480.) * cv::Vec3d(.079, 0, .08);
    const auto near = scene.Pose(.128) * cv::Vec3d(.079, 0, .08);
    const OrbitFocus focus{target, near, .85};
    const OrbitFocus prior{shift.inv() * target, shift.inv() * near, .85};
    EXPECT_LT(cv::norm((current.View(t) * shift).matrix - old.View(t).matrix), 1e-12);
    EXPECT_LT(cv::norm((current.View(t, focus) * shift).matrix - old.View(t, prior).matrix), 1e-12);
    EXPECT_EQ(current.LensAt(t).k, old.LensAt(t).k);
  }
}

TEST_F(OrbitTest, FullTurnAboutAllThreeCentersFromTheRegisteredCamera)
{
  // Exercise a relocated camera and a third desk offset from the middle one
  const auto home = scene.hallway.translate(cv::Vec3d(.045, -.021, .079));
  auto shifted = desks;
  shifted[2] = shifted[2].translate(cv::Vec3d(.18, .06, 0));
  const auto center =
      (shifted[0].translation() + shifted[1].translation() + shifted[2].translation()) / 3;
  HallwayOrbit orbit(home, shifted, lens);
  const auto start = home.inv();
  auto last = start.translation() - center;
  double total = 0;
  for (int frame = 1; frame <= 480; ++frame)
  {
    const auto camera = orbit.View(frame / 30.).inv();
    const auto offset = camera.translation() - center;
    EXPECT_NEAR(cv::norm(offset), cv::norm(start.translation() - center), 1e-9);
    EXPECT_NEAR(offset[2], last[2], 1e-9);
    EXPECT_LT(cv::norm(camera.rotation().row(2) - start.rotation().row(2)), 1e-9);
    const double step =
        std::atan2(last.cross(offset)[2], last[0] * offset[0] + last[1] * offset[1]);
    EXPECT_GT(step, 0);
    EXPECT_LE(step, CV_PI / 180);
    total += step;
    last = offset;
  }
  EXPECT_NEAR(total, 2 * CV_PI, 1e-9);
  for (const auto seconds : {0., HallwayOrbit::DURATION, HallwayOrbit::DURATION + 2})
  {
    EXPECT_EQ(orbit.View(seconds).matrix, home.matrix);
    EXPECT_EQ(orbit.LensAt(seconds).k, lens.k);
  }
}

TEST_F(OrbitTest, KinectGuideEasesInWhileTheEmitterIsStillOffScreen)
{
  // Quarter resolution, same field of view. Count light from the guide
  // alone during the initial 1.5 s of lens widening at 30 frames/s.
  Lens rgb = lens;
  for (int i = 0; i < 2; ++i)
    for (int j = 0; j < 3; ++j)
      rgb.k(i, j) *= .25;
  const cv::Size size(480, 270);
  HallwayOrbit orbit(scene.hallway, desks, rgb);
  CameraGuide guide(size, rgb.k);
  guide.SetDistortion(PlumbBob(.00991305, .0040588, -.00054865, .00097251, -.01217882));
  const Kinect model(orbit.Home(), guide);
  std::vector<uint64_t> pixels(size.area());
  double previous = 0., peak = 0.;
  for (int frame = 0; frame <= 45; ++frame)
  {
    std::ranges::fill(pixels, 0);
    const double t = frame / 30.;
    model.Draw(size, orbit.View(t), orbit.LensAt(t), pixels);
    double blue = 0.;
    for (const auto p : pixels)
      blue += p & 255;
    // A hard cut at 35 cm changes the frame mean by over four levels.
    // Budget less than one BGR8 level of change per frame.
    blue /= size.area();
    EXPECT_LT(std::abs(blue - previous), 1.) << frame;
    if (frame == 0)
      EXPECT_DOUBLE_EQ(blue, 0.);
    if (frame == 30)
      EXPECT_GT(blue, 0.);
    peak = std::max(peak, blue);
    previous = blue;
  }
  EXPECT_GT(peak, 2.);
}

TEST_F(OrbitTest, OpenClMatchesDepthTiesGapsAndChangingViews)
{
  std::vector<std::string> reports;
  auto gpu = HallwayGpu::Create([&](bool success, const std::string& message)
                                { reports.push_back((success ? "" : "error ") + message); });
  if (!gpu)
    GTEST_SKIP() << reports.front();

  // A foreground step, equal-depth overlaps and a painted ramp spanning
  // several source rows. Include print removal and boxcar outline flags.
  const cv::Rect patch(830, 460, 260, 160);
  depth(patch).setTo(1800);
  cv::RNG random(42);
  random.fill(source(patch), cv::RNG::UNIFORM, 0, 256);
  for (int y = 470; y < 580; ++y)
  {
    paint.mm.row(y).colRange(860, 920).setTo(1200 + (y - 470) * 12);
    paint.surface.row(y).colRange(870, 900).setTo(HudDepth::Boxcar);
    paint.surface.row(y).colRange(900, 915).setTo(HudDepth::Print);
  }
  HallwayOrbit cpu(scene.hallway, desks, lens);
  HallwayOrbit accelerated(scene.hallway, desks, lens, gpu);
  for (double t : {.001, 2., 6.5, 8., 14., 15.9})
  {
    auto a = source.clone(), b = source.clone();
    cpu.Render(a, depth, paint, scene.hallway, t, wall);
    accelerated.Render(b, depth, paint, scene.hallway, t, wall);
    EXPECT_EQ(cv::norm(a, b, cv::NORM_INF), 0) << t;
  }

  // A missing pixel is equally close to the desk and a real object.
  // The nearest optical depth must win even across cell boundaries.
  const Lens downLens{{100., 0., 7., 0., 100., 6., 0., 0., 1.}};
  const cv::Affine3d down(cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(0, .18, 1));
  const std::array tops{cv::Affine3d(cv::Matx33d::eye(), cv::Vec3d(0, .18, 0))};
  cv::Mat z = cv::Mat::zeros(17, 29, CV_16U);
  z.at<uint16_t>(6, 7) = 980;
  z.at<uint16_t>(6, 9) = 1000;
  cv::Mat bgr(z.size(), CV_8UC3, cv::Scalar::all(1)), a, b;
  const auto mask = TabletopMask(bgr, z, down, downLens, tops, &a);
  const auto actual = TabletopMask(bgr, z, down, downLens, tops, &b, gpu.get());
  EXPECT_EQ(cv::norm(mask, actual, cv::NORM_INF), 0);
  EXPECT_EQ(cv::norm(a, b, cv::NORM_INF), 0);
  EXPECT_EQ(b.at<uint16_t>(6, 8), 980);
  ASSERT_EQ(reports.size(), 3u);
  EXPECT_EQ(reports[1], "orbit reprojection");
  EXPECT_EQ(reports[2], "tabletop occlusion");
}

TEST_F(OrbitTest, SensorGroupsAndTailMatchIndividualSplats)
{
  // A Scene pixel with the same measured depth forces scalar processing
  // of its group. Leave blank rows between strips to avoid gap filling.
  const cv::Rect crop(0, 0, source.cols - 3, source.rows);
  HudDepth marked(source.size());
  const uint16_t mm[] = {2200, 299, 300, 301, 4499, 4500, 4501, 0};
  for (int y = 360; y < 720; y += 9)
  {
    for (int x = 0; x < crop.width; ++x)
    {
      depth.at<uint16_t>(y, x) = mm[x % 8];
      if (x % 8 == 0)
        marked.mm.at<uint16_t>(y, x) = mm[0];
      auto& bgr = source.at<cv::Vec3b>(y, x);
      if (x % 8 == 0 || x % 17)
        bgr[(x + y) % 3] = 255;
    }
  }
  HallwayOrbit orbit(scene.hallway, desks, lens);
  for (double turn : {.001, 2.})
  {
    cv::Mat a = source.clone(), b = source.clone();
    auto sensors = a(crop), individual = b(crop);
    orbit.Render(sensors, depth(crop), paint, scene.hallway, turn, wall);
    orbit.Render(individual, depth(crop), marked, scene.hallway, turn, wall);
    EXPECT_GT(cv::norm(individual, cv::NORM_INF), 0);
    EXPECT_EQ(cv::norm(sensors, individual, cv::NORM_INF), 0);
  }
}

TEST_F(OrbitTest, MeasuredWallAndPrintedPixelsDisappearOnlyFromBehind)
{
  const cv::Vec3b color(14, 20, 82);
  for (const double x : {1., 2.5})
  {
    const auto xyz = scene.hallway * (wall * cv::Vec3d(-x, .9, 0));
    const cv::Point uv = lens.Project(xyz);
    ASSERT_TRUE(cv::Rect({}, source.size()).contains(uv));
    source.at<cv::Vec3b>(uv) = color;
    if (x == 1.)
      depth.at<uint16_t>(uv) = cvRound(1000 * xyz[2]);
    else
    {
      // A wall label is visible even where the sensor has no return
      paint.mm.at<uint16_t>(uv) = cvRound(1000 * xyz[2]);
      paint.surface.at<uint8_t>(uv) = HudDepth::Print;
    }
  }
  HallwayOrbit orbit(scene.hallway, desks, lens);
  auto image = source.clone();
  orbit.Render(image, depth, paint, scene.hallway, 2., wall);
  for (const double x : {1., 2.5})
  {
    const auto xyz = orbit.View(2.) * (wall * cv::Vec3d(-x, .9, 0));
    const cv::Point uv = orbit.LensAt(2.).Project(xyz);
    ASSERT_TRUE(cv::Rect({}, image.size()).contains(uv));
    EXPECT_EQ(image.at<cv::Vec3b>(uv), color);
  }
  image = source.clone();
  orbit.Render(image, depth, paint, scene.hallway, 8., wall);
  EXPECT_EQ(cv::norm(image, cv::NORM_INF), 0);
}

TEST_F(OrbitTest, CarriesTheFinishedPixelsAboveAndBelowTheDesks)
{
  for (const double height : {-.45, .25})
  {
    source.setTo(0);
    depth.setTo(0);
    const auto xyz = scene.hallway * (desks[1].translation() + cv::Vec3d(.25, .1, height));
    const cv::Point uv = lens.Project(xyz);
    ASSERT_TRUE(cv::Rect({}, source.size()).contains(uv));
    const cv::Vec3b color(7, 11, 251);
    source.at<cv::Vec3b>(uv) = color;
    depth.at<uint16_t>(uv) = cvRound(1000 * xyz[2]);
    HallwayOrbit orbit(scene.hallway, desks, lens);
    const auto point = scene.hallway.inv() *
                       (lens.k.inv() * cv::Vec3d(uv.x, uv.y, 1) * (.001 * depth.at<uint16_t>(uv)));
    const cv::Point target = orbit.LensAt(8.).Project(orbit.View(8.) * point);
    ASSERT_TRUE(cv::Rect({}, source.size()).contains(target));
    ASSERT_GT(cv::norm(target - uv), 3);
    auto image = source.clone();
    orbit.Render(image, depth, paint, scene.hallway, 8., wall);
    EXPECT_EQ(image.at<cv::Vec3b>(target), color);
    EXPECT_NE(image.at<cv::Vec3b>(uv), color);
  }
}

TEST_F(OrbitTest, ScreenRimSkipsHolesAndCloserSurfaces)
{
  // Use an almost stationary view so the test can probe all four edges
  const cv::Rect body(900, 500, 120, 80), hole(940, 530, 22, 18);
  const cv::Vec3b yellow(15, 180, 240), turquoise(208, 224, 64), foreground(49, 27, 9);
  source(body).setTo(yellow);
  paint.mm(body).setTo(2500);
  paint.surface(body).setTo(HudDepth::Boxcar);
  source(hole).setTo(0);
  paint.mm(hole).setTo(0);
  paint.surface(hole).setTo(HudDepth::Scene);

  // A nearby object covers the left rim. Same-colored paint beyond the
  // right rim has no boxcar flag and must remain unoutlined.
  const cv::Rect obstacle(880, 520, 20, 40), other(1040, 500, 35, 80);
  source(obstacle).setTo(foreground);
  depth(obstacle).setTo(1200);
  source(other).setTo(yellow);
  paint.mm(other).setTo(2500);
  HallwayOrbit orbit(scene.hallway, desks, lens);
  orbit.Render(source, depth, paint, scene.hallway, .001, wall);

  cv::Mat rim;
  cv::inRange(source, turquoise, turquoise, rim);
  ASSERT_GT(cv::countNonZero(rim), 0);
  EXPECT_EQ(cv::countNonZero(rim(hole)), 0);
  EXPECT_EQ(cv::countNonZero(rim.colRange(1030, source.cols)), 0);
  EXPECT_EQ(source.at<cv::Vec3b>(540, 897), foreground);
  EXPECT_EQ(source.at<cv::Vec3b>(540, 920), yellow);
  EXPECT_EQ(cv::countNonZero(rim.row(540)), 4);
  EXPECT_EQ(cv::countNonZero(rim.row(510)), 8);
  EXPECT_EQ(cv::countNonZero(rim.col(930)), 8);
}

TEST_F(OrbitTest, RimStaysWithinFourScreenPixelsOfTheRotatedCar)
{
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  reply.boxcar = Distribution(scene.Pose(.7), cv::Matx33d::zeros(), 0);
  Overlay renderer(Overlay::View::Hallway);
  const cv::Scalar turquoise(208, 224, 64);
  const auto brush = cv::getStructuringElement(cv::MORPH_ELLIPSE, {9, 9});
  for (double t : {2., 4., 6., 8., 10., 12., 14.})
  {
    SCOPED_TRACE(t);
    auto background = source.clone();
    reply.boxcar_valid = false;
    renderer.Draw(background, &reply, nullptr, t, {}, depth, desks, {}, t);
    auto image = source.clone();
    reply.boxcar_valid = true;
    renderer.Draw(image, &reply, nullptr, t, {}, depth, desks, {}, t);

    // Recover body pixels independently from the same view without the car
    cv::Mat rim, difference, unchanged, nearby;
    cv::inRange(image, turquoise, turquoise, rim);
    ASSERT_GT(cv::countNonZero(rim), 0);
    cv::absdiff(image, background, difference);
    cv::inRange(difference, cv::Scalar(), cv::Scalar(), unchanged);
    // Mapped tags have the same colour and are present without the car
    rim.setTo(0, unchanged);
    ASSERT_GT(cv::countNonZero(rim), 0);
    cv::dilate(~(unchanged | rim), nearby, brush);
    EXPECT_EQ(cv::countNonZero(rim & ~nearby), 0);
  }
}

TEST_F(OrbitTest, ReprojectsTheCurrentTrainAtTheSameOrbitAngle)
{
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  reply.boxcar_valid = true;
  reply.boxcar = Distribution(scene.Pose(.7), cv::Matx33d::zeros(), 0);
  Overlay renderer(Overlay::View::Hallway);
  const auto rim = [&](const cv::Mat& pixels, double time)
  {
    cv::Mat background = cv::Mat::zeros(pixels.size(), pixels.type());
    auto empty = reply;
    empty.boxcar_valid = false;
    renderer.Draw(background, &empty, nullptr, time, {}, depth, desks, {}, time);
    cv::Mat mask;
    const cv::Scalar color(208, 224, 64);
    cv::inRange(pixels, color, color, mask);
    cv::Mat tags;
    cv::inRange(background, color, color, tags);
    mask.setTo(0, tags);
    return cv::countNonZero(mask);
  };
  // No Kinect returns. Only the depths of the visible paint are available.
  renderer.Draw(source, &reply, nullptr, 0., {}, depth, desks, {}, 0.);
  EXPECT_GT(rim(source, 0.), 0);
  cv::Mat image = cv::Mat::zeros(source.size(), source.type());
  renderer.Draw(image, &reply, nullptr, 8., {}, depth, desks, {}, 8.);
  EXPECT_GT(rim(image, 8.), 0);
  auto earlier = image.clone();
  image.setTo(0);
  reply.boxcar = Distribution(scene.Pose(1.4), cv::Matx33d::zeros(), 0);
  renderer.Draw(image, &reply, nullptr, 8.1, {}, depth, desks, {}, 8.);
  EXPECT_GT(rim(image, 8.), 0);
  EXPECT_GT(cv::norm(image, earlier, cv::NORM_INF), 0);
  image.setTo(0);
  reply.boxcar_valid = false;
  renderer.Draw(image, &reply, nullptr, 8.2, {}, depth, desks, {}, 8.);
  EXPECT_EQ(rim(image, 8.), 0);
}

TEST_F(OrbitTest, PersonEnteringMidTurnMovesWithLiveDepthAndLeavesNoGhost)
{
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  Overlay renderer(Overlay::View::Hallway);
  auto image = source.clone();
  renderer.Draw(image, &reply, nullptr, 0., {}, depth, desks, {}, 0.);
  const HallwayOrbit orbit(scene.hallway, desks, lens);
  const auto xyz = scene.hallway * (desks[1].translation() + cv::Vec3d(.1, .45, .35));
  const cv::Point left = lens.Project(xyz);
  const int mm = cvRound(xyz[2] * 1000);
  const cv::Vec3b personColor(11, 70, 193), joint(0, 138, 255);
  auto target = [&](cv::Point uv)
  {
    const auto point =
        scene.hallway.inv() * (lens.k.inv() * cv::Vec3d(uv.x, uv.y, 1) * (.001 * mm));
    return cv::Point(orbit.LensAt(8.).Project(orbit.View(8.) * point));
  };
  const cv::Point right = left + cv::Point(60, 0);
  const cv::Point torso = left + cv::Point(25, 25);
  for (const auto uv : {left, right, torso})
  {
    ASSERT_TRUE(cv::Rect({}, source.size()).contains(uv));
    ASSERT_TRUE(cv::Rect({}, source.size()).contains(target(uv)));
  }
  ASSERT_GT(cv::norm(left - target(left)), 10);

  // The second shoulder falls in a sensor hole. Its stroke should stay
  // with the person, even when this frame has no new scene registration.
  std::array<OASIS::POSE::Person, 1> people;
  auto& body = people[0].body;
  body.resize(33, {-1, -1, 0});
  body[11] = {left.x / 1919.f, left.y / 1079.f, 0};
  body[12] = {right.x / 1919.f, right.y / 1079.f, 0};
  image.setTo(0);
  depth(cv::Rect(left.x - 5, left.y - 5, 11, 11)).setTo(mm);
  depth.at<uint16_t>(torso) = mm;
  image.at<cv::Vec3b>(torso) = personColor;
  renderer.Draw(image, nullptr, nullptr, 8., {}, depth, {}, {}, 8., people);
  EXPECT_EQ(image.at<cv::Vec3b>(target(torso)), personColor);
  EXPECT_EQ(image.at<cv::Vec3b>(target(left)), joint);
  EXPECT_EQ(image.at<cv::Vec3b>(target(right)), joint);
  EXPECT_NE(image.at<cv::Vec3b>(left), joint);

  image.setTo(0);
  depth.setTo(0);
  renderer.Draw(image, &reply, nullptr, 8.1, {}, depth, desks, {}, 8.);
  EXPECT_NE(image.at<cv::Vec3b>(target(torso)), personColor);
  EXPECT_NE(image.at<cv::Vec3b>(target(left)), joint);
}

TEST_F(OrbitTest, RelativeJointDepthMovesAWristEvenBeyondKinectCoverage)
{
  HallwayOrbit orbit(scene.hallway, desks, lens);
  std::array<OASIS::POSE::Person, 1> people;
  auto& person = people.front();
  person.body.resize(33, {-1, -1, 0});
  auto& wrist = person.body[15];
  wrist = {.52f, .43f, 0};
  // Independent hand Z must align its root to the body wrist
  person.leftHand.resize(21, {-1, -1, 0});
  person.leftHand[0] = {wrist.x, wrist.y, .05f};
  person.leftHand[1] = {wrist.x + .025f, wrist.y, .03f};

  cv::Vec3d center{};
  for (const auto& desk : desks)
    center += desk.translation() / 3.;
  const double anchor = (scene.hallway * center)[2];
  auto target = [&](double x, double relativeZ)
  {
    const auto ray = lens.k.inv() * cv::Vec3d(x * 1919, wrist.y * 1079, 1);
    const auto xyz = ray * (anchor * (1 + relativeZ * 1920 / lens.k(0, 0)));
    return cv::Point(orbit.LensAt(4.).Project(orbit.View(4.) * (scene.hallway.inv() * xyz)));
  };
  // The hand stroke starts at the wrist and the finger ends in a joint
  const cv::Vec3b stroke(255, 238, 80), orange(0, 138, 255);
  const auto initial = target(wrist.x, 0);
  ASSERT_TRUE(cv::Rect({}, source.size()).contains(initial));
  orbit.Render(source, depth, paint, scene.hallway, 4., wall, people);
  EXPECT_EQ(source.at<cv::Vec3b>(initial), stroke);

  // A sliver of distant background near the wrist must not pull the
  // entire body away from the estimated plane as the sensor flickers.
  const int x = cvRound(wrist.x * 1919), y = cvRound(wrist.y * 1079);
  depth(cv::Rect(x - 2, y - 2, 5, 5)).setTo(3500);
  source.setTo(0);
  orbit.Render(source, depth, paint, scene.hallway, 4., wall, people);
  EXPECT_EQ(source.at<cv::Vec3b>(initial), stroke);
  depth.setTo(0);

  // Hold X, Y and camera fixed. Only MediaPipe depth changes.
  wrist.z = -.08f;
  const auto moved = target(wrist.x, wrist.z);
  const auto finger = target(person.leftHand[1].x, wrist.z - .02);
  for (const auto uv : {moved, finger})
    ASSERT_TRUE(cv::Rect({}, source.size()).contains(uv));
  ASSERT_GT(cv::norm(moved - initial), 20);
  source.setTo(0);
  orbit.Render(source, depth, paint, scene.hallway, 4., wall, people);
  EXPECT_EQ(source.at<cv::Vec3b>(initial), cv::Vec3b());
  EXPECT_EQ(source.at<cv::Vec3b>(moved), stroke);
  EXPECT_EQ(source.at<cv::Vec3b>(finger), orange);
}

TEST_F(OrbitTest, IgnoresSensorSpikesAndEmptyPixels)
{
  source.setTo(cv::Scalar(8, 9, 10));
  depth.at<uint16_t>(500, 900) = 100;
  depth.at<uint16_t>(500, 1100) = 10000;
  HallwayOrbit orbit(scene.hallway, desks, lens);
  orbit.Render(source, depth, paint, scene.hallway, .1, wall);
  EXPECT_EQ(cv::norm(source, cv::NORM_INF), 0);
}

TEST_F(OrbitTest, ShowsEveryMappedTagWithoutDetectionsAndKeepsZeroReadableFromBehind)
{
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  Overlay renderer(Overlay::View::Hallway);
  HallwayOrbit orbit(scene.hallway, desks, lens);
  for (double t : {0., 10.})
  {
    auto image = source.clone();
    renderer.Draw(image, &reply, nullptr, t, {}, depth, desks, {}, t);
    const auto camera = orbit.View(t);
    for (int id = 0; id < 10; ++id)
    {
      // Only six lie inside the Kinect frame. All ten enter the virtual view.
      if (t == 0 && (id == 2 || id == 3 || id == 4 || id == 6))
        continue;
      SCOPED_TRACE(t);
      SCOPED_TRACE(id);
      Quad quad;
      for (int j = 0; j < 4; ++j)
        quad[j] =
            orbit.LensAt(t).Project(camera * cv::Vec3d(scene.hallwayTags.ptr<double>(4 * id + j)));
      const auto bounds = OASIS::APRILTAG::CellBounds(image.size(), id, quad);
      ASSERT_FALSE(bounds.empty());
      cv::Mat ink;
      cv::inRange(image(bounds), cv::Scalar(208, 224, 64), cv::Scalar(208, 224, 64), ink);
      EXPECT_GT(cv::countNonZero(ink), 30);
      if (id == 0)
      {
        // Compare the whole screen-space inscription with an upright glyph run
        auto expected = source.clone();
        OASIS::APRILTAG::DrawCells(expected, id, quad);
        const cv::Rect label(bounds.x, bounds.y, bounds.width, 26);
        EXPECT_GT(cv::norm(expected(label), cv::NORM_INF), 150);
        EXPECT_EQ(cv::norm(image(label), expected(label), cv::NORM_INF), 0);
      }
    }
  }
}

TEST_F(OrbitTest, HangingPrintFollowsTheTvWithoutVideoAndLeavesNoSurveyGhost)
{
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  Overlay renderer(Overlay::View::Hallway);
  const cv::Rect old(1042, 370, 15, 50), paper(1067, 370, 20, 50);
  // Panel measured after the swivel. The paper is visible from the back.
  const cv::Affine3d panel(cv::Vec3d(0.88255204, -1.69119329, -1.65844916),
                           cv::Vec3d(2.77692, .50907, .89401));
  const auto draw = [&](const Display& display, double t)
  {
    cv::Mat image = source.clone();
    renderer.Draw(image, &reply, nullptr, 1., {}, depth, desks, {}, t, {}, display);
    cv::Mat ink;
    cv::inRange(image, cv::Scalar(208, 224, 64), cv::Scalar(208, 224, 64), ink);
    return ink;
  };
  const auto survey = draw({}, 0.);
  EXPECT_GT(cv::countNonZero(survey(old)), 30);
  const auto attached = draw({panel, {}}, 0.);
  EXPECT_EQ(cv::countNonZero(attached(old)), 0);
  EXPECT_GT(cv::countNonZero(attached(paper)), 30);
  // The TV crosses the usual label position. The whole numeral should
  // appear below the ink both at rest and when the orbit begins.
  const cv::Mat screen(1080, 1920, CV_8UC3, cv::Scalar(40, 40, 40));
  const cv::Rect below(1045, 438, 85, 53);
  const auto box = OASIS::APRILTAG::LabelBounds(source.size(), 7, paper);
  cv::Mat glyph = cv::Mat::zeros(box.size(), source.type());
  OASIS::APRILTAG::DrawLabel(glyph, 7, cv::Rect({}, box.size()));
  cv::Mat mask;
  cv::inRange(glyph, cv::Scalar(208, 224, 64), cv::Scalar(208, 224, 64), mask);
  for (double t : {0., .01})
  {
    const auto frame = draw({panel, screen}, t);
    cv::Mat scores;
    cv::matchTemplate(frame(below), mask, scores, cv::TM_CCORR_NORMED);
    EXPECT_EQ(cv::countNonZero(scores > .999), 1);
  }
  // Move sideways so neither the print nor its label overlaps the old ink
  const auto shifted = panel.translate(cv::Vec3d(0., .16, 0.));
  const auto moved = draw({shifted, {}}, 0.);
  EXPECT_EQ(cv::countNonZero(moved(paper)), 0);
  EXPECT_GT(cv::countNonZero(moved(cv::Rect(1120, 370, 26, 50))), 30);
  // The orbit also follows the new pose
  const auto before = draw({panel, {}}, 10.);
  const auto after = draw({shifted, {}}, 10.);
  EXPECT_GT(cv::norm(before, after, cv::NORM_L1), 10000.);
}

TEST_F(OrbitTest, ReplacingAMappedPrintMovesItsCalibratedCornersWithoutADetection)
{
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  Map map;
  map.header.frame_id = "T0";
  map.entries.assign(reply.tags.rbegin(), reply.tags.rend());
  Overlay renderer(Overlay::View::Hallway);
  auto draw = [&]()
  {
    auto image = source.clone();
    renderer.Draw(image, &reply, nullptr, 1.);
    return image;
  };
  const auto original = draw();
  const auto poses = ReadTags(map);
  ASSERT_TRUE(poses);
  renderer.SetHallwayTags(*poses);
  EXPECT_EQ(cv::norm(draw(), original, cv::NORM_INF), 0);

  // Raise ID 9 by 40 cm. Its old footprint must be completely clear.
  map.entries.front().pose.pose.position.z += .4;
  const auto changed = ReadTags(map);
  ASSERT_TRUE(changed);
  renderer.SetHallwayTags(*changed);
  const auto moved = draw();
  const cv::Rect old(1280, 340, 70, 110), raised(1280, 190, 70, 110);
  EXPECT_GT(cv::norm(original(old), cv::NORM_INF), 150);
  EXPECT_EQ(cv::norm(moved(old), cv::NORM_INF), 0);
  EXPECT_GT(cv::norm(moved(raised), cv::NORM_INF), 150);
  renderer.SetHallwayTags(*poses);
  EXPECT_EQ(cv::norm(draw(), original, cv::NORM_INF), 0);
  map.entries.front().initialized = false;
  EXPECT_FALSE(ReadTags(map));
  map.entries.front().initialized = true;
  map.entries.front().id = 8;
  EXPECT_FALSE(ReadTags(map));
}

TEST(OrbitTags, RearPayloadAndLabelMatchFrontAndRespectForeground)
{
  const Lens k{cv::Matx33d(500, 0, 160, 0, 500, 120, 0, 0, 1)};
  std::array<TagCorners, 1> tags;
  tags[0].points = {{{-.16, .16, 2}, {.16, .16, 2}, {.16, -.16, 2}, {-.16, -.16, 2}}};
  tags[0].info = {"tag36h11", 0, "", .32, true, true, false};
  std::vector<uint64_t> depth(320 * 240);
  const auto draw = [&]()
  {
    cv::Mat image(240, 320, CV_8UC3, cv::Scalar::all(31));
    DrawOrbitTags(image, tags, {}, k, depth);
    return image;
  };
  const auto front = draw();
  EXPECT_GT(cv::norm(front, cv::NORM_INF), 200);
  for (auto& point : tags[0].points)
    point[0] *= -1;
  EXPECT_EQ(cv::norm(front, draw(), cv::NORM_INF), 0);

  // A metre of foreground covers the entire two-metre print and its label
  std::fill(depth.begin(), depth.end(), uint64_t{std::bit_cast<uint32_t>(1.f)} << 32);
  EXPECT_EQ(cv::norm(draw(), cv::NORM_INF), 31);
  std::fill(depth.begin(), depth.end(), 0);
  for (auto& point : tags[0].points)
    point[0] += .74;
  // The right edge clips the print. The full inscription must still fit.
  const auto edge = draw();
  const auto a = OASIS::APRILTAG::LabelBounds(front.size(), 0, {115, 75, 91, 91});
  const auto b = OASIS::APRILTAG::LabelBounds(edge.size(), 0, {300, 75, 20, 91});
  EXPECT_EQ(b.br().x, edge.cols);
  EXPECT_EQ(cv::norm(front(a), edge(b), cv::NORM_INF), 0);
  EXPECT_GT(cv::norm(edge(cv::Rect(270, 80, 50, 80)), cv::NORM_INF), 200);
}

TEST(OrbitTags, SeparatesCrowdedLabelsWithoutCoveringEitherPrint)
{
  const Lens k{cv::Matx33d(500, 0, 160, 0, 500, 120, 0, 0, 1)};
  // Two 40 pixel prints with 70 pixels between centres
  std::array<TagCorners, 2> tags;
  tags[0].info = {"tag36h11", 0, "", .16, true, true, false};
  tags[0].points = {{{-.24, .08, 2}, {-.08, .08, 2}, {-.08, -.08, 2}, {-.24, -.08, 2}}};
  tags[1] = tags[0];
  tags[1].info.id = 1;
  for (auto& point : tags[1].points)
    point[0] += .28;
  cv::Mat image = cv::Mat::zeros(240, 320, CV_8UC3);
  std::vector<uint64_t> depth(image.total());
  DrawOrbitTags(image, tags, {}, k, depth);
  // Each complete glyph must match once
  for (int id : {0, 1})
  {
    const auto box = OASIS::APRILTAG::LabelBounds(image.size(), id, {95 + 70 * id, 95, 51, 51});
    cv::Mat glyph = cv::Mat::zeros(box.size(), image.type());
    OASIS::APRILTAG::DrawLabel(glyph, id, cv::Rect({}, box.size()));
    cv::Mat scores;
    cv::matchTemplate(image, glyph, scores, cv::TM_CCORR_NORMED);
    EXPECT_EQ(cv::countNonZero(scores > .999), 1);
  }
}

TEST_F(OrbitTest, BackRetainsTagsAndReturnsToUnmodifiedLiveRegistration)
{
  auto reply = StaticScene(scene);
  reply.hallway_valid = true;
  reply.hallway = Distribution(scene.hallway.inv(), cv::Matx33d::zeros(), 0);
  const auto original = reply.hallway;
  apriltag_msgs::msg::AprilTagDetectionArray tags;
  auto& tag = tags.detections.emplace_back();
  tag.id = 5;
  tag.family = "tag36h11";
  const auto camera = scene.hallway;
  for (int j = 0; j < 4; ++j)
  {
    const auto uv = lens.Project(camera * cv::Vec3d(scene.hallwayTags.ptr<double>(4 * tag.id + j)));
    tag.corners[j].x = uv.x + .5;
    tag.corners[j].y = uv.y + .5;
  }
  Overlay renderer(Overlay::View::Hallway);
  cv::Mat live(1080, 1920, CV_8UC3, cv::Scalar::all(90));
  auto before = live.clone();
  renderer.Draw(before, &reply, &tags, 0., {}, depth, desks);
  auto image = live.clone();
  reply.header.stamp.sec = 1;
  renderer.Draw(image, &reply, &tags, 1., {}, depth, desks, {}, 0.);
  EXPECT_EQ(cv::norm(before, image, cv::NORM_INF), 0);
  ASSERT_TRUE(renderer.Orbiting());
  // A missing scene must not flash back to the source camera mid-turn
  image = live.clone();
  renderer.Draw(image, nullptr, &tags, 8., {}, {}, desks, {}, 8.);
  // ID 4 is outside the source image and no scene reply arrived this frame
  EXPECT_GT(cv::norm(image(cv::Rect(800, 250, 65, 90)), cv::NORM_INF), 150);
  EXPECT_GT(cv::norm(image, cv::NORM_INF), 100);
  auto changed = live.clone();
  reply.boxcar_valid = true;
  reply.boxcar = Distribution(scene.Pose(.7), cv::Matx33d::zeros(), 0);
  reply.header.stamp.sec = 9;
  renderer.Draw(changed, &reply, nullptr, 9., {}, depth, desks, {}, 8.);
  EXPECT_GT(cv::norm(image, changed, cv::NORM_INF), 0);
  reply.boxcar_valid = false;
  auto after = live.clone();
  reply.header.stamp.sec = 16;
  renderer.Draw(after, &reply, &tags, 16., {}, depth, desks, {}, 16.);
  EXPECT_FALSE(renderer.Orbiting());
  EXPECT_EQ(cv::norm(before, after, cv::NORM_INF), 0);
  EXPECT_EQ(original, reply.hallway);
}
} // namespace
