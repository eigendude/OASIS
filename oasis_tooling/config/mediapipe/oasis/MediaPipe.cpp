/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "MediaPipe.h"

#include "absl/status/statusor.h"
#include "mediapipe/framework/formats/image_frame.h"
#include "mediapipe/tasks/cc/vision/face_landmarker/face_landmarker.h"
#include "mediapipe/tasks/cc/vision/hand_landmarker/hand_landmarker.h"
#include "mediapipe/tasks/cc/vision/pose_landmarker/pose_landmarker.h"

#include <algorithm>
#include <iostream>
#include <memory>

namespace oasis_mp
{
namespace vision = mediapipe::tasks::vision;
namespace
{
template<class Task, class Options>
std::unique_ptr<Task> CreateTask(Options options, const char* path, bool gpu)
{
  options.base_options.model_asset_path = path;
  if (gpu)
  {
    using Base = mediapipe::tasks::core::BaseOptions;
    options.base_options.delegate = Base::GPU;
#if defined(__linux__) && defined(__x86_64__)
    // The desktop WebGPU delegate needs its own device, without EGL sharing.
    // Match MediaPipe's desktop vision defaults to avoid FP16 regressions.
    Base::GpuOptions webgpu;
    webgpu.backend = Base::GpuOptions::WEBGPU;
    webgpu.precision = Base::GpuOptions::FP32;
    options.base_options.delegate_options = webgpu;
#endif
  }
  auto task = Task::Create(std::make_unique<Options>(std::move(options)));
  if (!task.ok())
  {
    std::cerr << path << ": " << task.status() << std::endl;
    return nullptr;
  }
  return std::move(task).value();
}

mediapipe::Image CopyImage(Image image)
{
  auto frame = std::make_shared<mediapipe::ImageFrame>();
  frame->CopyPixelData(mediapipe::ImageFormat::SRGBA, image.width, image.height, image.stride,
                       image.data, mediapipe::ImageFrame::kDefaultAlignmentBoundary);
  return mediapipe::Image(frame);
}

template<class Result, int Rows, int Points>
bool Copy(
    const absl::StatusOr<Result>& result,
    std::vector<mediapipe::tasks::components::containers::NormalizedLandmarks> Result::* field,
    Detections<Rows, Points>& output)
{
  if (!result.ok())
  {
    std::cerr << result.status() << std::endl;
    return false;
  }
  const auto& groups = result.value().*field;
  if (groups.size() > Rows)
    return false;
  output.count = groups.size();
  for (size_t i = 0; i < groups.size(); ++i)
  {
    const auto& points = groups[i].landmarks;
    if (points.size() != Points)
      return false;
    std::transform(points.begin(), points.end(), output.landmarks[i],
                   [](const auto& p) { return Point{p.x, p.y, p.z}; });
  }
  return true;
}
} // namespace

struct Detector
{
  std::unique_ptr<vision::pose_landmarker::PoseLandmarker> pose;
  std::unique_ptr<vision::face_landmarker::FaceLandmarker> face;
  std::unique_ptr<vision::hand_landmarker::HandLandmarker> hand;
  std::unique_ptr<vision::hand_landmarker::HandLandmarker> rightHand;

  ~Detector()
  {
    if (rightHand)
      rightHand->Close().IgnoreError();
    if (hand)
      hand->Close().IgnoreError();
    if (face)
      face->Close().IgnoreError();
    if (pose)
      pose->Close().IgnoreError();
  }
};

namespace
{
Detector* CreateDetector(
    const char* pose, const char* face, const char* hand, int people, bool gpu, bool split)
{
  if (people < 1 || people > MAX_PEOPLE)
    return nullptr;
  auto detector = std::make_unique<Detector>();
  vision::pose_landmarker::PoseLandmarkerOptions bodyOptions;
  bodyOptions.running_mode = vision::core::RunningMode::VIDEO;
  bodyOptions.num_poses = people;
  detector->pose =
      CreateTask<vision::pose_landmarker::PoseLandmarker>(std::move(bodyOptions), pose, gpu);
  if (!detector->pose)
    return nullptr;
  vision::face_landmarker::FaceLandmarkerOptions faceOptions;
  detector->face = CreateTask<vision::face_landmarker::FaceLandmarker>(std::move(faceOptions), face,
                                                                       gpu && !split);
  if (!detector->face)
    return nullptr;
  const auto createHand = [=]
  {
    return CreateTask<vision::hand_landmarker::HandLandmarker>(
        vision::hand_landmarker::HandLandmarkerOptions{}, hand, gpu && !split);
  };
  detector->hand = createHand();
  if (!detector->hand)
    return nullptr;
  if (split)
  {
    detector->rightHand = createHand();
    if (!detector->rightHand)
      return nullptr;
  }
  return detector.release();
}
} // namespace

Detector* OasisMpCreate(const char* pose, const char* face, const char* hand, int people, bool gpu)
{
  return CreateDetector(pose, face, hand, people, gpu, false);
}

Detector* OasisMpCreateSplit(const char* pose, const char* face, const char* hand, int people)
{
  return CreateDetector(pose, face, hand, people, true, true);
}

void OasisMpDestroy(Detector* detector)
{
  delete detector;
}

bool OasisMpBodies(Detector* detector, Image image, int64_t timeMs, Bodies* output)
{
  return Copy(detector->pose->DetectForVideo(CopyImage(image), timeMs),
              &vision::pose_landmarker::PoseLandmarkerResult::pose_landmarks, *output);
}

bool OasisMpFace(Detector* detector, Image crop, Face* output)
{
  return Copy(detector->face->Detect(CopyImage(crop)),
              &vision::face_landmarker::FaceLandmarkerResult::face_landmarks, *output);
}

bool OasisMpHand(Detector* detector, Image crop, Hand* output)
{
  return Copy(detector->hand->Detect(CopyImage(crop)),
              &vision::hand_landmarker::HandLandmarkerResult::hand_landmarks, *output);
}

bool OasisMpRightHand(Detector* detector, Image crop, Hand* output)
{
  return detector->rightHand &&
         Copy(detector->rightHand->Detect(CopyImage(crop)),
              &vision::hand_landmarker::HandLandmarkerResult::hand_landmarks, *output);
}
} // namespace oasis_mp
