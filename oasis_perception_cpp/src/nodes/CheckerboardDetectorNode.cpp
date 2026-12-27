/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "CheckerboardDetectorNode.h"

#include "calibration/CheckerboardDetector.h"

#include <algorithm>
#include <cinttypes>
#include <cstddef>
#include <exception>
#include <string>
#include <string_view>

#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/image_encodings.hpp>

namespace
{
constexpr std::string_view IMAGE_TOPIC = "image";
constexpr std::string_view STATUS_TOPIC = "checkerboard_status";
constexpr std::string_view RESULT_TOPIC = "checkerboard_detection";
constexpr std::string_view DEBUG_IMAGE_TOPIC = "checkerboard_image";

// Request reliable delivery while retaining only the newest queued image
constexpr std::size_t IMAGE_QOS_DEPTH = 1;

// ROS parameter: "camera_model"
// Type: string
// Default: "pinhole"
// Meaning: Informational and reserved for future camera-model-specific
// behavior. The detector currently only uses checkerboard visibility.
constexpr std::string_view CAMERA_MODEL_PARAMETER = "camera_model";
constexpr std::string_view DEFAULT_CAMERA_MODEL = "pinhole";

// ROS parameter: "checkerboard_width"
// Type: integer
// Default: 8
// Meaning: Number of inner checkerboard corners along image x, not squares.
// Valid range: > 0 corners.
constexpr std::string_view CHECKERBOARD_WIDTH_PARAMETER = "checkerboard_width";
constexpr int64_t DEFAULT_CHECKERBOARD_WIDTH = 8;

// ROS parameter: "checkerboard_height"
// Type: integer
// Default: 6
// Meaning: Number of inner checkerboard corners along image y, not squares.
// Valid range: > 0 corners.
constexpr std::string_view CHECKERBOARD_HEIGHT_PARAMETER = "checkerboard_height";
constexpr int64_t DEFAULT_CHECKERBOARD_HEIGHT = 6;

// ROS parameter: "image_transport"
// Type: string
// Default: "raw"
// Meaning: Transport passed to image_transport::create_subscription. Use
// "compressed" for station SD compressed input.
constexpr std::string_view IMAGE_TRANSPORT_PARAMETER = "image_transport";
constexpr std::string_view DEFAULT_IMAGE_TRANSPORT = "raw";

// ROS parameter: "publish_debug_image"
// Type: bool
// Default: true
// Meaning: Publishes checkerboard_image when true. The debug image uses the
// grayscale detector input as a BGR visualization base, with OpenCV's colored
// checkerboard corner overlay drawn on top.
constexpr std::string_view PUBLISH_DEBUG_IMAGE_PARAMETER = "publish_debug_image";
constexpr bool DEFAULT_PUBLISH_DEBUG_IMAGE = true;

// ROS parameter: "use_sb_detector"
// Type: bool
// Default: true
// Meaning: Uses cv::findChessboardCornersSB when true, otherwise classic
// cv::findChessboardCorners.
constexpr std::string_view USE_SB_DETECTOR_PARAMETER = "use_sb_detector";
constexpr bool DEFAULT_USE_SB_DETECTOR = true;

// Require actual contrast in the outer squares as well as the inner corners.
constexpr std::string_view CHECK_CELLS_PARAMETER = "check_cells";

// Use a local brightness reference for large prints under changing lights
constexpr std::string_view CORRECT_SHADING_PARAMETER = "correct_shading";

// ROS parameter: "refine_corners"
// Type: bool
// Default: true
// Meaning: Classic detector only. Applies cv::cornerSubPix after successful
// classic checkerboard detection.
constexpr std::string_view REFINE_CORNERS_PARAMETER = "refine_corners";
constexpr bool DEFAULT_REFINE_CORNERS = true;

// ROS parameter: "processing_interval"
// Type: integer
// Default: 1
// Meaning: Process every Nth received image frame.
// Valid range: > 0 frames.
constexpr std::string_view PROCESSING_INTERVAL_PARAMETER = "processing_interval";
constexpr int64_t DEFAULT_PROCESSING_INTERVAL = 1;

// ROS parameter: "adaptive_thresh"
// Type: bool
// Default: true
// Meaning: Classic detector only. Maps to cv::CALIB_CB_ADAPTIVE_THRESH.
constexpr std::string_view ADAPTIVE_THRESH_PARAMETER = "adaptive_thresh";
constexpr bool DEFAULT_ADAPTIVE_THRESH = true;

// ROS parameter: "normalize_image"
// Type: bool
// Default: true
// Meaning: Applies OpenCV image normalization checkerboard flag. Maps to
// cv::CALIB_CB_NORMALIZE_IMAGE for both SB and classic detector paths.
constexpr std::string_view NORMALIZE_IMAGE_PARAMETER = "normalize_image";
constexpr bool DEFAULT_NORMALIZE_IMAGE = true;

// ROS parameter: "fast_check"
// Type: bool
// Default: true
// Meaning: Classic detector only. Maps to cv::CALIB_CB_FAST_CHECK.
constexpr std::string_view FAST_CHECK_PARAMETER = "fast_check";
constexpr bool DEFAULT_FAST_CHECK = true;

bool IsMonoEncoding(const std::string& encoding)
{
  return encoding == sensor_msgs::image_encodings::MONO8 ||
         encoding == sensor_msgs::image_encodings::MONO16 ||
         encoding == sensor_msgs::image_encodings::TYPE_8UC1 ||
         encoding == sensor_msgs::image_encodings::TYPE_16UC1;
}

cv::Mat ConvertToGray(const cv_bridge::CvImageConstPtr& cvImagePtr)
{
  const cv::Mat& image = cvImagePtr->image;
  const std::string& encoding = cvImagePtr->encoding;

  if (image.empty())
    throw std::invalid_argument("Image is empty");

  if (IsMonoEncoding(encoding))
  {
    if (image.channels() != 1)
      throw std::invalid_argument("Monochrome encoding requires one channel");

    if (encoding == sensor_msgs::image_encodings::MONO8 ||
        encoding == sensor_msgs::image_encodings::TYPE_8UC1)
    {
      if (image.type() != CV_8UC1)
        throw std::invalid_argument("8-bit monochrome encoding has an invalid image type");

      return image;
    }

    if (image.type() != CV_16UC1)
      throw std::invalid_argument("16-bit monochrome encoding has an invalid image type");

    cv::Mat gray8;
    // Scale the full unsigned 16-bit intensity range to unsigned 8-bit
    image.convertTo(gray8, CV_8U, 255.0 / 65535.0);
    return gray8;
  }

  cv::Mat gray;
  if (encoding == sensor_msgs::image_encodings::BGR8)
  {
    if (image.type() != CV_8UC3)
      throw std::invalid_argument("BGR8 encoding has an invalid image type");
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  }
  else if (encoding == sensor_msgs::image_encodings::RGB8)
  {
    if (image.type() != CV_8UC3)
      throw std::invalid_argument("RGB8 encoding has an invalid image type");
    cv::cvtColor(image, gray, cv::COLOR_RGB2GRAY);
  }
  else if (encoding == sensor_msgs::image_encodings::BGRA8)
  {
    if (image.type() != CV_8UC4)
      throw std::invalid_argument("BGRA8 encoding has an invalid image type");
    cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
  }
  else if (encoding == sensor_msgs::image_encodings::RGBA8)
  {
    if (image.type() != CV_8UC4)
      throw std::invalid_argument("RGBA8 encoding has an invalid image type");
    cv::cvtColor(image, gray, cv::COLOR_RGBA2GRAY);
  }
  else
    throw std::invalid_argument("Unsupported image encoding: " + encoding);

  if (gray.type() != CV_8UC1)
    throw std::invalid_argument("Grayscale conversion did not produce CV_8UC1");

  return gray;
}

cv::Mat ConvertGrayToDebugBgr(const cv::Mat& gray)
{
  if (gray.channels() == 1)
  {
    cv::Mat debugBgr;
    cv::cvtColor(gray, debugBgr, cv::COLOR_GRAY2BGR);
    return debugBgr;
  }

  // This should not normally happen because ConvertToGray() returns grayscale,
  // but keep the debug path robust
  cv::Mat gray8;
  if (gray.depth() == CV_8U)
    gray8 = gray;
  else
    // Scale 16-bit grayscale [0, 65535] to 8-bit display range [0, 255]
    gray.convertTo(gray8, CV_8U, 255.0 / 65535.0);

  cv::Mat gray8SingleChannel;
  if (gray8.channels() == 3)
    cv::cvtColor(gray8, gray8SingleChannel, cv::COLOR_BGR2GRAY);
  else if (gray8.channels() == 4)
    cv::cvtColor(gray8, gray8SingleChannel, cv::COLOR_BGRA2GRAY);
  else
    gray8SingleChannel = gray8;

  cv::Mat debugBgr;
  cv::cvtColor(gray8SingleChannel, debugBgr, cv::COLOR_GRAY2BGR);
  return debugBgr;
}
} // namespace

namespace OASIS
{

CheckerboardDetectorNode::CheckerboardDetectorNode(rclcpp::Node& node)
  : m_node(node),
    m_debugPublisher(std::make_unique<image_transport::Publisher>()),
    m_imageSubscriber(std::make_unique<image_transport::Subscriber>()),
    m_detectionCallback([this](const cv::Mat& gray, CALIBRATION::CheckerboardDetection& detection)
                        { detection = m_detector->Detect(gray); }),
    m_debugImageCallback([this](const sensor_msgs::msg::Image::ConstSharedPtr& imageMsg,
                                const cv::Mat& gray,
                                const CALIBRATION::CheckerboardDetection& detection)
                         { PublishDebugImage(imageMsg, gray, detection); }),
    m_statusCallback([this](bool found) { PublishStatus(found); })
{
  m_node.declare_parameter<std::string>(CAMERA_MODEL_PARAMETER.data(), DEFAULT_CAMERA_MODEL.data());
  m_node.declare_parameter<int64_t>(CHECKERBOARD_WIDTH_PARAMETER.data(),
                                    DEFAULT_CHECKERBOARD_WIDTH);
  m_node.declare_parameter<int64_t>(CHECKERBOARD_HEIGHT_PARAMETER.data(),
                                    DEFAULT_CHECKERBOARD_HEIGHT);
  m_node.declare_parameter<std::string>(IMAGE_TRANSPORT_PARAMETER.data(),
                                        DEFAULT_IMAGE_TRANSPORT.data());
  m_node.declare_parameter<bool>(PUBLISH_DEBUG_IMAGE_PARAMETER.data(), DEFAULT_PUBLISH_DEBUG_IMAGE);
  m_node.declare_parameter<bool>("strict_grid", false);
  m_node.declare_parameter<bool>(CHECK_CELLS_PARAMETER.data(), false);
  m_node.declare_parameter<bool>(CORRECT_SHADING_PARAMETER.data(), false);
  m_node.declare_parameter<bool>(USE_SB_DETECTOR_PARAMETER.data(), DEFAULT_USE_SB_DETECTOR);
  m_node.declare_parameter<bool>(REFINE_CORNERS_PARAMETER.data(), DEFAULT_REFINE_CORNERS);
  m_node.declare_parameter<int64_t>(PROCESSING_INTERVAL_PARAMETER.data(),
                                    DEFAULT_PROCESSING_INTERVAL);
  m_node.declare_parameter<bool>(ADAPTIVE_THRESH_PARAMETER.data(), DEFAULT_ADAPTIVE_THRESH);
  m_node.declare_parameter<bool>(NORMALIZE_IMAGE_PARAMETER.data(), DEFAULT_NORMALIZE_IMAGE);
  m_node.declare_parameter<bool>(FAST_CHECK_PARAMETER.data(), DEFAULT_FAST_CHECK);
}

CheckerboardDetectorNode::~CheckerboardDetectorNode() = default;

bool CheckerboardDetectorNode::Initialize()
{
  RCLCPP_INFO(m_node.get_logger(), "Starting checkerboard detector...");

  std::string cameraModel;
  m_node.get_parameter(CAMERA_MODEL_PARAMETER.data(), cameraModel);
  if (cameraModel.empty())
    cameraModel = std::string{DEFAULT_CAMERA_MODEL};

  std::string imageTransport;
  m_node.get_parameter(IMAGE_TRANSPORT_PARAMETER.data(), imageTransport);
  if (imageTransport.empty())
    imageTransport = std::string{DEFAULT_IMAGE_TRANSPORT};

  CALIBRATION::CheckerboardDetectorOptions options{};
  int64_t checkerboardWidth = DEFAULT_CHECKERBOARD_WIDTH;
  int64_t checkerboardHeight = DEFAULT_CHECKERBOARD_HEIGHT;
  m_node.get_parameter(CHECKERBOARD_WIDTH_PARAMETER.data(), checkerboardWidth);
  m_node.get_parameter(CHECKERBOARD_HEIGHT_PARAMETER.data(), checkerboardHeight);

  if (checkerboardWidth <= 0 || checkerboardHeight <= 0)
  {
    RCLCPP_ERROR(m_node.get_logger(), "Checkerboard dimensions must be positive");
    return false;
  }

  options.checkerboardWidth = static_cast<int>(checkerboardWidth);
  options.checkerboardHeight = static_cast<int>(checkerboardHeight);
  m_node.get_parameter("strict_grid", options.strictGrid);
  m_node.get_parameter(CHECK_CELLS_PARAMETER.data(), options.checkCells);
  m_node.get_parameter(CORRECT_SHADING_PARAMETER.data(), options.correctShading);
  m_node.get_parameter(USE_SB_DETECTOR_PARAMETER.data(), options.useSbDetector);
  m_node.get_parameter(REFINE_CORNERS_PARAMETER.data(), options.refineCorners);
  m_node.get_parameter(ADAPTIVE_THRESH_PARAMETER.data(), options.adaptiveThresh);
  m_node.get_parameter(NORMALIZE_IMAGE_PARAMETER.data(), options.normalizeImage);
  m_node.get_parameter(FAST_CHECK_PARAMETER.data(), options.fastCheck);

  m_node.get_parameter(PUBLISH_DEBUG_IMAGE_PARAMETER.data(), m_publishDebugImage);
  m_node.get_parameter(PROCESSING_INTERVAL_PARAMETER.data(), m_processingInterval);
  if (m_processingInterval <= 0)
  {
    RCLCPP_WARN(m_node.get_logger(), "Invalid processing interval %" PRId64 ". Using 1.",
                m_processingInterval);
    m_processingInterval = DEFAULT_PROCESSING_INTERVAL;
  }

  try
  {
    m_detector = std::make_unique<CALIBRATION::CheckerboardDetector>(options);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(m_node.get_logger(), "Failed to initialize checkerboard detector: %s", e.what());
    return false;
  }

  RCLCPP_INFO(m_node.get_logger(), "Camera model: %s", cameraModel.c_str());
  RCLCPP_INFO(m_node.get_logger(), "Image topic: %s", IMAGE_TOPIC.data());
  RCLCPP_INFO(m_node.get_logger(), "Image transport: %s", imageTransport.c_str());
  RCLCPP_INFO(m_node.get_logger(), "Status topic: %s", STATUS_TOPIC.data());
  RCLCPP_INFO(m_node.get_logger(), "Debug image topic: %s", DEBUG_IMAGE_TOPIC.data());
  RCLCPP_INFO(m_node.get_logger(), "Checkerboard inner corners: %dx%d", options.checkerboardWidth,
              options.checkerboardHeight);
  RCLCPP_INFO(m_node.get_logger(), "Using SB detector: %s",
              options.useSbDetector ? "true" : "false");
  RCLCPP_INFO(m_node.get_logger(), "Publishing debug image: %s",
              m_publishDebugImage ? "true" : "false");
  RCLCPP_INFO(m_node.get_logger(), "Processing interval: %" PRId64, m_processingInterval);

  m_statusPublisher = m_node.create_publisher<std_msgs::msg::Bool>(
      STATUS_TOPIC.data(), rclcpp::SensorDataQoS().keep_last(1));

  m_resultPublisher = m_node.create_publisher<oasis_msgs::msg::CheckerboardDetection>(
      RESULT_TOPIC.data(), rclcpp::SensorDataQoS());

  const rclcpp::QoS imageQos =
      rclcpp::QoS{rclcpp::KeepLast(IMAGE_QOS_DEPTH)}.reliable().durability_volatile();

  if (m_publishDebugImage)
    *m_debugPublisher =
        image_transport::create_publisher(m_node, DEBUG_IMAGE_TOPIC.data(), imageQos);

  *m_imageSubscriber = image_transport::create_subscription(
      m_node, IMAGE_TOPIC.data(),
      [this](const sensor_msgs::msg::Image::ConstSharedPtr& imageMsg)
      {
        if (imageMsg)
          OnImage(imageMsg);
      },
      imageTransport, imageQos);

  RCLCPP_INFO(m_node.get_logger(), "Started checkerboard detector");

  return true;
}

void CheckerboardDetectorNode::Deinitialize()
{
  if (m_imageSubscriber)
    m_imageSubscriber->shutdown();

  if (m_debugPublisher)
    m_debugPublisher->shutdown();

  m_statusPublisher.reset();
  m_resultPublisher.reset();
  m_detector.reset();
  m_frameCount = 0;
  m_lastStamp = 0;
  m_pendingMiss = false;
}

void CheckerboardDetectorNode::OnImage(const sensor_msgs::msg::Image::ConstSharedPtr& imageMsg)
{
  try
  {
    ProcessImage(imageMsg);
  }
  catch (const cv::Exception& e)
  {
    RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                          "Unexpected OpenCV exception while processing image: %s", e.what());
    PublishResult(*imageMsg, nullptr);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                          "Unexpected exception while processing image: %s", e.what());
    PublishResult(*imageMsg, nullptr);
  }
}

void CheckerboardDetectorNode::ProcessImage(const sensor_msgs::msg::Image::ConstSharedPtr& imageMsg)
{
  ++m_frameCount;
  if ((m_frameCount - 1) % static_cast<uint64_t>(m_processingInterval) != 0)
    return;

  const cv_bridge::CvImageConstPtr cvImagePtr =
      cv_bridge::toCvShare(*imageMsg, imageMsg, imageMsg->encoding);

  if (!cvImagePtr || cvImagePtr->image.empty())
  {
    RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                         "Received empty image frame");
    PublishResult(*imageMsg, nullptr);
    return;
  }

  const cv::Mat gray = ConvertToGray(cvImagePtr);

  CALIBRATION::CheckerboardDetection detection{};
  try
  {
    m_detectionCallback(gray, detection);
  }
  catch (const cv::Exception& e)
  {
    RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                          "OpenCV checkerboard detection exception: %s", e.what());
    PublishResult(*imageMsg, nullptr);
    return;
  }

  PublishResult(*imageMsg, &detection);

  try
  {
    m_debugImageCallback(imageMsg, gray, detection);
  }
  catch (const cv::Exception& e)
  {
    RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                         "OpenCV debug image exception: %s", e.what());
  }
  catch (const std::exception& e)
  {
    RCLCPP_WARN_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                         "Unexpected debug image exception: %s", e.what());
  }
}

void CheckerboardDetectorNode::PublishDebugImage(
    const sensor_msgs::msg::Image::ConstSharedPtr& imageMsg,
    const cv::Mat& gray,
    const CALIBRATION::CheckerboardDetection& detection)
{
  if (!m_publishDebugImage || !m_debugPublisher || m_debugPublisher->getNumSubscribers() == 0)
    return;

  cv_bridge::CvImage debugImage;
  debugImage.header = imageMsg->header;
  debugImage.encoding = sensor_msgs::image_encodings::BGR8;
  debugImage.image = ConvertGrayToDebugBgr(gray);

  const auto& options = m_detector->Options();
  const cv::Size patternSize{options.checkerboardWidth, options.checkerboardHeight};
  cv::drawChessboardCorners(debugImage.image, patternSize, detection.corners, detection.found);
  m_debugPublisher->publish(debugImage.toImageMsg());
}

void CheckerboardDetectorNode::PublishStatus(bool found)
{
  if (!m_statusPublisher)
    return;

  std_msgs::msg::Bool statusMsg;
  statusMsg.data = found;
  m_statusPublisher->publish(statusMsg);
}

void CheckerboardDetectorNode::PublishResult(const sensor_msgs::msg::Image& image,
                                             const CALIBRATION::CheckerboardDetection* detection)
{
  try
  {
    if (detection && detection->valid && (!m_detector || !m_detector->Options().checkCells))
      m_statusCallback(detection->found);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                          "Failed to publish checkerboard status: %s", e.what());
  }

  // Never let a metadata error trigger a second, false status for this frame
  if (!m_resultPublisher)
    return;

  try
  {
    const auto& options = m_detector->Options();
    oasis_msgs::msg::CheckerboardDetection result;
    result.header = image.header;
    result.image_width = image.width;
    result.image_height = image.height;
    result.pattern_width = options.checkerboardWidth;
    result.pattern_height = options.checkerboardHeight;
    result.valid = detection && detection->valid;
    if (result.valid && detection->found)
    {
      const std::size_t count =
          static_cast<std::size_t>(result.pattern_width) * result.pattern_height;
      result.valid =
          detection->corners.size() == count &&
          std::all_of(
              detection->corners.begin(), detection->corners.end(), [&](const auto& pt)
              { return pt.x >= 0 && pt.x < image.width && pt.y >= 0 && pt.y < image.height; });
      result.found = result.valid;
      if (result.found)
      {
        result.corners_xy.reserve(2 * count);
        for (const auto& point : detection->corners)
        {
          result.corners_xy.push_back(point.x);
          result.corners_xy.push_back(point.y);
        }
      }
    }
    m_resultPublisher->publish(result);
    if (options.checkCells)
    {
      const auto stamp = rclcpp::Time(image.header.stamp).nanoseconds();
      if (stamp <= m_lastStamp)
        return;
      m_lastStamp = stamp;
      // The park consumer treats a falling edge as a crossing.
      // Require consecutive misses on distinct exposures.
      if (result.valid && (result.found || m_pendingMiss))
        m_statusCallback(result.found);
      m_pendingMiss = result.valid && !result.found;
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_THROTTLE(m_node.get_logger(), *m_node.get_clock(), 5000,
                          "Failed to publish checkerboard detection: %s", e.what());
  }
}
} // namespace OASIS
