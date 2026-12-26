/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/avfoundation/Hevc.hpp"

#include "camera/Nv12.hpp"

#include <cstring>
#include <stdexcept>

#import <Foundation/Foundation.h>
#import <VideoToolbox/VideoToolbox.h>
extern "C"
{
#include <libswscale/swscale.h>
}

namespace OASIS::Camera
{
namespace
{
// Preserve the FFmpeg image transport time base and bits per picture
constexpr int RATE = 100;

void Check(OSStatus status)
{
  if (status)
    throw std::runtime_error("VideoToolbox HEVC status " + std::to_string(status));
}

std::vector<uint8_t> AnnexB(CMSampleBufferRef sample)
{
  auto format = CMSampleBufferGetFormatDescription(sample);
  auto data = CMSampleBufferGetDataBuffer(sample);
  if (!format || !data)
    throw std::runtime_error("Missing HEVC sample data");

  std::vector<uint8_t> output;
  size_t count = 0;
  int lengthBytes = 0;
  Check(CMVideoFormatDescriptionGetHEVCParameterSetAtIndex(format, 0, nullptr, nullptr, &count,
                                                           &lengthBytes));
  if (lengthBytes != 4 || count == 0)
    throw std::runtime_error("Invalid HEVC parameter sets");
  for (size_t i = 0; i < count; ++i)
  {
    const uint8_t* bytes = nullptr;
    size_t length = 0;
    Check(CMVideoFormatDescriptionGetHEVCParameterSetAtIndex(format, i, &bytes, &length, nullptr,
                                                             nullptr));
    output.insert(output.end(), {0, 0, 0, 1});
    output.insert(output.end(), bytes, bytes + length);
  }

  // VideoToolbox returns big-endian lengths in place of Annex B start codes
  size_t pos = output.size();
  const size_t size = CMBlockBufferGetDataLength(data);
  output.resize(pos + size);
  Check(CMBlockBufferCopyDataBytes(data, 0, size, output.data() + pos));
  while (pos < output.size())
  {
    if (output.size() - pos < 4)
      throw std::runtime_error("Truncated HEVC length");
    uint32_t length;
    std::memcpy(&length, output.data() + pos, sizeof(length));
    const size_t bytes = CFSwapInt32BigToHost(length);
    if (!bytes || bytes > output.size() - pos - 4)
      throw std::runtime_error("Invalid HEVC NAL unit");
    std::memcpy(output.data() + pos, "\0\0\0\1", 4);
    pos += bytes + 4;
  }
  return output;
}
} // namespace

class Hevc::Impl
{
public:
  ~Impl()
  {
    if (session)
    {
      VTCompressionSessionInvalidate(session);
      CFRelease(session);
    }
    if (buffer)
      CVPixelBufferRelease(buffer);
    sws_freeContext(convert);
  }

  VTCompressionSessionRef session{};
  CVPixelBufferRef buffer{};
  SwsContext* convert{};
  int width{}, height{};
};

Hevc::Hevc(int width, int height, int bitRate) : m_impl(std::make_unique<Impl>())
{
  auto& encoder = *m_impl;
  if (bitRate <= 0 || width <= 0 || height <= 0 || width % 2 || height % 2)
    throw std::invalid_argument("Invalid HEVC geometry or rate");
  encoder.width = width;
  encoder.height = height;
  encoder.convert =
      sws_getContext(width, height, AV_PIX_FMT_BGR24, width, height, AV_PIX_FMT_YUV420P,
                     SWS_FAST_BILINEAR, nullptr, nullptr, nullptr);
  if (!encoder.convert)
    throw std::runtime_error("Cannot initialize HEVC color conversion");
  Check(CVPixelBufferCreate(nullptr, width, height, kCVPixelFormatType_420YpCbCr8Planar, nullptr,
                            &encoder.buffer));
  NSDictionary* hardware = @{
    (__bridge NSString*)kVTVideoEncoderSpecification_RequireHardwareAcceleratedVideoEncoder : @YES
  };
  Check(VTCompressionSessionCreate(nullptr, width, height, kCMVideoCodecType_HEVC,
                                   (__bridge CFDictionaryRef)hardware, nullptr, nullptr, nullptr,
                                   nullptr, &encoder.session));
  NSDictionary* settings = @{
    (__bridge NSString*)kVTCompressionPropertyKey_RealTime : @YES,
    (__bridge NSString*)kVTCompressionPropertyKey_AllowFrameReordering : @NO,
    (__bridge NSString*)kVTCompressionPropertyKey_MaxKeyFrameInterval : @1,
    (__bridge NSString*)kVTCompressionPropertyKey_AverageBitRate : @(bitRate),
    (__bridge NSString*)kVTCompressionPropertyKey_ExpectedFrameRate : @(RATE)
  };
  Check(VTSessionSetProperties(encoder.session, (__bridge CFDictionaryRef)settings));
  Check(VTCompressionSessionPrepareToEncodeFrames(encoder.session));
}

Hevc::~Hevc() = default;

std::vector<uint8_t> Hevc::Encode(std::span<const uint8_t> bgr,
                                  int64_t pts,
                                  PublicationTiming* timing)
{
  @autoreleasepool
  {
    auto& encoder = *m_impl;
    if (bgr.size() != BgrSize(encoder.width, encoder.height))
      throw std::invalid_argument("Wrong BGR frame length");
    auto buffer = encoder.buffer;
    Check(CVPixelBufferLockBaseAddress(buffer, 0));
    const uint8_t* source[]{bgr.data(), nullptr, nullptr, nullptr};
    const int inputStride[]{3 * encoder.width, 0, 0, 0};
    uint8_t* planes[4]{};
    int strides[4]{};
    for (int i = 0; i < 3; ++i)
    {
      planes[i] = static_cast<uint8_t*>(CVPixelBufferGetBaseAddressOfPlane(buffer, i));
      strides[i] = static_cast<int>(CVPixelBufferGetBytesPerRowOfPlane(buffer, i));
    }
    const int rows =
        sws_scale(encoder.convert, source, inputStride, 0, encoder.height, planes, strides);
    Check(CVPixelBufferUnlockBaseAddress(buffer, 0));
    if (rows != encoder.height)
      throw std::runtime_error("Incomplete BGR conversion");

    // Drain this picture on the publication worker before reusing the buffer.
    // Waiting until the next capture adds a whole frame interval or more.
    __block id result = nil;
    const auto time = CMTimeMake(pts, RATE);
    __block int64_t completion = 0;
    if (timing)
      timing->submit = Tick();
    Check(VTCompressionSessionEncodeFrameWithOutputHandler(
        encoder.session, buffer, time, CMTimeMake(1, RATE), nullptr, nullptr,
        ^(OSStatus status, VTEncodeInfoFlags flags, CMSampleBufferRef sample) {
          if (timing)
            completion = Tick();
          if (!status && !(flags & kVTEncodeInfo_FrameDropped) && sample)
            result = (__bridge id)sample;
        }));
    if (timing)
      timing->sent = Tick();
    Check(VTCompressionSessionCompleteFrames(encoder.session, time));
    if (timing)
    {
      timing->complete = completion;
      timing->drained = Tick();
    }
    if (!result)
      throw std::runtime_error("VideoToolbox did not return the current picture");
    return AnnexB((__bridge CMSampleBufferRef)result);
  }
}
} // namespace OASIS::Camera
