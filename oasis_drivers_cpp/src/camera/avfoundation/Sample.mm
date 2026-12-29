/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/avfoundation/Sample.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#import <Foundation/Foundation.h>

namespace OASIS::Camera
{
namespace
{
class ReadLock
{
public:
  explicit ReadLock(CVPixelBufferRef buffer) : m_buffer(buffer)
  {
    if (CVPixelBufferLockBaseAddress(buffer, kCVPixelBufferLock_ReadOnly) != kCVReturnSuccess)
      throw std::runtime_error("CVPixelBufferLockBaseAddress failed");
  }
  ~ReadLock() { CVPixelBufferUnlockBaseAddress(m_buffer, kCVPixelBufferLock_ReadOnly); }

private:
  CVPixelBufferRef m_buffer;
};

Plane GetPlane(CVPixelBufferRef buffer, size_t index)
{
  const size_t height = CVPixelBufferGetHeightOfPlane(buffer, index);
  const size_t stride = CVPixelBufferGetBytesPerRowOfPlane(buffer, index);
  auto* data = static_cast<uint8_t*>(CVPixelBufferGetBaseAddressOfPlane(buffer, index));
  if (!height || !data || stride > std::numeric_limits<size_t>::max() / height)
    throw std::runtime_error("Invalid CoreVideo plane address or byte count");
  return {{data, height * stride}, CVPixelBufferGetWidthOfPlane(buffer, index), height, stride};
}

id Attachment(CMSampleBufferRef sample, CFStringRef key)
{
  id entry =
      CFBridgingRelease(CVBufferCopyAttachment(CMSampleBufferGetImageBuffer(sample), key, nullptr));
  return entry
             ?: (__bridge id)CMFormatDescriptionGetExtension(
                    CMSampleBufferGetFormatDescription(sample), key);
}

class Sample final : public Frame
{
public:
  Sample(CMSampleBufferRef sample, int64_t stamp, FrameClock clock)
    : Frame(stamp, clock), m_sample(sample)
  {
    CFRetain(sample);
  }
  ~Sample() override { CFRelease(m_sample); }

  int64_t ExposureNs() const override
  {
    @autoreleasepool
    {
      NSDictionary* exif =
          (__bridge NSDictionary*)CMGetAttachment(m_sample, CFSTR("{Exif}"), nullptr);
      if ([exif isKindOfClass:NSDictionary.class])
      {
        id seconds = exif[@"ExposureTime"];
        if ([seconds isKindOfClass:NSNumber.class])
        {
          const auto ns = [seconds doubleValue] * 1e9;
          if (ns > 0 && ns < static_cast<double>(INT64_MAX))
            return std::llround(ns);
        }
      }
      return 0;
    }
  }

  Color GetColor() const override
  {
    @autoreleasepool
    {
      auto value = [&](CFStringRef key) -> std::string
      {
        id entry = Attachment(m_sample, key);
        return entry ? std::string([[entry description] UTF8String]) : "";
      };
      return {FullRange(),
              value(kCVImageBufferYCbCrMatrixKey),
              value(kCVImageBufferColorPrimariesKey),
              value(kCVImageBufferTransferFunctionKey),
              value(kCVImageBufferChromaLocationTopFieldKey),
              value(kCVImageBufferChromaLocationBottomFieldKey)};
    }
  }

  void Write(std::span<uint8_t> native,
             std::span<uint8_t> bgr,
             BgrConverter& converter,
             const Interpretation& color) const override
  {
    if (native.empty() && bgr.empty())
      return;
    const auto buffer = Buffer();
    ReadLock lock(buffer);
    Nv12View view(CVPixelBufferGetWidth(buffer), CVPixelBufferGetHeight(buffer),
                  GetPlane(buffer, 0), GetPlane(buffer, 1));
    if (!native.empty())
      view.Pack(native);
    if (!bgr.empty())
      converter.Convert(view, FullRange(), color, bgr);
  }

private:
  CVPixelBufferRef Buffer() const { return CMSampleBufferGetImageBuffer(m_sample); }
  bool FullRange() const
  {
    return CVPixelBufferGetPixelFormatType(Buffer()) ==
           kCVPixelFormatType_420YpCbCr8BiPlanarFullRange;
  }
  CMSampleBufferRef m_sample;
};
} // namespace
std::shared_ptr<const Frame> RetainFrame(
    CMSampleBufferRef sample, int64_t stamp, int width, int height, OSType format, FrameClock clock)
{
  auto buffer = CMSampleBufferGetImageBuffer(sample);
  if (!buffer || !CMSampleBufferGetFormatDescription(sample) ||
      (format != kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange &&
       format != kCVPixelFormatType_420YpCbCr8BiPlanarFullRange) ||
      CVPixelBufferGetPixelFormatType(buffer) != format ||
      CVPixelBufferGetWidth(buffer) != static_cast<size_t>(width) ||
      CVPixelBufferGetHeight(buffer) != static_cast<size_t>(height) ||
      CVPixelBufferGetPlaneCount(buffer) != 2)
    throw std::runtime_error("Delivered buffer does not match negotiated two-plane NV12 geometry");
  id transfer = Attachment(sample, kCVImageBufferTransferFunctionKey);
  if ([transfer isEqual:(__bridge id)kCVImageBufferTransferFunction_SMPTE_ST_2084_PQ] ||
      [transfer isEqual:(__bridge id)kCVImageBufferTransferFunction_ITU_R_2100_HLG])
    throw std::runtime_error("Received HDR transfer on SDR camera output");
  return std::make_shared<Sample>(sample, stamp, clock);
}
} // namespace OASIS::Camera
