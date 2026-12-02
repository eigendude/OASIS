/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/Nv12.hpp"

#include <algorithm>
#include <climits>
#include <cstring>
#include <limits>
#include <stdexcept>

extern "C"
{
#include <libswscale/swscale.h>
}

namespace OASIS::Camera
{
namespace
{
size_t PixelCount(size_t w, size_t h)
{
  // ROS dimensions and serialized sequence lengths are unsigned 32-bit
  if (!w || !h || w % 2 || h % 2 || w > UINT32_MAX / h)
    throw std::invalid_argument("NV12 needs nonzero even, representable dimensions");
  return w * h;
}

void Validate(const Plane& plane, size_t width, size_t height, size_t rowBytes)
{
  if (plane.width != width || plane.height != height || !plane.bytes.data() ||
      plane.stride < rowBytes || plane.stride > INT_MAX || plane.bytes.size() < rowBytes ||
      (height - 1) > (plane.bytes.size() - rowBytes) / plane.stride)
    throw std::invalid_argument("Invalid NV12 plane geometry, address, stride or length");
}
} // namespace

size_t PackedSize(size_t w, size_t h)
{
  const size_t pixels = PixelCount(w, h);
  // Four Y samples share two chroma bytes per 2x2 block
  if (pixels > UINT32_MAX - pixels / 2)
    throw std::length_error("NV12 sequence exceeds ROS wire limit");
  return pixels + pixels / 2;
}

size_t BgrSize(size_t w, size_t h)
{
  const size_t pixels = PixelCount(w, h);
  // B, G and R each occupy a byte per visible pixel
  if (pixels > UINT32_MAX / 3 || w > INT_MAX / 3 || h > INT_MAX)
    throw std::length_error("BGR geometry exceeds ROS or converter limits");
  return pixels * 3;
}

Nv12View::Nv12View(size_t w, size_t h, Plane y, Plane uv) : m_y(y), m_uv(uv)
{
  PackedSize(w, h);
  Validate(y, w, h, w);
  Validate(uv, w / 2, h / 2, w);
}

void Nv12View::Pack(std::span<uint8_t> output) const
{
  if (output.size() != PackedSize(m_y.width, m_y.height))
    throw std::length_error("Invalid packed NV12 destination");
  for (const auto& plane : {m_y, m_uv})
    for (size_t row = 0; row < plane.height; ++row)
    {
      std::memcpy(output.data(), plane.bytes.data() + row * plane.stride, m_y.width);
      output = output.subspan(m_y.width);
    }
}

Interpretation Interpret(const Color& color, const std::string& overrideMatrix)
{
  if (!overrideMatrix.empty() && overrideMatrix != "601" && overrideMatrix != "709")
    throw std::invalid_argument("matrix_override must be empty, 601 or 709");

  // Preserve nonlinear SDR RGB code values without a gamut/transfer transform
  if (!color.transfer.empty() && color.transfer != "ITU_R_709_2" && color.transfer != "sRGB" &&
      color.transfer != "SMPTE_240M_1995" && color.transfer != "ITU_R_2020" &&
      color.transfer != "IEC_sRGB")
    return {"", "unsupported"};
  if (!overrideMatrix.empty())
    return {overrideMatrix, "override"};
  if (color.matrix == "ITU_R_601_4")
    return {"601", "reported"};
  if (color.matrix == "ITU_R_709_2")
    return {"709", "reported"};
  return {"", color.matrix.empty() ? "absent" : "unsupported"};
}

BgrConverter::~BgrConverter()
{
  sws_freeContext(m_context);
}

void BgrConverter::Convert(const Nv12View& view,
                           bool fullRange,
                           const Interpretation& interpretation,
                           std::span<uint8_t> output)
{
  const auto& y = view.m_y;
  const auto& uv = view.m_uv;
  if (interpretation.matrix != "601" && interpretation.matrix != "709")
    throw std::invalid_argument("Unsupported SDR color interpretation");
  if (output.size() != BgrSize(y.width, y.height))
    throw std::length_error("Invalid BGR destination");
  const int w = static_cast<int>(y.width);
  const int h = static_cast<int>(y.height);
  m_context = sws_getCachedContext(m_context, w, h, AV_PIX_FMT_NV12, w, h, AV_PIX_FMT_BGR24,
                                   SWS_POINT | SWS_ACCURATE_RND, nullptr, nullptr, nullptr);
  if (!m_context)
    throw std::runtime_error("Unable to allocate libswscale context");
  const int* coefficients =
      sws_getCoefficients(interpretation.matrix == "601" ? SWS_CS_ITU601 : SWS_CS_ITU709);
  // libswscale brightness is zero, contrast and saturation are unity in Q16
  constexpr int unity = 1 << 16;
  if (sws_setColorspaceDetails(m_context, coefficients, fullRange, coefficients, 1, 0, unity,
                               unity) < 0)
    throw std::runtime_error("Unable to set NV12 conversion matrix/range");
  const uint8_t* source[4]{y.bytes.data(), uv.bytes.data()};
  int strides[4]{static_cast<int>(y.stride), static_cast<int>(uv.stride)};
  uint8_t* dest[4]{output.data()};
  int destStrides[4]{3 * w};
  if (sws_scale(m_context, source, strides, 0, h, dest, destStrides) != h)
    throw std::runtime_error("Incomplete NV12 to BGR conversion");
}
} // namespace OASIS::Camera
