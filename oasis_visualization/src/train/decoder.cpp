/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "decoder.hpp"

#include <cstring>
#include <memory>
#include <stdexcept>
extern "C"
{
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
}
namespace OASIS::TRAIN
{
Decoder::~Decoder()
{
  Reset();
}
void Decoder::Reset()
{
  avcodec_free_context(&m_codec);
}
cv::Mat Decoder::Read(std::span<const uint8_t> bytes, bool key, bool hevc, int64_t ns)
{
  if (bytes.empty() || bytes.size() > 8 * 1024 * 1024)
    return {};
  if (!m_codec)
  {
    if (!key)
      return {};
    const auto* codec = avcodec_find_decoder(hevc ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264);
    m_codec = avcodec_alloc_context3(codec);
    if (!m_codec)
      throw std::bad_alloc();
    m_codec->thread_count = 1;
    m_codec->flags |= AV_CODEC_FLAG_LOW_DELAY;
    m_codec->get_format = [](AVCodecContext*, const AVPixelFormat* formats)
    {
      for (auto f = formats; *f != AV_PIX_FMT_NONE; ++f)
        if (*f == AV_PIX_FMT_VAAPI)
          return *f;
      return AV_PIX_FMT_NONE;
    };
    if (!codec ||
        av_hwdevice_ctx_create(&m_codec->hw_device_ctx, AV_HWDEVICE_TYPE_VAAPI, nullptr, nullptr,
                               0) < 0 ||
        avcodec_open2(m_codec, codec, nullptr) < 0)
    {
      Reset();
      throw std::runtime_error("Cannot open VAAPI decoder");
    }
  }
  auto release = [](AVFrame* p) { av_frame_free(&p); };
  std::unique_ptr<AVFrame, decltype(release)> gpu(av_frame_alloc(), release),
      cpu(av_frame_alloc(), release);
  AVPacket* packet = av_packet_alloc();
  if (!packet || !gpu || !cpu || av_new_packet(packet, bytes.size()) < 0)
  {
    av_packet_free(&packet);
    throw std::bad_alloc();
  }
  std::memcpy(packet->data, bytes.data(), bytes.size());
  packet->pts = ns;
  int sent = avcodec_send_packet(m_codec, packet);
  av_packet_free(&packet);
  if (sent < 0)
  {
    Reset();
    return {};
  }
  int read = avcodec_receive_frame(m_codec, gpu.get());
  if (read == AVERROR(EAGAIN))
    return {};
  if (read < 0 || gpu->format != AV_PIX_FMT_VAAPI || gpu->pts != ns || gpu->width != 1920 ||
      gpu->height != 1080 || av_hwframe_transfer_data(cpu.get(), gpu.get(), 0) < 0 ||
      cpu->format != AV_PIX_FMT_NV12)
  {
    Reset();
    throw std::runtime_error("Expected low-delay HD VAAPI NV12 frame with matching PTS");
  }
  m_range = gpu->color_range;
  cv::Mat out(1620, 1920, CV_8U);
  for (int i = 0; i < 2; i++)
  {
    cv::Mat plane(1080 >> i, 1920, CV_8U, cpu->data[i], cpu->linesize[i]);
    plane.copyTo(out.rowRange(1080 * i, 1080 * i + plane.rows));
  }
  return out;
}
} // namespace OASIS::TRAIN
