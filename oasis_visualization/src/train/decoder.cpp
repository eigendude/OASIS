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
  const bool cuda = m_backend == Backend::Cuda;
  const auto format = cuda ? AV_PIX_FMT_CUDA : AV_PIX_FMT_VAAPI;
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
    m_codec->get_format = [](AVCodecContext* ctx, const AVPixelFormat* formats)
    {
      const auto* device = reinterpret_cast<AVHWDeviceContext*>(ctx->hw_device_ctx->data);
      const auto target =
          device->type == AV_HWDEVICE_TYPE_CUDA ? AV_PIX_FMT_CUDA : AV_PIX_FMT_VAAPI;
      for (auto f = formats; *f != AV_PIX_FMT_NONE; ++f)
        if (*f == target)
          return *f;
      return AV_PIX_FMT_NONE;
    };
    if (!codec ||
        av_hwdevice_ctx_create(&m_codec->hw_device_ctx,
                               cuda ? AV_HWDEVICE_TYPE_CUDA : AV_HWDEVICE_TYPE_VAAPI, nullptr,
                               nullptr, 0) < 0 ||
        avcodec_open2(m_codec, codec, nullptr) < 0)
    {
      Reset();
      throw std::runtime_error("Cannot open hardware decoder");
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
  if (read < 0 || gpu->format != format || gpu->pts != ns || gpu->width != 1920 ||
      gpu->height != 1080 || !gpu->hw_frames_ctx)
  {
    Reset();
    throw std::runtime_error("Expected low-delay HD hardware frame with matching PTS");
  }
  const auto* frames = reinterpret_cast<const AVHWFramesContext*>(gpu->hw_frames_ctx->data);
  // NV12 has one full luma plane followed by half as many chroma rows.
  // H.264 may align 1080 up to 1088 for complete 16-line macroblocks.
  const int height = frames->height;
  const int width = frames->width;
  if (frames->sw_format != AV_PIX_FMT_NV12 || width != gpu->width ||
      (height != gpu->height && height != 1088))
  {
    Reset();
    throw std::runtime_error("Unexpected Hardware NV12 allocation");
  }
  // Transfer directly into independently owned storage. Pending frames
  // can outlive this decoder, including across a keyframe reset.
  cv::Mat out(height * 3 / 2, width, CV_8U);
  auto owner = std::make_unique<cv::Mat>(out);
  cpu->buf[0] = av_buffer_create(
      out.data, out.total(), [](void* ref, uint8_t*) { delete static_cast<cv::Mat*>(ref); },
      owner.get(), 0);
  if (!cpu->buf[0])
    throw std::bad_alloc();
  owner.release();
  cpu->format = AV_PIX_FMT_NV12;
  cpu->width = gpu->width;
  cpu->height = gpu->height;
  cpu->data[0] = out.data;
  cpu->data[1] = out.ptr(height);
  cpu->linesize[0] = cpu->linesize[1] = width;
  if (av_hwframe_transfer_data(cpu.get(), gpu.get(), 0) < 0)
  {
    Reset();
    throw std::runtime_error("Hardware NV12 transfer failed");
  }
  m_range = gpu->color_range;
  // Only a padded surface needs compaction. The luma never moves.
  if (height != gpu->height)
    std::memmove(out.ptr(gpu->height), out.ptr(height), width * gpu->height / 2);
  return out.rowRange(0, gpu->height * 3 / 2);
}
} // namespace OASIS::TRAIN
