// Copyright (C) 2026-2027 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once
#ifdef __aarch64__
#include <cstdint>

#include <arm_neon.h>
namespace station
{
// Eight Cb/Cr samples cover 16 adjacent Y values in the same row.
// Keep the scalar path's signed rounding and saturation before averaging.
inline void sycc16(const uint8_t* y, const uint8_t* cb, const uint8_t* cr, uint8_t* bgr, float* rg)
{
  const auto zero = vdup_n_u8(128);
  auto u = vreinterpretq_s16_u16(vsubl_u8(vld1_u8(cb), zero));
  auto v = vreinterpretq_s16_u16(vsubl_u8(vld1_u8(cr), zero));
  auto light = vld1q_u8(y);
  auto convert = [&](int16_t a, int16_t b)
  {
    auto lo = vmlal_n_s16(vmull_n_s16(vget_low_s16(u), a), vget_low_s16(v), b);
    auto hi = vmlal_n_s16(vmull_n_s16(vget_high_s16(u), a), vget_high_s16(v), b);
    auto offsets = vcombine_s16(vrshrn_n_s32(lo, 8), vrshrn_n_s32(hi, 8));
    auto l = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(light)));
    auto h = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(light)));
    return vcombine_u8(vqmovun_s16(vaddq_s16(l, vzip1q_s16(offsets, offsets))),
                       vqmovun_s16(vaddq_s16(h, vzip2q_s16(offsets, offsets))));
  };
  uint8x16x3_t p{{convert(454, 0), convert(-88, -183), convert(0, 359)}};
  vst3q_u8(bgr, p);
  if (!rg)
    return;
  auto store = [](float* out, uint16x8_t sum)
  {
    vst1q_f32(out, vcvtq_n_f32_u32(vmovl_u16(vget_low_u16(sum)), 1));
    vst1q_f32(out + 4, vcvtq_n_f32_u32(vmovl_u16(vget_high_u16(sum)), 1));
  };
  store(rg, vaddl_u8(vget_low_u8(p.val[1]), vget_low_u8(p.val[2])));
  store(rg + 8, vaddl_u8(vget_high_u8(p.val[1]), vget_high_u8(p.val[2])));
}
} // namespace station
#endif
