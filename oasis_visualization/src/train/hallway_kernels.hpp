/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

namespace OASIS::TRAIN
{
// Keep the multiplication and addition order of the scalar and AVX2
// projectors, including the separately rounded row and column terms
inline constexpr char HALLWAY_KERNELS[] = R"CLC(
#pragma OPENCL EXTENSION cl_khr_int64_extended_atomics : enable
#pragma OPENCL FP_CONTRACT OFF

uint bgr(global const uchar* image, int i)
{
  const uchar3 c = vload3(i, image);
  return (uint)c.x | ((uint)c.y << 8) | ((uint)c.z << 16);
}

void splat(global ulong* nearest, int cols, int rows, float3 p, float z,
           float scale, uint color)
{
  // Match the 5 cm near plane and retain all inverse depth bits. Refine
  // the reciprocal on devices without correctly rounded float division.
  if (p.z < .05f)
    return;
  float inv = 1.f / p.z;
  inv = fma(inv, fma(-p.z, inv, 1.f), inv);
  const float2 pixel = p.xy * inv;
  const float width = z * inv * scale;
  // Cover 2 x 2 samples until magnified by 25%, up to a 3 px radius
  const int r = width > 1.25f ? min(3, convert_int_rte(width)) : 0;
  const int2 uv = r ? convert_int2_rte(pixel) : convert_int2_rtn(pixel);
  const int2 first = max(uv - r, (int2)(0));
  const int2 last = min(uv + max(1, r), (int2)(cols - 1, rows - 1));
  // One atomic comparison includes the surface flag and BGR tie breaker
  const ulong key = ((ulong)as_uint(inv) << 32) | color;
  for (int y = first.y; y <= last.y; ++y)
    for (int x = first.x; x <= last.x; ++x)
      atom_max(nearest + y * cols + x, key);
}

kernel void project(global const uchar* image, global const ushort* depth,
                    global const ushort* paint, global const uchar* surface,
                    global ulong* nearest, float4 dx, float4 dy, float4 origin,
                    float4 shift, float scale, float wallY, int showWall)
{
  const int x = get_global_id(0), y = get_global_id(1);
  const int cols = get_global_size(0), rows = get_global_size(1);
  const int i = y * cols + x;
  const int ink = paint[i];
  const int mm = ink ? ink : depth[i];
  const uint color = bgr(image, i);
  if (!ink && (!color || mm < 300 || mm > 4500))
    return;
  const float z = mm * .001f;
  const float4 ray = (dy * (float)y + origin) + dx * (float)x;
  const float4 point = shift + ray * z;
  const uchar kind = surface[i];
  if (!showWall && (ink ? kind == PRINT : point.w <= wallY))
    return;
  const uint flag = kind == BOXCAR ? 1u << 24 : 0;
  splat(nearest, cols, rows, point.xyz, z, scale, color | flag);

  // Interpolate painted surfaces at 5 mm spacing, stopping at gaps
  // beyond 40 mm or a change of surface
  if (!ink || !y || kind == PRINT)
    return;
  const int above = paint[i - cols];
  const int gap = abs(above - ink);
  if (!above || gap <= 5 || gap > 40 || surface[i - cols] != kind)
    return;
  const float3 q = shift.xyz + (ray.xyz - dy.xyz) * (above * .001f);
  const int steps = (gap + 4) / 5;
  const uint other = bgr(image, i - cols);
  for (int j = 1; j < steps; ++j)
  {
    const float t = (float)j / steps;
    splat(nearest, cols, rows, point.xyz + (q - point.xyz) * t, z,
          scale, (t < .5f ? color : other) | flag);
  }
}

kernel void fill_objects(global const uchar* samples, global const ushort* depth,
                         global const uchar* candidates, global const int2* offsets,
                         int count, int cols, int rows, int left, int top,
                         global ushort* result)
{
  const int x = get_global_id(0) + left, y = get_global_id(1) + top;
  const int i = y * cols + x;
  const int out = get_global_id(1) * get_global_size(0) + get_global_id(0);
  // Code 2 is an object, 1 is background, 0 a missing measurement.
  // A closer real background always wins over a more distant object.
  int z = samples[i] == 2 ? depth[i] : 0;
  if (!samples[i] && candidates[i] == 2)
  {
    int best = INT_MAX, mm = 0;
    for (int j = 0; j < count; ++j)
    {
      const int2 d = offsets[j];
      const int distance2 = d.x * d.x + d.y * d.y;
      if (distance2 > best)
        break;
      const int u = x + d.x, v = y + d.y;
      if (u < 0 || v < 0 || u >= cols || v >= rows)
        continue;
      const int index = v * cols + u;
      if (samples[index] && (!mm || depth[index] < mm))
      {
        best = distance2;
        mm = depth[index];
        z = samples[index] == 2 ? mm : 0;
      }
    }
  }
  result[out] = z;
}
)CLC";
} // namespace OASIS::TRAIN
