/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#if defined(__x86_64__) && defined(__GNUC__)
#include <immintrin.h>
#include <opencv2/core.hpp>

namespace OASIS::TRAIN
{
// Expand eight BGR triples into positive integers. Overlap the two
// loads by eight bytes so the last group never reads past its row.
__attribute__((target("avx2"))) inline __m256i LoadBgr8(const cv::Vec3b* color)
{
  const auto shuffle = _mm256_setr_epi8(0, 1, 2, -1, 3, 4, 5, -1, 6, 7, 8, -1, 9, 10, 11, -1, 4, 5,
                                        6, -1, 7, 8, 9, -1, 10, 11, 12, -1, 13, 14, 15, -1);
  const auto* bytes = reinterpret_cast<const char*>(color);
  return _mm256_shuffle_epi8(_mm256_loadu2_m128i(reinterpret_cast<const __m128i*>(bytes + 8),
                                                 reinterpret_cast<const __m128i*>(bytes)),
                             shuffle);
}
} // namespace OASIS::TRAIN
#endif
