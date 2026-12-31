// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "mailbox.hpp"

namespace
{
constexpr int header = 256, plane = 640 * 480, imageSize = header + plane * 3 / 2;
struct Slot
{
  alignas(8) Byte packet[imageSize + 512];
  Tick version, expires;
};
struct Mail
{
  alignas(8) Tick version, pending;
  int next, staged, active;
  Slot slots[2];
};
static_assert(__atomic_always_lock_free(sizeof(Tick), nullptr));

Tick load(const Tick& v)
{
  return __atomic_load_n(&v, __ATOMIC_ACQUIRE);
}

// The standalone freestanding build cannot import libc memcpy
void copy(Byte* dst, const Byte* src, int bytes)
{
#if __STDC_HOSTED__
  __builtin_memcpy(dst, src, bytes);
#else
  int i = 0;
  for (; i + 16 <= bytes; i += 16)
    __builtin_memcpy(dst + i, src + i, 16);
  for (; i < bytes; ++i)
    dst[i] = src[i];
#endif
}
} // namespace

Tick station_mail_size()
{
  return sizeof(Mail);
}

void station_mail_init(void* storage)
{
  auto& m = *static_cast<Mail*>(storage);
  m.version = 1;
  m.pending = 0;
  m.next = 0;
  m.staged = m.active = -1;
}

void station_gap(void* storage)
{
  auto& m = *static_cast<Mail*>(storage);
  Tick current = load(m.version);
  if (current)
    __atomic_compare_exchange_n(&m.version, &current, current == __INT64_MAX__ ? 0 : current + 1,
                                false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

void station_retire(void* storage)
{
  __atomic_store_n(&static_cast<Mail*>(storage)->version, 0, __ATOMIC_RELEASE);
}

static int stage(bool tips,
                 void* storage,
                 const void* image,
                 const void* record,
                 int mode,
                 int first,
                 Tick expires)
{
  auto& m = *static_cast<Mail*>(storage);
  Tick version = load(m.version);
  if (!version || !image || !record || mode < 1 || mode > 3 || expires <= 0 || first < 0 ||
      first > 384 || m.staged >= 0 || load(m.pending))
  {
    station_gap(storage);
    return 0;
  }
  auto src = static_cast<const Byte*>(image);
  auto row = static_cast<const Byte*>(record);
  for (int i = 0; i < header; i += 8)
  {
    Tick a, b;
    __builtin_memcpy(&a, src + i, 8);
    __builtin_memcpy(&b, row + i, 8);
    if (a != b)
    {
      station_gap(storage);
      return 0;
    }
  }
  auto& s = m.slots[m.next];
  s.version = version;
  s.expires = expires;
  // The matching header is already in the record. Restore on take.
  copy(s.packet + imageSize, row, 512);
  auto y = s.packet + header;
  src += header;
  int count = 0;
  if (mode & 2)
  {
    // Held v3 print, including subpixel search margins. The worker must
    // check its projected support against this layout before binding.
    for (int j = 32; j < 170; ++j)
      copy(y + j * 640 + 160, src + j * 640 + 160, 320);
    // Yellow occupancy, both rail profiles and the 55-pixel sleeper
    // templates. No color data outside the classified band.
    copy(y + 170 * 640, src + 170 * 640, (448 - 170) * 640);
    for (int k = 0; k < 2; ++k)
    {
      const int start = plane + k * plane / 4 + 85 * 320;
      copy(y + start, src + start, 111 * 320);
    }
    count = 138 * 320 + 278 * 640 + 222 * 320;
    if (tips)
    {
      for (int j = 448; j < 460; ++j)
        copy(y + j * 640 + 512, src + j * 640 + 512, 128);
      count += 12 * 128;
    }
  }
  if ((mode & 1) && (!(mode & 2) || first < 170 || first + 96 > 448))
  {
    double u;
    __builtin_memcpy(&u, row + header, 8);
    if (u >= 76 && u <= 590)
    {
      for (int j = first; j < first + 96; ++j)
      {
        const int left = int(u) - 74;
        const int right = left + 96;
        auto span = [&](int start, int end)
        {
          if (start < end)
          {
            int off = j * 640 + start;
            copy(y + off, src + off, end - start);
            count += end - start;
          }
        };
        if (!(mode & 2) || j < 32 || (j >= 448 && (!tips || j >= 460)))
          span(left, right);
        else if (j < 170)
        {
          span(left, right < 160 ? right : 160);
          span(left > 480 ? left : 480, right);
        }
        else if (j >= 448)
          span(left, right < 512 ? right : 512);
      }
    }
  }
  m.staged = m.next;
  return count + 512;
}

int station_stage(
    void* storage, const void* image, const void* record, int mode, int first, Tick expires)
{
  return stage(false, storage, image, record, mode, first, expires);
}

int station_stage_tips(
    void* storage, const void* image, const void* record, int first, Tick expires)
{
  return stage(true, storage, image, record, 3, first, expires);
}

bool station_publish(void* storage)
{
  auto& m = *static_cast<Mail*>(storage);
  const int index = m.staged;
  m.staged = -1;
  if (index < 0 || m.slots[index].version != load(m.version))
    return false;
  m.next = index ^ 1;
  __atomic_store_n(&m.pending, index + 1, __ATOMIC_RELEASE);
  return true;
}

const Byte* station_take(void* storage)
{
  auto& m = *static_cast<Mail*>(storage);
  const int index = int(load(m.pending)) - 1;
  if (m.active >= 0 || index < 0)
    return nullptr;
  m.active = index;
  __atomic_store_n(&m.pending, 0, __ATOMIC_RELEASE);
  auto* packet = m.slots[index].packet;
  copy(packet, packet + imageSize, header);
  return packet;
}

bool station_current(void* storage, Tick now)
{
  auto& m = *static_cast<Mail*>(storage);
  if (m.active < 0 || now <= 0)
    return false;
  auto& s = m.slots[m.active];
  return now < s.expires && s.version == load(m.version);
}

void station_release(void* storage)
{
  static_cast<Mail*>(storage)->active = -1;
}
