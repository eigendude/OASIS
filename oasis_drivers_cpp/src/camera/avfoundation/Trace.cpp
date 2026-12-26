/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "camera/avfoundation/Trace.hpp"

#include <cstdlib>
#include <filesystem>

#include <unistd.h>

namespace OASIS::Camera
{
namespace
{
// Over 35 minutes at 30 Hz with a hard limit on output per activation
constexpr size_t limit = 131072;
void Write(FILE* f, char kind, std::initializer_list<int64_t> values)
{
  fputc(kind, f);
  for (auto v : values)
    fprintf(f, ",%lld", static_cast<long long>(v));
  fputc('\n', f);
}
} // namespace

Trace::~Trace()
{
  Drain();
  Close();
}

void Trace::Close()
{
  enabled = false;
  if (m_file && fclose(m_file))
    ++errors;
  m_file = nullptr;
}

std::string Trace::Poll(bool requested)
{
  Drain();
  if (requested == m_requested)
    return {};
  m_requested = requested;
  Close();
  if (!requested)
    return {};
  std::error_code error;
  auto directory = std::filesystem::temp_directory_path(error);
  std::string path = (directory / "oasis-camera-XXXXXX").string();
  int fd = error ? -1 : mkstemp(path.data());
  if (fd < 0 || !(m_file = fdopen(fd, "w")))
  {
    if (fd >= 0)
    {
      close(fd);
      unlink(path.c_str());
    }
    ++errors;
    return {};
  }
  m_rows = 0;
  enabled = true;
  return path;
}

void Trace::Drain()
{
  // Consume at most the ring capacity even if storage is slow
  for (size_t i = 0; i < 256; ++i)
  {
    const auto sample = samples.Pop();
    const auto worker = publications.Pop();
    if (!sample && !worker)
      break;
    if (!m_file)
      continue;
    if (sample && m_rows < limit)
    {
      const auto& s = *sample;
      Write(m_file, 'C',
            {s.sequence, s.generation, s.stamp,     s.value,  s.scale,   s.epoch,    s.flags,
             s.duration, s.converted,  s.arrival,   s.before, s.wall,    s.after,    s.entry,
             s.put,      s.end,        s.displaced, s.result, s.surface, s.exposure, s.iso});
      ++m_rows;
    }
    if (worker && m_rows < limit)
    {
      const auto& w = *worker;
      Write(m_file, 'W',
            {w.stamp,  w.take,      w.pixels, w.converted, w.released, w.meta,     w.metadataEnd,
             w.info,   w.infoEnd,   w.encode, w.submit,    w.sent,     w.complete, w.drained,
             w.packet, w.packetEnd, w.done,   w.pts,       w.bytes,    w.readers});
      ++m_rows;
    }
  }
  if (!m_file)
    return;
  if (m_rows < limit)
  {
    Write(m_file, 'S',
          {Tick(), queueNs.load(), thermal.load(), static_cast<int64_t>(samples.lost.load()),
           static_cast<int64_t>(publications.lost.load())});
    ++m_rows;
  }
  if (fflush(m_file) || ferror(m_file))
  {
    ++errors;
    Close();
  }
  else if (m_rows >= limit)
    Close();
}
} // namespace OASIS::Camera
