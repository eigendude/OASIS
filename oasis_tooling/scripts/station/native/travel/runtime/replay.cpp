// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
// Non-actuating harness. No ring mapping, external descriptors or ROS.
#include "pipeline.hpp"

#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>

namespace
{
using namespace station;
struct Replay
{
  Queue log{};
  Worker reader{log, -1, -1};
  travel::Pipeline analysis;
  explicit Replay(bool tracking) : analysis(tracking) {}
};
} // namespace

extern "C"
{
  Replay* begin_replay(int flow)
  {
    cv::setNumThreads(1);
    return new Replay(flow);
  }
  void end_replay(Replay* r)
  {
    delete r;
  }
  void cut_replay(Replay* r)
  {
    r->analysis.interrupt();
  }
  bool current_replay(Replay* r)
  {
    return r->analysis.current();
  }
  bool next_replay(Replay* r, Record* row)
  {
    return r->analysis.take(*row);
  }
  // The producer borrows a single aligned packed I420 archive record.
  // A supplied panel is for the synthetic LK fixture only.
  bool submit_replay(
      Replay* r, const Image* image, int mode, const Observation* fixture, Record* out)
  {
    if (fixture)
    {
      Record row{};
      row.e = image->e;
      row.o = *fixture;
      *out = row;
      return r->analysis.offer(*image, row);
    }
    auto& log = r->log;
    bool accepted = true;
    auto after = [&](const Image& im, const Record& record) noexcept
    { accepted = r->analysis.offer(im, record); };
    if (mode)
      r->reader.process(*image, ns(), nullptr, after);
    else
      r->reader.process(*image, ns(), nullptr);
    *out = log.rows[log.written % log.rows.size()];
    ++log.written;
    return accepted;
  }
  int64_t copied_replay(Replay* r)
  {
    return r->analysis.copied;
  }
  // Negative return denotes an exception or output overflow. No stale bytes.
  int finish_replay(Replay* r, int64_t handle, int64_t expires, int64_t now, char* out, size_t cap)
  {
    try
    {
      auto item = r->analysis.complete(handle, expires, now);
      if (!item)
        return 0;
      auto& m = *item;
      nlohmann::json row = {{"dx_px", m.dx_px},
                            {"dt_s", m.dt_s},
                            {"scatter_m", m.scatter_m},
                            {"velocity_mps", m.velocity_mps},
                            {"displacement_m", m.displacement_m},
                            {"features", m.features},
                            {"reverse", m.reverse},
                            {"attempted", m.attempted},
                            {"conditional_scale_matrix", m.scale_matrix},
                            {"axis", "contact+s"},
                            {"start_header_ns", m.from.header_ns},
                            {"end_header_ns", m.to.header_ns}};
      auto bytes = row.dump();
      if (bytes.size() <= cap && r->analysis.current())
      {
        std::memcpy(out, bytes.data(), bytes.size());
        return int(bytes.size());
      }
    }
    catch (...)
    {
    }
    r->analysis.interrupt();
    return -1;
  }
}

// Keep cadence on a native thread while an independently scheduled
// observer drains the single slot. All trace storage belongs to replay.
struct Trace
{
  Record record; // Exact detector output and original image clocks
  int64_t due, start, end, cpu, accepted; // Monotonic ns and slot outcome
};
extern "C" void drive_replay(Replay* r,
                             const Image* images,
                             size_t count,
                             int mode,
                             const Observation* fixtures,
                             Trace* trace,
                             int64_t period)
{
  const auto first = ns();
  for (size_t i = 0; i < count; ++i)
  {
    auto& t = trace[i];
    t.due = first + int64_t(i) * period;
    auto wait = t.due - ns();
    if (wait > 0)
      std::this_thread::sleep_for(std::chrono::nanoseconds(wait));
    t.start = ns();
    auto cpu = ns(CLOCK_THREAD_CPUTIME_ID);
    t.accepted = submit_replay(r, images + i, mode, fixtures ? fixtures + i : nullptr, &t.record);
    t.cpu = ns(CLOCK_THREAD_CPUTIME_ID) - cpu;
    t.end = ns();
  }
}
