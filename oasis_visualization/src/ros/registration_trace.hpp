/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#pragma once

#include "train/references.hpp"
#include "train/registration.hpp"

#include <algorithm>
#include <iomanip>
#include <locale>
#include <sstream>

#include <apriltag_msgs/msg/april_tag_detection_array.hpp>
#include <rclcpp/message_info.hpp>
#include <std_msgs/msg/string.hpp>

namespace OASIS::TRAIN
{
// One callback, even for malformed headers and unsuccessful fits. Use
// integer nanoseconds throughout so separate source and receipt taps can
// join by exact exposure and distinguish a missing callback from a rejection.
class RegistrationTrace
{
  using Tags = apriltag_msgs::msg::AprilTagDetectionArray;

  struct Detection
  {
    std::optional<size_t> slot; // Survey index, if known
    std::string_view reason; // Pre-fit exclusion, or empty for candidates
  };

public:
  RegistrationTrace(const Tags& msg, int64_t entry, int64_t last, int64_t anchor)
    : m_msg(msg), callback(entry), previous(last), fix(anchor)
  {
  }

  Corners Select(const Scene& scene)
  {
    Corners corners(scene.prints.size());
    const References refs(scene, m_msg.detections);
    for (const auto& d : m_msg.detections)
    {
      const auto slot = scene.Find(d.family, d.id);
      auto& tag = m_tags.emplace_back();
      tag.slot = slot;
      if (!slot)
        tag.reason = "unknown";
      else if (refs.Duplicate(*slot))
      {
        tag.reason = "duplicate";
        duplicate |= scene.prints[*slot].reference;
      }
      else if (!scene.prints[*slot].reference)
        tag.reason = "nonreference";
      else if (refs.Screen(d))
      {
        tag.reason = "screen";
        screen = true;
      }
      else if (d.hamming < 0 || d.hamming > 2)
        tag.reason = "hamming";
      else
      {
        auto& quad = corners[*slot].emplace();
        for (size_t i = 0; i < 4; ++i)
          quad[i] = {d.corners[i].x - .5, d.corners[i].y - .5};
      }
    }
    return corners;
  }

  std_msgs::msg::String Message(const rclcpp::MessageInfo& info,
                                uint64_t sequence,
                                uint64_t publications,
                                int64_t finished) const
  {
    const auto& rmw = info.get_rmw_message_info();
    // Intra-process callbacks have no DDS envelope. The middleware may
    // leave delivery fields unspecified, even when they appear nonzero.
    const bool local = rmw.from_intra_process;
    const auto& header = m_msg.header;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::boolalpha << std::setprecision(17) << "{\"v\":1,\"callback\":" << sequence
        << ",\"publications\":" << publications << ",\"stamp_ns\":" << Stamp()
        << ",\"sec\":" << header.stamp.sec << ",\"nanosec\":" << header.stamp.nanosec
        << ",\"frame\":";
    Quote(out, header.frame_id);
    out << ",\"valid_stamp\":" << ValidStamp() << ",\"previous_ns\":" << previous
        << ",\"fix_ns\":" << fix << ",\"intra\":" << local
        << ",\"source_ns\":" << (local ? 0 : rmw.source_timestamp)
        << ",\"receive_ns\":" << (local ? 0 : rmw.received_timestamp)
        << ",\"writer_sequence\":" << (local ? 0 : rmw.publication_sequence_number)
        << ",\"callback_ns\":" << callback << ",\"finished_ns\":" << finished << ",\"outcome\":\""
        << outcome << "\",\"predicted\":" << predicted << ",\"tags\":[";
    for (size_t i = 0; i < m_msg.detections.size(); ++i)
    {
      if (i)
        out << ',';
      const auto& d = m_msg.detections[i];
      out << "{\"family\":";
      Quote(out, d.family);
      out << ",\"id\":" << d.id << ",\"hamming\":" << d.hamming << ",\"uv\":[";
      for (size_t j = 0; j < 4; ++j)
      {
        if (j)
          out << ',';
        Number(out, d.corners[j].x);
        out << ',';
        Number(out, d.corners[j].y);
      }
      out << ']';
      if (i < m_tags.size())
      {
        const auto& tag = m_tags[i];
        auto reason = tag.reason;
        if (tag.slot)
        {
          out << ",\"slot\":" << *tag.slot;
          if (reason.empty() && fit.stage == "solver")
          {
            auto pos = std::find(fit.slots.begin(), fit.slots.end(), *tag.slot);
            if (pos == fit.slots.end())
              reason = "outside_grid";
            else
            {
              const size_t n = pos - fit.slots.begin();
              out << ",\"input\":" << n;
              if (report && n < report->peak.size())
                reason = report->peak[n] <= fit.gate ? "inlier" : "outlier";
              else
                reason = "rejected";
            }
          }
        }
        out << ",\"status\":\"" << (reason.empty() ? "skipped" : reason) << '"';
      }
      out << '}';
    }
    out << "],\"accepted\":[";
    for (size_t i = 0; i < accepted.size(); ++i)
    {
      if (i)
        out << ',';
      out << accepted[i];
    }
    out << "],\"support_ns\":" << support << ",\"mount_state\":" << state << ",\"gate_px\":";
    Number(out, fit.gate);
    out << ",\"prior_px\":";
    Errors(out, fit.prior);
    if (report)
      Solver(out, *report);
    out << '}';
    std_msgs::msg::String message;
    message.data = out.str();
    return message;
  }

  int64_t Stamp() const
  {
    const auto& t = m_msg.header.stamp;
    return int64_t(t.sec) * 1000000000 + t.nanosec;
  }
  bool ValidStamp() const { return m_msg.header.stamp.nanosec < 1000000000 && Stamp() > 0; }

  std::vector<size_t> accepted; // Input indices after the stationary gate
  int64_t support = 0; // Last independent exposure after this callback
  int state = 0; // LOCALIZATION::Registration
  HallwayFit fit; // Exposure-local mapping and prior diagnostics
  const LOCALIZATION::TagReport* report = nullptr; // Current solver only
  std::string_view outcome = "input"; // Terminal gate or publication outcome
  bool screen = false; // A candidate overlaps a detected display
  bool duplicate = false; // Repeated eligible survey slot in this batch
  bool predicted = false; // A separate prediction was successfully sent

private:
  static void Quote(std::ostream& out, std::string_view s)
  {
    out << '"';
    for (unsigned char c : s)
    {
      if (c == '"' || c == '\\')
        out << '\\' << c;
      else if (c < 32)
        out << "\\u00" << std::hex << std::setfill('0') << std::setw(2) << int(c) << std::dec;
      else
        out << c;
    }
    out << '"';
  }

  static void Number(std::ostream& out, double x)
  {
    if (std::isfinite(x))
      out << x;
    else
      out << "null";
  }

  static void Errors(std::ostream& out, const std::vector<std::array<double, 4>>& rows)
  {
    out << '[';
    for (size_t i = 0; i < rows.size(); ++i)
    {
      if (i)
        out << ',';
      out << '[';
      for (size_t j = 0; j < 4; ++j)
      {
        if (j)
          out << ',';
        Number(out, rows[i][j]);
      }
      out << ']';
    }
    out << ']';
  }

  static void Solver(std::ostream& out, const LOCALIZATION::TagReport& r)
  {
    out << std::setprecision(8) << ",\"solver\":\"" << r.result
        << "\",\"invalid_input\":" << r.invalid << ",\"ambiguous\":" << r.ambiguous
        << ",\"separation2\":";
    Number(out, r.separation);
    out << ",\"fit_px\":";
    Errors(out, r.corners);
    out << ",\"modes\":[";
    for (size_t i = 0; i < r.modes.size(); ++i)
    {
      if (i)
        out << ',';
      out << r.modes[i].size();
    }
    out << "],\"omitted_px\":[";
    for (size_t i = 0; i < r.omitted.size(); ++i)
    {
      if (i)
        out << ',';
      Number(out, r.omitted[i]);
    }
    out << "],\"trials\":[";
    for (size_t i = 0; i < r.trials.size(); ++i)
    {
      if (i)
        out << ',';
      const auto& trial = r.trials[i];
      out << "{\"method\":\"" << trial.method << "\",\"a\":" << trial.first
          << ",\"b\":" << trial.second << ",\"result\":\"" << trial.result << "\",\"rcond\":";
      Number(out, trial.reciprocal);
      out << ",\"peak_px\":";
      Number(out, trial.peak);
      out << ",\"score\":";
      Number(out, trial.score);
      if (trial.result != "fit" || r.result != "accepted")
      {
        out << ",\"errors_px\":";
        Errors(out, trial.errors);
      }
      out << '}';
    }
    out << ']';
  }

  const Tags& m_msg;
  std::vector<Detection> m_tags;
  int64_t callback, previous, fix;
};
} // namespace OASIS::TRAIN
