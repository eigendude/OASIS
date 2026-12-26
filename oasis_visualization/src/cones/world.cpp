/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "world.hpp"

#include <algorithm>
#include <cmath>
#include <set>

namespace OASIS::CONES
{
using WORLD::State;
namespace
{
size_t EyeIndex(const std::string& id)
{
  return std::find(EYES.begin(), EYES.end(), id) - EYES.begin();
}
// Match measured image motion against that predicted solely by a
// registration change. Stable pixels with a common pose jump are not
// independent moved objects. A true camera move also moves the pixels.
bool Shift(const Frame& before, const Frame& after)
{
  const auto& s = after.source;
  size_t valid = 0, stationary = 0;
  for (const auto& v : before.observations)
  {
    if (v.score < 4)
      continue;
    const auto anchor = Intersection({v});
    if (!anchor)
      continue;
    const auto expected = Project(s, *anchor);
    if (!expected)
      continue;
    ++valid;
    // At least one lateral localization scale of predicted movement
    const double motion = cv::norm(*expected - v.base);
    if (motion > 1.5 &&
        std::any_of(after.observations.begin(), after.observations.end(), [&](const auto& w)
                    { return w.score >= 4 && cv::norm(w.base - v.base) < std::min(2., motion); }))
      ++stationary;
  }
  return stationary >= 3 && stationary * 2 >= valid;
}
bool Visible(const Frame& f, const Landmark& l, size_t e)
{
  // Only historically resolved eyes can exclude a location. Veto
  // darkness and channel-starved illumination. BGR values are proxies.
  if (!l.previous[e] || !l.history.hits[e] || *std::min_element(f.mean.val, f.mean.val + 3) < 20)
    return false;
  const auto p = Project(f.source, l.fix.position);
  const auto tip = Project(f.source, l.fix.position + cv::Vec3d(0, 0, HEIGHT));
  if (!p || !tip)
    return false;
  const auto h = cv::norm(*tip - *p);
  if (h < 9 || h > 80 || p->x < h || p->x >= 1920 - h || p->y < h || p->y >= 1080)
    return false;
  // When an overlapping peak could occlude the expected footprint,
  // absence cannot establish removal. Do not use unrelated weak clutter.
  return std::none_of(f.observations.begin(), f.observations.end(),
                      [&](const auto& o)
                      {
                        return cv::norm(o.base - *p) < .45 * std::max(o.height, h) ||
                               cv::norm(o.base - l.previous[e]->base) < .4 * o.height;
                      });
}
} // namespace

bool World::Push(Frame f, int64_t now)
{
  const auto& s = f.source;
  const auto e = EyeIndex(s.camera);
  if (e >= EYES.size() || !s.independent || !Valid(s) || s.ns > now || now - s.ns > 500000000 ||
      !cv::checkRange(f.mean, true, nullptr, 0, 256) || f.observations.size() > 48)
    return false;
  if (clock && now < clock)
  {
    // A ROS time reset starts a new evidence epoch, never reusing IDs
    frames = {};
    sources = {};
    landmarks.clear();
    solution = {};
    shifted = {};
    occupied = {};
    disrupted = {};
    clock = 0;
    processed = {};
  }
  if (frames[e] && frames[e]->source.ns >= s.ns)
    return false;
  for (const auto& v : f.observations)
    if (v.source.ns != s.ns || v.source.camera != s.camera || v.source.frame != s.frame ||
        v.source.k != s.k || cv::norm(v.source.pose.matrix - s.pose.matrix) > 1e-8 ||
        v.source.covariance != s.covariance || !std::isfinite(v.score) ||
        !cv::checkRange(v.noise) || !Intersection({v}))
      return false;
  // The first frame after a restart must also match saved image anchors.
  if (!frames[e] && std::any_of(landmarks.begin(), landmarks.end(), [&](const auto& l)
                                { return l.previous[e] && l.previous[e]->source.k != s.k; }))
    landmarks.clear();
  if (frames[e])
  {
    const auto& prev = frames[e]->source;
    if (prev.k != s.k)
    {
      // A new pixel grid invalidates image anchors, even at stable T0.
      sources = {};
      landmarks.clear();
      frames = {};
      processed = {};
      shifted = {};
      occupied = {};
      disrupted = {};
    }
    else if (prev.generation != s.generation || prev.revision != s.revision)
      f.source.unsettled = true;
  }
  shifted[e] = frames[e] && Shift(*frames[e], f);
  // Simultaneous disappearance of a third of an eye's established
  // detections suggests handling, glare or blocked sight lines. Suspend
  // negative votes for up to twenty seconds while retaining positive hits.
  size_t expected = 0, missing = 0;
  for (const auto& l : landmarks)
  {
    if (l.history.votes < 2 || l.history.state == State::Removed || !l.previous[e])
      continue;
    ++expected;
    missing += std::none_of(f.observations.begin(), f.observations.end(), [&](const auto& v)
                            { return cv::norm(v.base - l.previous[e]->base) < .45 * v.height; });
  }
  if (missing >= 2 && missing * 3 >= expected)
  {
    if (!disrupted[e])
      disrupted[e] = s.ns;
  }
  else
    disrupted[e] = 0;
  // A location can gain a new ID after handling without being a new
  // object. Remember the raw image occupancy even while links disagree.
  auto& peaks = occupied[e];
  if (f.source.unsettled)
    peaks.clear();
  if (peaks.empty() || s.ns - peaks.back().ns >= 400000000)
  {
    auto& sample = peaks.emplace_back();
    sample.ns = s.ns;
    for (const auto& v : f.observations)
      if (v.score >= 4)
        sample.points.push_back(v.base);
    while (!peaks.empty() && s.ns - peaks.front().ns > 45000000000LL)
      peaks.pop_front();
  }
  sources.Update(s.camera, s.ns, f.observations);
  frames[e] = std::move(f);
  dirty = true;
  return true;
}

void World::Restore(Fix f, int64_t first, int64_t last)
{
  if (!f.id || first <= 0 || first > last || f.views.empty() || !cv::checkRange(f.position) ||
      !cv::checkRange(f.covariance))
    return;
  Landmark l;
  for (auto& v : f.views)
  {
    size_t i = EyeIndex(v.source.camera);
    if (i >= 3 || v.source.ns > last || !Valid(v.source))
      return;
    l.previous[i] = v;
    l.history.support[i] = v.source.ns;
  }
  next = std::max(next, f.id + 1);
  l.fix = std::move(f);
  l.history.first = first;
  l.history.last = last;
  l.history.unknown = l.history.restored = true;
  l.history.Set(State::Uncertain, last);
  landmarks.push_back(std::move(l));
}
void World::Advance(int64_t now, const NeuralModel& net, const Correspondence* head)
{
  if (now < clock)
  {
    sources = {};
    frames = {};
    solution = {};
    landmarks.clear();
    shifted = {};
    occupied = {};
    disrupted = {};
    dirty = false;
    processed = {};
  }
  clock = now;
  std::erase_if(landmarks, [&](const auto& l) { return l.history.Expired(now); });
  if (!dirty)
  {
    for (auto& l : landmarks)
      l.history.Update(now, false, false, false);
    return;
  }
  dirty = false;
  rays = sources.Confirmed(now);
  std::vector<cv::Vec3d> prior;
  for (auto& l : landmarks)
    if (l.history.votes >= 2 && l.history.state != State::Removed)
      prior.push_back(l.fix.position);
  // Associate prior image footprints before scoring, without fixing
  // any cross-view partition. Break ties only on a unique close anchor.
  anchors.assign(rays.size(), 0);
  for (size_t k = 0; k < rays.size(); ++k)
  {
    const auto& v = rays[k];
    const size_t e = EyeIndex(v.source.camera);
    double best = .32 * v.height;
    for (size_t j = 0; j < landmarks.size(); ++j)
    {
      const auto& l = landmarks[j];
      if (l.history.state == State::Removed || !l.previous[e] || l.history.votes < 2)
        continue;
      auto& old = *l.previous[e];
      double distance = cv::norm(v.base - old.base);
      // A mount change makes pixel continuity alone unreliable
      if (auto p = Project(v.source, l.fix.position);
          p && cv::norm(*p - old.base) > v.height && !shifted[e])
        distance = cv::norm(v.base - *p);
      if (distance < best)
      {
        best = distance;
        anchors[k] = j + 1;
      }
    }
  }
  solution = Associate(rays, net, head, prior, anchors);
  Track(now);
}

void World::Track(int64_t now)
{
  const auto& chosen = solution.selected.choices;
  const auto count = chosen.size();
  std::vector<WORLD::Offer> offers;
  // Compare image anchors as well as T0 positions. A single grazing
  // ray has poor range, so prioritize continuity of the measured pixel.
  for (size_t i = 0; i < count; ++i)
  {
    const auto& h = solution.candidates[chosen[i].index];
    for (size_t j = 0; j < landmarks.size(); ++j)
    {
      const auto& l = landmarks[j];
      if (l.history.state == State::Removed)
        continue;
      // Jointly reconsider conflicting anchors when new views arrive
      if (std::none_of(h.rays.begin(), h.rays.end(), [&](auto r) { return anchors[r] == j + 1; }) &&
          std::any_of(h.rays.begin(), h.rays.end(), [&](auto r) { return anchors[r] != 0; }))
        continue;
      double distance = cv::norm(h.position - l.fix.position);
      size_t overlap = 0;
      double residual = 0;
      for (auto index : h.rays)
      {
        const auto& v = rays[index];
        size_t e = EyeIndex(v.source.camera);
        auto q = Project(v.source, l.fix.position);
        if (!q)
          continue;
        double d = cv::norm(*q - v.base);
        if (l.previous[e])
        {
          // Preserve correlated pose uncertainty across time. Discount
          // a registration jump only with matching pixel evidence.
          auto old = cv::norm(l.previous[e]->base - v.base);
          if (old < .35 * v.height && (d < v.height || shifted[e]))
          {
            d = std::min(d, old);
            ++overlap;
          }
        }
        residual += std::min(1., d / v.height);
      }
      residual /= h.rays.size();
      // One footprint radius in the image or one height in T0.
      if (overlap || distance < .6 * HEIGHT || residual < .24)
        offers.push_back(
            {{i, count + j}, 1. + overlap - residual - .4 * std::min(1., distance / HEIGHT)});
    }
  }
  std::vector<size_t> owners(count, landmarks.size());
  const auto links = WORLD::Pack(offers, 3000);
  for (const auto& c : links.choices)
  {
    const auto& ids = offers[c.index].resources;
    owners[ids[0]] = ids[1] - count;
  }
  const auto existing = landmarks.size();
  std::set<size_t> seen;

  for (size_t i = 0; i < count; ++i)
  {
    const auto& pick = chosen[i];
    const auto& h = solution.candidates[pick.index];
    std::vector<Observation> views;
    for (auto k : h.rays)
      views.push_back(rays[k]);
    auto fix = Locate(views);
    if (!fix)
      continue;
    size_t j = owners[i];
    if (j == existing)
    {
      if (std::any_of(h.rays.begin(), h.rays.end(), [&](size_t r) { return anchors[r] != 0; }))
        continue;
      // A repartition of entirely reused rays is not a birth
      if (std::none_of(views.begin(), views.end(),
                       [&](const auto& v)
                       {
                         return frames[EyeIndex(v.source.camera)]->source.ns == v.source.ns &&
                                v.source.ns > processed[EyeIndex(v.source.camera)];
                       }))
        continue;
      j = landmarks.size();
      landmarks.emplace_back().fix.id = next++;
    }
    auto& l = landmarks[j];
    auto& a = l.history;
    bool hit = false, jump = false;
    for (auto& v : views)
    {
      auto e = EyeIndex(v.source.camera);
      if (v.source.ns > processed[e] && a.Hit(e, v.source.ns))
      {
        hit = true;
        jump |= shifted[e];
        // An observation belongs to at most one remembered footprint
        for (size_t b = 0; b < landmarks.size(); ++b)
        {
          auto& p = landmarks[b].previous[e];
          if (b != j && p && cv::norm(p->base - v.base) < .32 * v.height)
            p.reset();
        }
        l.previous[e] = v;
      }
    }
    if (!hit)
      continue;
    seen.insert(j);
    l.absent = {};
    l.departureUsed = false;
    fix->id = l.fix.id;
    l.match = h.match;
    l.margin = pick.margin;
    l.upper = pick.upper;
    l.competitors = 0;
    l.alternatives.clear();
    for (size_t k = 0; k < solution.candidates.size(); ++k)
    {
      const auto& other = solution.candidates[k];
      if (k == pick.index ||
          !std::any_of(other.rays.begin(), other.rays.end(), [&](auto r)
                       { return std::find(h.rays.begin(), h.rays.end(), r) != h.rays.end(); }))
        continue;
      ++l.competitors;
      if (std::find(pick.alternative.begin(), pick.alternative.end(), k) != pick.alternative.end())
        l.alternatives.push_back(other.position);
    }
    // A fifth of one saved association is a diagnostic tie, not a
    // calibrated probability. Never suppress ambiguity on budget expiry.
    bool ambiguous = solution.truncated || pick.margin < .2 || links.gap > 0;
    fix->competition = ambiguous       ? Competition::NearTie
                       : l.competitors ? Competition::Multiple
                                       : Competition::None;

    // Select a recent measured medoid. Preserve its entire covariance
    // and source provenance. Repeated calibrations cannot shrink it.
    if (!a.votes ||
        (!jump && (!ambiguous || a.votes < 2 || l.fix.views.size() <= fix->views.size())))
    {
      l.recent.push_back(std::move(*fix));
      if (l.recent.size() > 12)
        l.recent.erase(l.recent.begin());
      // Span roughly one second at five updates per second
      std::erase_if(l.recent,
                    [&](const auto& f) { return now - f.views.front().source.ns > 1200000000; });
      if (l.recent.empty())
        continue;
      auto cost = [&](const auto& p)
      {
        double sum = 0;
        for (const auto& q : l.recent)
          sum += cv::norm(p.position - q.position);
        // Prefer parallax to an isolated mono range by half a height
        return sum / l.recent.size() + (p.views.size() == 1 ? .5 * HEIGHT : 0.);
      };
      l.fix = *std::min_element(l.recent.rbegin(), l.recent.rend(),
                                [&](const Fix& a, const Fix& b) { return cost(a) < cost(b); });
    }
    a.Update(now, true, false, ambiguous);
  }
  // After a gap the accepted image assignment may recover a location
  // whose old track lost part of its support. Reconcile unique matches
  // before testing for births or moves. Never merge two current groups.
  std::set<size_t> retired;
  for (auto i : seen)
  {
    auto& current = landmarks[i];
    if (current.history.votes < 2)
      continue;
    std::vector<size_t> same;
    for (size_t j = 0; j < landmarks.size(); ++j)
    {
      const auto& old = landmarks[j];
      if (seen.contains(j) || retired.contains(j) || old.history.votes < 2 ||
          old.history.state == State::Removed || now - old.history.last < 1200000000)
        continue;
      unsigned matches = 0, conflicts = 0;
      for (const auto& a : old.fix.views)
        for (const auto& b : current.fix.views)
          if (a.source.camera == b.source.camera)
          {
            // Two lateral pixel scales, capped below half the diameter
            const double d = cv::norm(a.base - b.base);
            if (d < std::min(3., .26 * a.height))
              ++matches;
            else if (d > .55 * a.height)
              ++conflicts;
          }
      if (matches && !conflicts)
        same.push_back(j);
    }
    if (same.size() != 1)
      continue;
    auto& old = landmarks[same.front()];
    if (old.history.first < current.history.first)
    {
      current.fix.id = old.fix.id;
      for (auto& f : current.recent)
        f.id = current.fix.id;
      current.history.first = old.history.first;
    }
    current.history.unknown = true;
    retired.insert(same.front());
  }
  std::vector<size_t> lost, additions;
  for (size_t j = 0; j < landmarks.size(); ++j)
  {
    auto& l = landmarks[j];
    auto& a = l.history;
    if (retired.contains(j))
      continue;
    if (a.state == State::Confirmed && l.fix.views.size() >= 2 && now - a.first < 5000000000LL &&
        l.margin >= .2 && !l.relocationChecked)
      additions.push_back(j);
    bool miss = false;
    for (size_t e = 0; e < frames.size(); ++e)
    {
      const auto& f = frames[e];
      if (!f || now - f->source.ns > 500000000)
      {
        a.visible[e] = false;
        continue;
      }
      if (f->source.ns <= a.checked[e])
        continue;
      a.checked[e] = f->source.ns;
      a.visible[e] =
          a.support[e] == f->source.ns ||
          (!f->source.unsettled && !shifted[e] &&
           (!disrupted[e] || f->source.ns - disrupted[e] > 20000000000LL) && Visible(*f, l, e));
      if (a.checked[e] > a.last)
      {
        l.absent[e] = a.visible[e] ? a.checked[e] : 0;
        miss |= a.visible[e];
      }
    }
    if (seen.contains(j))
      continue;
    // Count once per fresh epoch. Two eyes must independently see
    // empty space. A lone observer needs a longer clear interval.
    const auto negatives = std::count_if(l.absent.begin(), l.absent.end(),
                                         [&](int64_t t) { return t > 0 && now - t <= 1200000000; });
    // A multi-camera sighting must persist for the source window.
    // A new view cannot clear the scene on one anomalous registration.
    const bool clear = (negatives >= 2 && now - a.last > 2400000000LL) ||
                       (negatives == 1 && now - a.last > 20000000000LL);
    a.Update(now, false, miss && clear, false);
    if (!l.departureUsed && a.votes >= 2 && negatives >= 2 && now - a.last > 600000000 &&
        now - a.last < 30000000000LL)
      lost.push_back(j);
  }
  // Pair an isolated disappearance with one new location. Keep separate
  // IDs because replacement by an identical object is indistinguishable.
  if (additions.size() == 1 && lost.size() == 1)
  {
    auto& to = landmarks[additions.front()];
    auto& from = landmarks[lost.front()];
    // A new position requires displacement in at least two image
    // grids. A single grazing range or common pose update is inadequate.
    unsigned displaced = 0;
    for (const auto& v : to.fix.views)
    {
      const size_t e = EyeIndex(v.source.camera);
      // Require new pixels in previously observed free space. Reject a
      // relabelled neighbour or a reacquisition, including a stable
      // footprint temporarily occluded along with the moving object.
      unsigned clear = 0, present = 0;
      for (const auto& sample : occupied[e])
      {
        if (sample.ns >= to.history.first - 2000000000LL)
          break;
        if (std::any_of(sample.points.begin(), sample.points.end(),
                        [&](const auto& p) { return cv::norm(p - v.base) < .32 * v.height; }))
          ++present;
        else
          ++clear;
      }
      if (clear >= 3 && present < 2 && !shifted[e] && frames[e] && !frames[e]->source.unsettled &&
          from.previous[e] && cv::norm(v.base - from.previous[e]->base) > .4 * v.height)
        ++displaced;
    }
    if (displaced >= 2 && to.history.first > from.history.last &&
        cv::norm(to.fix.position - from.fix.position) > HEIGHT / 2)
    {
      // Consume this disappearance at most once.
      from.departureUsed = true;
      to.relocationChecked = true;
      to.history.unknown = from.history.unknown = true;
      to.history.Set(State::Relocated, now);
      to.alternatives.push_back(from.fix.position);
    }
  }
  for (auto it = retired.rbegin(); it != retired.rend(); ++it)
    landmarks.erase(landmarks.begin() + *it);
  for (size_t e = 0; e < frames.size(); ++e)
    if (frames[e])
      processed[e] = frames[e]->source.ns;
}
} // namespace OASIS::CONES
