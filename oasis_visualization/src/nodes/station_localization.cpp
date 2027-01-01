/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "ros/camera_history.hpp"
#include "ros/station_result.hpp"
#include "train/station_diagnosis.hpp"
#include "train/station_queue.hpp"
#include "train/station_shadow.hpp"

#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <semaphore>
#include <sstream>
#include <thread>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

namespace
{
using namespace OASIS;
using namespace std::chrono;
using Json = nlohmann::json;
using Text = std_msgs::msg::String;
using Camera = ROOM::State;

int64_t Tick()
{
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

std::string Writer(const rclcpp::MessageInfo& info)
{
  std::ostringstream s;
  s << std::hex << std::setfill('0');
  for (auto v : info.get_rmw_message_info().publisher_gid.data)
    s << std::setw(2) << int(v);
  return s.str();
}

// One receiver and one serialized owner. Optional output runs outside
// the executor. No reply to Station and no video or scene subscription.
class StationLocalization final : public rclcpp::Node
{
public:
  StationLocalization() : Node("station_localization")
  {
    const auto path = declare_parameter<std::string>("binding", "");
    const auto audit = declare_parameter<bool>("audit", false);
    const TRAIN::Scene scene(TRAIN::SurveyPath());
    m_checks.survey = scene.trackRevision;
    auto& lens = m_checks.lens.emplace();
    std::copy_n(scene.stationK.val, 9, lens.begin());
    std::copy_n(scene.stationD.ptr<double>(), 5, lens.begin() + 9);
    if (!path.empty())
    {
      auto j = Json::parse(std::ifstream(path));
      auto& b = m_binding;
      b.session = j.at("session");
      b.camera = {j.at("generation"), j.at("calibration"), j.at("writer")};
      b.clock = j.at("clock");
      b.detector = j.at("detector");
      b.videoWriter = j.at("video_writer");
      b.lens = j.at("lens");
      b.crop = j.at("crop");
      b.pixels = j.at("pixels");
      b.survey = j.at("survey");
      b.map = j.at("map");
      b.room = j.at("room");
      b.mount = j.at("mount");
      b.stock = j.at("stock");
      b.model = j.at("model");
      b.origin = j.at("origin");
      m_resultWriter = j.at("result_writer");
      if (m_resultWriter.empty() || m_resultWriter == b.camera.publisher)
        throw std::invalid_argument("Independent MP writer required");

      if (b.survey != scene.trackRevision || b.model.empty() || b.origin.empty())
        throw std::invalid_argument("Unqualified Station geometry");
      m_checks.mount = b.mount;
      m_tracker.emplace(b, TRAIN::OpticalHistory(scene.Length(), {}, {}, true, true));
    }

    const auto qos = rclcpp::SensorDataQoS().keep_last(32);
    m_output = create_publisher<Text>("/oasis/station/exposure_evidence", qos);
    m_contacts = create_subscription<Text>(
        "/station/optical/contact", qos,
        [this](const Text& text, const rclcpp::MessageInfo& info)
        {
          const auto rx = Tick(), wall = now().nanoseconds();
          try
          {
            Contact(TRAIN::ReadStationRecord(text.data, Writer(info), wall, m_binding), rx, wall);
          }
          catch (const std::exception&)
          {
            Emit({{"kind", "invalid"}, {"rx", rx}});
          }
        });
    m_evidence = create_subscription<Text>("/oasis/station/mount_evidence", qos,
                                           [this](const Text& msg, const rclcpp::MessageInfo& info)
                                           { Evidence(msg.data, Writer(info)); });
    m_poses =
        create_subscription<Camera>("/oasis/world/cameras", qos,
                                    [this](const Camera& camera, const rclcpp::MessageInfo& info)
                                    {
                                      if (camera.camera == "station")
                                        Pose(camera, Tick(), Writer(info));
                                    });
    if (m_tracker)
      m_results = create_subscription<ROOM::StationResult>(
          "/oasis/station/search_result", qos,
          [this](const ROOM::StationResult& packet, const rclcpp::MessageInfo& info)
          {
            if (m_tracker && Writer(info) == m_resultWriter)
              Refine(packet);
          });
    m_timer = create_wall_timer(
        5ms,
        [this]
        {
          if (m_tracker)
          {
            const auto version = m_tracker->Version();
            const auto change = m_tracker->Advance(Tick());
            if (version != change.version)
              Emit({{"kind", change.reason}, {"version", change.version}, {"ns", change.exposure}});
          }
        });
    m_worker = std::jthread(
        [this, audit](std::stop_token stop)
        {
          while (!stop.stop_requested())
          {
            if (!m_ready.try_acquire_for(100ms))
              continue;
            if (auto event = m_events.Take())
            {
              auto data = *event;
              data["sink"] = Tick();
              Text output;
              output.data = data.dump();
              if (audit)
                std::cout << output.data << std::endl;
              if (m_output->get_subscription_count())
                m_output->publish(output);
            }
          }
        });
  }

private:
  struct Exposure
  {
    std::string digest;
    int64_t rx{};
    bool conflict{};
    std::optional<TRAIN::StationFrame> key;
    std::optional<Camera> camera;
    int64_t poseRx{};
    std::optional<TRAIN::StationImage> pending;
    std::string resultDigest;
    std::optional<TRAIN::StationDetail> detail;
    std::string evidenceWriter, roomWriter;
    bool disagreement{};
  };
  void Emit(Json data)
  {
    data["drops"] = m_events.Dropped();
    data["version_id"] = 1;
    if (m_events.Offer(std::make_shared<const Json>(std::move(data))))
      m_ready.release();
  }

  Exposure* Find(int64_t t)
  {
    // Same bounded exposure horizon as the tracker. Allow room state
    // and native packets to arrive in either order.
    m_latest = std::max(m_latest, t);
    while (!m_rows.empty() && m_latest - m_rows.begin()->first > 3000000000LL)
      m_rows.erase(m_rows.begin());
    if (t <= 0 || m_latest - t > 3000000000LL || (m_rows.size() >= 512 && !m_rows.contains(t)))
      return nullptr;
    return &m_rows[t];
  }

  void Contact(const TRAIN::StationRecord& p, int64_t rx, int64_t wall)
  {
    const auto& u = p.row;
    const auto ns = u.event.ns;
    // Never allow a subsequent lifetime to inherit an active preview.
    if (m_tracker && (u.epoch != m_binding.camera || p.detector != m_binding.detector))
    {
      if (u.epoch.generation > m_binding.camera.generation ||
          (u.epoch.generation == m_binding.camera.generation &&
           u.epoch.publisher == m_binding.camera.publisher))
        Retire();
      return Emit({{"kind", "binding"}, {"ns", ns}, {"rx", rx}});
    }
    auto* r = Find(ns);
    if (!r)
      return Emit({{"kind", "late-or-full"}, {"ns", ns}, {"rx", rx}});
    const bool duplicate = r->digest == u.digest;
    if (!r->digest.empty() && !duplicate && u.parent != r->digest)
      r->conflict = true;
    if (!r->rx)
      r->rx = rx;
    r->disagreement |= p.grid == LOCALIZATION::Grid::Conflict;
    r->digest = u.digest;
    Json out = {{"kind", "native"},
                {"ns", ns},
                {"sensor", u.sensorNs},
                {"seq", u.sequence},
                {"generation", u.epoch.generation},
                {"writer", u.epoch.publisher},
                {"digest", u.digest},
                {"calibration", u.epoch.calibration},
                {"detector", p.detector},
                {"rx", rx},
                {"wall", wall},
                {"done", u.event.done},
                {"stripes", p.stripes},
                {"candidates", p.candidates},
                {"grid", int(p.grid)},
                {"revision", u.revision},
                {"parent", u.parent},
                {"raw", p.raw},
                {"reason", r->conflict        ? "conflicting-copy"
                           : duplicate        ? "duplicate"
                           : p.reason.empty() ? "unbound"
                                              : p.reason},
                {"selected", false}};
    if (m_tracker)
    {
      // Freeze both deadlines on the first receipt of this exposure.
      // The clock bridge is local and never converts producer monotonic time.
      const int64_t origin = rx - (wall - ns);
      if (!r->key)
        r->key = TRAIN::StationFrame{m_binding.session,  u.sequence,           u.sensorNs, ns,
                                     origin + 250000000, origin + 3000000000LL};
      if (r->conflict || r->key->sequence != u.sequence || r->key->sensor != u.sensorNs)
      {
        Retire();
        out["reason"] = "identity";
        return Emit(std::move(out));
      }
      const auto change = m_tracker->Native(*r->key, p, Tick());
      out["applied"] = Tick();
      out["reason"] = change.reason;
      out["selected"] = change.selected;
      out["version"] = change.version;
      if (change.selected)
      {
        const auto state = m_tracker->Combined().At(m_tracker->Combined().Latest());
        if (state)
        {
          out["consumed"] = Tick();
          out["observed"] = state->observedNs;
          out["estimate"] = state->mean.val;
          out["covariance"] = state->cov.val;
          out["through"] = r->key->previewThrough;
        }
      }
    }
    out["classified"] = Tick();
    Emit(std::move(out));
    if (r->camera)
      Join(*r);
  }

  TRAIN::StationChecks Checks(const Exposure& r, int64_t t) const
  {
    auto c = m_checks;
    c.exposure = t;
    c.conflictingCopies = r.conflict;
    c.calibrationConflict = r.disagreement;
    if (r.camera)
    {
      const auto& row = *r.camera;
      c.map = ROOM::Ns(row.map_revision);
      c.generation = ROOM::Ns(row.generation);
      c.measured = row.status == Camera::MOUNT;
      if (c.measured == true)
        c.poseUsable = LOCALIZATION::ReadPose(row.pose.pose).has_value() &&
                       TRAIN::ValidCovariance(LOCALIZATION::Cov(row.pose.covariance.data()));
      c.calibrationConflict |= row.station_grid == Camera::GRID_CONFLICT;
    }
    return c;
  }

  void Evidence(const std::string& raw, const std::string& writer)
  {
    const auto rx = Tick(), wall = now().nanoseconds();
    auto detail = raw.size() <= 4096 ? TRAIN::ReadStationDetail(raw) : std::nullopt;
    if (!detail)
      return Emit({{"kind", "bad-mount-evidence"}, {"rx", rx}});
    const auto t = detail->support.ns;
    if (t > wall || wall - t > 3000000000LL)
      return;
    auto* r = Find(t);
    if (!r)
      return;
    if (r->detail)
    {
      const auto& old = r->detail->support;
      const auto& next = detail->support;
      r->conflict |= r->evidenceWriter != writer || old.mapNs != next.mapNs ||
                     old.generationNs != next.generationNs || old.mount != next.mount ||
                     old.state != next.state || r->detail->rail != detail->rail ||
                     r->detail->survey != detail->survey || r->detail->lens != detail->lens;
    }
    r->detail = std::move(detail);
    r->evidenceWriter = writer;
    const auto& d = *r->detail;
    const auto causes = TRAIN::StationReasons(Checks(*r, t), r->detail);
    Emit({{"kind", "mount-evidence"},
          {"ns", t},
          {"rx", rx},
          {"writer", writer},
          {"raw", raw},
          {"rail", d.rail},
          {"survey", d.survey},
          {"mode", d.mode},
          {"confirmed", d.confirmed},
          {"observed", d.observed},
          {"mount", d.support.mount},
          {"reasons", causes},
          {"hud_support", int(d.support.state)}});
    if (r->conflict || d.support.state == TRAIN::Localization::Conflict ||
        (m_tracker && m_checks.mount != d.support.mount))
      Retire();
    Apply(*r);
    if (r->camera)
      Join(*r);
  }

  void Refine(const ROOM::StationResult& packet)
  {
    const auto rx = Tick(), wall = now().nanoseconds();
    const auto ns = packet.exposure_ns;
    if (ns <= 0 || ns > wall || wall - ns > 3000000000LL)
      return;
    const auto t = rx - (wall - ns);
    const TRAIN::StationFrame key{m_binding.session, packet.frame_sequence, packet.sensor_ns, ns,
                                  t + 250000000,     t + 3000000000LL};
    auto image = ROOM::ReadStationResult(packet, m_binding, key, {}, wall);
    if (!image)
      return Emit({{"kind", "invalid-refinement"}, {"ns", ns}, {"rx", rx}});
    auto* r = Find(ns);
    if (!r)
      return Emit({{"kind", "late-or-full"}, {"ns", ns}, {"rx", rx}});
    if (!r->key)
      r->key = key;
    if (r->conflict || r->key->sequence != key.sequence || r->key->sensor != key.sensor ||
        (!r->resultDigest.empty() && r->resultDigest != image->digest))
      return Retire();
    if (!r->resultDigest.empty())
      return;
    image->frame = *r->key;
    r->resultDigest = image->digest;
    r->pending = std::move(image);
    Apply(*r);
  }

  void Apply(Exposure& r)
  {
    if (!m_tracker || !r.pending)
      return;
    auto& i = *r.pending;
    const auto t = i.stamp;
    if (i.finding == TRAIN::StationFinding::Measured ||
        i.finding == TRAIN::StationFinding::VisibleMiss)
    {
      if (!r.camera || !r.detail)
        return;
      auto check = Checks(r, t);
      // Native projection disagreement alone cannot veto an independently
      // registered MP observation on the original measured camera.
      check.calibrationConflict = false;
      if (r.detail->support.state != TRAIN::Localization::Measured ||
          !TRAIN::StationReasons(check, r.detail).empty())
        i.rail = false;
      const auto c = m_history.At("station", t);
      using namespace LOCALIZATION;
      const auto grid = c.station_grid == Camera::GRID_ALIGNED    ? Grid::Aligned
                        : c.station_grid == Camera::GRID_CONFLICT ? Grid::Conflict
                                                                  : Grid::Unknown;
      if (!r.conflict && c.status == Camera::MOUNT && ROOM::Ns(c.header.stamp) == t)
        i.camera = {StationPose::Measured, grid, t, ROOM::Ns(c.observation),
                    ROOM::Ns(c.valid_until)};
    }
    const auto result = m_tracker->Decoded(i, Tick());
    const auto applied = Tick();
    Json log = {{"kind", "refinement"},     {"ns", t},
                {"applied", applied},       {"version", result.version},
                {"reason", result.reason},  {"selected", result.selected},
                {"native", r.digest},       {"digest", i.digest},
                {"writer", m_resultWriter}, {"receipt", i.event.receipt}};
    const auto state = m_tracker->Combined().At(m_tracker->Combined().Latest());
    log["consumed"] = Tick();
    if (state)
    {
      log["observed"] = state->observedNs;
      log["estimate"] = state->mean.val;
      log["covariance"] = state->cov.val;
    }
    Emit(std::move(log));
    r.pending.reset();
  }

  void Retire()
  {
    if (m_tracker)
    {
      auto result = m_tracker->Retire();
      Emit({{"kind", "retired"}, {"version", result.version}, {"applied", Tick()}});
      m_tracker.reset();
    }
  }

  void Pose(const Camera& camera, int64_t rx, const std::string& writer)
  {
    const auto t = ROOM::Ns(camera.header.stamp);
    const auto wall = now().nanoseconds();
    if (t <= 0 || t > wall || wall - t > 3000000000LL)
      return;
    const auto revision = ROOM::Ns(camera.map_revision);
    const auto generation = ROOM::Ns(camera.generation);
    if (revision <= 0 || revision < m_revision || generation < m_generation || generation > t ||
        generation < revision)
      return;
    if (m_revision != revision || m_generation != generation)
    {
      if (m_revision || (m_tracker && (uint64_t(generation) != m_binding.room ||
                                       std::to_string(revision) != m_binding.map)))
        Retire();
      m_revision = revision;
      m_generation = generation;
      m_history.Map(camera.map_revision);
      for (auto& [_, event] : m_rows)
        event.camera.reset();
    }
    auto* r = Find(t);
    if (!r)
      return;
    if (r->camera && (camera.generation != r->camera->generation ||
                      camera.map_revision != r->camera->map_revision ||
                      camera.received != r->camera->received || r->roomWriter != writer))
      r->conflict = true;
    if (!r->conflict && !m_history.Add(camera) && !m_history.Annotate(camera))
      return Emit({{"kind", "unmatched-camera"}, {"ns", t}, {"rx", rx}});
    // A decoded contact may already have consumed this board fit.
    // Retire that binding even when there is no pending derivative.
    if (r->camera && r->camera->status == Camera::MOUNT &&
        m_history.At("station", t).status != Camera::MOUNT)
      r->conflict = true;
    r->roomWriter = writer;
    r->camera = camera;
    r->poseRx = rx;
    if (r->conflict)
      Retire();
    Apply(*r);
    Join(*r);
  }

  void Join(const Exposure& r)
  {
    const auto& c = *r.camera;
    const auto ns = ROOM::Ns(c.header.stamp);
    // Read the same validity and covariance policy as snapshot and scene
    // consumers. Never query a remote service or restamp an old mount.
    const auto state = m_history.At("station", ns);
    const bool valid =
        !r.conflict && state.header.stamp == c.header.stamp && state.status != Camera::UNAVAILABLE;
    const auto& xyz = c.pose.pose.position;
    const auto& q = c.pose.pose.orientation;
    Emit({{"kind", "camera"},
          {"writer", r.roomWriter},
          {"source_status", c.status},
          {"published_ns", ROOM::Ns(c.published)},
          {"room_receipt_ns", ROOM::Ns(c.received)},
          {"grid_receipt_ns", ROOM::Ns(c.station_received)},
          {"source_pose_m_xyzw", {xyz.x, xyz.y, xyz.z, q.x, q.y, q.z, q.w}},
          {"source_covariance", c.pose.covariance},
          {"reasons", TRAIN::StationReasons(Checks(r, ns), r.detail)},
          {"ns", ns},
          {"rx", r.poseRx},
          {"native_rx", r.rx},
          {"map", ROOM::Ns(c.map_revision)},
          {"room_generation", ROOM::Ns(c.generation)},
          {"observed", ROOM::Ns(c.observation)},
          {"through", ROOM::Ns(c.valid_until)},
          {"status", valid ? state.status : Camera::UNAVAILABLE},
          {"grid", c.station_grid},
          {"measured", valid && state.status == Camera::MOUNT},
          {"conflicting", r.conflict},
          {"classified", Tick()}});
  }

  TRAIN::StationChecks m_checks;
  rclcpp::Subscription<Text>::SharedPtr m_evidence;
  TRAIN::StationBinding m_binding;
  std::optional<TRAIN::StationShadow> m_tracker;
  ROOM::History m_history;
  int64_t m_revision{}, m_generation{};
  std::counting_semaphore<128> m_ready{0};
  std::map<int64_t, Exposure> m_rows;
  int64_t m_latest{};
  TRAIN::StationQueue<Json, 128> m_events;
  rclcpp::Subscription<Text>::SharedPtr m_contacts;
  rclcpp::Subscription<Camera>::SharedPtr m_poses;
  std::string m_resultWriter;
  rclcpp::Subscription<ROOM::StationResult>::SharedPtr m_results;
  rclcpp::Publisher<Text>::SharedPtr m_output;
  rclcpp::TimerBase::SharedPtr m_timer;
  std::jthread m_worker;
};
} // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StationLocalization>());
  rclcpp::shutdown();
  return 0;
}
