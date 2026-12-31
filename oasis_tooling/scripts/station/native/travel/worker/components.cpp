// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
// Mac / external build-machine microbenchmarks. No devices or ROS.
#include "attachment.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <sys/mman.h>
#include <sys/wait.h>

namespace
{
using station::optional::Attachment;
constexpr size_t frames = 45, samples = frames * 20;
using Frame = std::array<Byte, 461056>;
struct Metric
{
  std::vector<double> values;
  explicit Metric() { values.reserve(samples); }
  void add(Tick begin) { values.emplace_back((Attachment::now() - begin) / 1e6); }
  void show(const char* key)
  {
    auto& v = values;
    std::sort(v.begin(), v.end());
    std::printf("%s,%.6f,%.6f,%.6f,%.6f\n", key, v[v.size() / 2], v[v.size() * 95 / 100],
                v[v.size() * 99 / 100], v.back());
  }
};
void require(bool ok)
{
  if (!ok)
    std::abort();
}
void echo(void* state, int fd)
{
  Byte value;
  for (size_t i = 0; i < samples; ++i)
  {
    require(recv(fd, &value, 1, 0) == 1);
    auto* p = station_take(state);
    require(p && station_current(state, Attachment::now()));
    value = p[256 + 245 * 640 + 351];
    station_release(state);
    require(send(fd, &value, 1, MSG_DONTWAIT | MSG_NOSIGNAL) == 1);
  }
}
void ipc(bool process, const std::vector<Frame>& archive)
{
  auto bytes = station_mail_size();
  void* m = mmap(nullptr, bytes, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  require(m != MAP_FAILED);
  station_mail_init(m);
  int f[2];
  require(!socketpair(AF_UNIX, SOCK_STREAM, 0, f));
  std::thread consumer;
  auto child = process ? fork() : 0;
  require(child >= 0);
  if (process && !child)
  {
    close(f[0]);
    echo(m, f[1]);
    _exit(0);
  }
  if (!process)
    consumer = std::thread(echo, m, f[1]);
  else
    close(f[1]);
  Metric submit, round;
  for (size_t i = 0; i < samples; ++i)
  {
    auto& im = archive[i % frames];
    alignas(8) Byte row[512]{};
    std::memcpy(row, im.data(), 256);
    Byte token = 1;
    auto t = Attachment::now();
    require(station_stage(m, im.data(), row, 3, 235, t + 1000000000) > 0);
    require(station_publish(m) && send(f[0], &token, 1, MSG_DONTWAIT | MSG_NOSIGNAL) == 1);
    submit.add(t);
    require(recv(f[0], &token, 1, 0) == 1 && token == im[256 + 245 * 640 + 351]);
    round.add(t);
  }
  if (process)
  {
    int status;
    require(waitpid(child, &status, 0) == child && !status);
  }
  else
  {
    consumer.join();
    close(f[1]);
  }
  close(f[0]);
  munmap(m, bytes);
  submit.show(process ? "isolated_submit" : "thread_submit");
  round.show(process ? "isolated_ack" : "thread_ack");
}
void lk(std::vector<Frame>& images)
{
  Metric extract, select, build, prepared, direct;
  cv::Mat mask = cv::Mat::zeros(96, 96, CV_8U);
  mask(cv::Rect(10, 20, 61, 61)).setTo(255);
  cv::Mat l, r;
  std::vector<cv::Mat> left, right;
  std::vector<cv::Point2f> keys, b0, b1, q0, q1;
  std::vector<Byte> st;
  std::vector<float> err;
  auto run = [&](const auto& a, const auto& b, auto& q, auto& reverse)
  {
    cv::calcOpticalFlowPyrLK(a, b, keys, q, st, err, {15, 15}, 2);
    cv::calcOpticalFlowPyrLK(b, a, q, reverse, st, err, {15, 15}, 2);
  };
  for (size_t i = 0; i < samples; ++i)
  {
    auto t = Attachment::now();
    cv::Mat raw(480, 640, CV_8U, images[i % frames].data() + 256);
    raw(cv::Rect(367, 235, 96, 96)).copyTo(l);
    extract.add(t);
    raw(cv::Rect(366, 235, 96, 96)).copyTo(r);
    t = Attachment::now();
    cv::goodFeaturesToTrack(l, keys, 32, .015, 3, mask);
    select.add(t);
    require(keys.size() >= 4);
    t = Attachment::now();
    cv::buildOpticalFlowPyramid(l, left, {15, 15}, 2);
    cv::buildOpticalFlowPyramid(r, right, {15, 15}, 2);
    build.add(t);
    t = Attachment::now();
    run(left, right, q0, b0);
    prepared.add(t);
    t = Attachment::now();
    run(l, r, q1, b1);
    direct.add(t);
    require(cv::norm(q0, q1, cv::NORM_INF) < .001 && cv::norm(b0, b1, cv::NORM_INF) < .001);
  }
  extract.show("roi");
  select.show("features");
  build.show("pyramids");
  prepared.show("bidirectional_prepared");
  direct.show("bidirectional_direct");
}
} // namespace
int main(int argc, char** argv)
{
  require(argc == 2);
  auto* file = std::fopen(argv[1], "rb");
  require(file);
  std::vector<Frame> archive(frames);
  require(std::fread(archive.data(), sizeof(Frame), frames, file) == frames &&
          std::fgetc(file) == EOF);
  std::fclose(file);
  std::puts("operation,p50_ms,p95_ms,p99_ms,max_ms");
  ipc(true, archive);
  ipc(false, archive);
  cv::setNumThreads(1);
  lk(archive);
}
