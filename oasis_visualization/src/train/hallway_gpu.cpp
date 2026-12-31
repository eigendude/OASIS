/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "hallway_gpu.hpp"

#ifdef OASIS_HALLWAY_OPENCL
#include "depth_mesh.hpp"
#include "hallway_kernels.hpp"

#define CL_HPP_ENABLE_EXCEPTIONS
#define CL_HPP_TARGET_OPENCL_VERSION 120
#define CL_HPP_MINIMUM_OPENCL_VERSION 120
#include <chrono>
#include <cstring>
#include <thread>

#include <CL/opencl.hpp>
#endif

namespace OASIS::TRAIN
{
#ifdef OASIS_HALLWAY_OPENCL
namespace
{
std::string Description(const cl::Error& error)
{
  return std::string(error.what()) + " (" + std::to_string(error.err()) + ")";
}

// Reuse page-backed device storage across frames and changing tile sizes.
// The CPU writes each source exactly once before handing it to the queue.
class StagingBuffer
{
public:
  const cl::Buffer& Buffer() const { return m_buffer; }

  const cl::Buffer& Reserve(const cl::Context& context, size_t bytes)
  {
    if (bytes > m_capacity)
    {
      m_buffer = cl::Buffer(context, CL_MEM_READ_WRITE | CL_MEM_ALLOC_HOST_PTR, bytes);
      m_capacity = bytes;
    }
    return m_buffer;
  }

  const cl::Buffer& Upload(const cl::CommandQueue& queue, const void* data, size_t bytes)
  {
    Reserve(queue.getInfo<CL_QUEUE_CONTEXT>(), bytes);
    void* target =
        queue.enqueueMapBuffer(m_buffer, CL_TRUE, CL_MAP_WRITE_INVALIDATE_REGION, 0, bytes);
    std::memcpy(target, data, bytes);
    queue.enqueueUnmapMemObject(m_buffer, target);
    return m_buffer;
  }

  const cl::Buffer& Upload(const cl::CommandQueue& queue, const cv::Mat& image)
  {
    return Upload(queue, image.data, image.total() * image.elemSize());
  }

private:
  cl::Buffer m_buffer;
  size_t m_capacity{};
};

// Each pass owns its command queue. Disable only the affected pass on
// failure, so no partial output is used and a lost device is not retried
// on every frame.
struct Pass
{
  cl::CommandQueue queue;
  cl::Kernel kernel;
  bool started{};
  bool failed{};

  Pass(const cl::Context& context,
       const cl::Device& device,
       const cl::Program& program,
       const char* name)
    : queue(context, device), kernel(program, name)
  {
  }

  template<typename... Args>
  void Run(cv::Size grid, const Args&... args)
  {
    cl_uint i = 0;
    (kernel.setArg(i++, args), ...);
    cl::Event done;
    queue.enqueueNDRangeKernel(kernel, cl::NullRange, cl::NDRange(grid.width, grid.height),
                               cl::NullRange, nullptr, &done);
    queue.flush();
    // The Intel runtime repeatedly yields during a blocking wait. Bound
    // polling to one check per 0.2 ms, under 1% of a 30 Hz frame period.
    cl_int status;
    while ((status = done.getInfo<CL_EVENT_COMMAND_EXECUTION_STATUS>()) > CL_COMPLETE)
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    if (status < CL_COMPLETE)
      throw cl::Error(status, "kernel execution");
  }

  void Ready(const HallwayGpu::Report& report, const char* name)
  {
    if (!started)
    {
      started = true;
      report(true, name);
    }
  }
};

class OpenClRenderer final : public HallwayGpu
{
public:
  OpenClRenderer(const cl::Context& context,
                 const cl::Device& device,
                 const cl::Program& program,
                 Report report)
    : m_context(context),
      m_orbit(context, device, program, "project"),
      m_table(context, device, program, "fill_objects"),
      m_report(std::move(report))
  {
  }

  ~OpenClRenderer() override
  {
    try
    {
      Unmap();
    }
    catch (const cl::Error&)
    {
      // The context may already have been lost
    }
  }

  std::span<uint64_t> Project(const cv::Mat& image,
                              const cv::Mat& depth,
                              const HudDepth& paint,
                              const OrbitProjection& p) override
  {
    if (m_orbit.failed || !image.isContinuous() || !depth.isContinuous() ||
        !paint.mm.isContinuous() || !paint.surface.isContinuous() || image.size() != depth.size() ||
        image.size() != paint.mm.size() || image.size() != paint.surface.size())
      return {};
    try
    {
      Unmap();
      const size_t bytes = image.total() * sizeof(uint64_t);
      const auto& colors = m_colors.Upload(m_orbit.queue, image);
      const auto& ranges = m_ranges.Upload(m_orbit.queue, depth);
      const auto& ink = m_ink.Upload(m_orbit.queue, paint.mm);
      const auto& surfaces = m_surfaces.Upload(m_orbit.queue, paint.surface);
      const auto& nearest = m_nearest.Reserve(m_context, bytes);
      m_orbit.queue.enqueueFillBuffer(nearest, cl_ulong{0}, 0, bytes);
      // Pack the wall rejection ray into the fourth projection lane
      auto column = [&](int i) -> cl_float4
      { return {p.rays(0, i), p.rays(1, i), p.rays(2, i), p.world(1, i)}; };
      const cl_float4 shift{p.offset[0], p.offset[1], p.offset[2], p.eyeY};
      m_orbit.Run(image.size(), colors, ranges, ink, surfaces, nearest, column(0), column(1),
                  column(2), shift, p.scale, WALL_Y, static_cast<int>(p.showWall));
      m_pixels = static_cast<uint64_t*>(
          m_orbit.queue.enqueueMapBuffer(nearest, CL_TRUE, CL_MAP_READ | CL_MAP_WRITE, 0, bytes));
      m_orbit.Ready(m_report, "orbit reprojection");
      return {m_pixels, image.total()};
    }
    catch (const cl::Error& error)
    {
      m_orbit.failed = true;
      m_report(false, "orbit reprojection: " + Description(error));
      return {};
    }
  }

  bool Fill(const cv::Mat& samples,
            const cv::Mat& depth,
            const cv::Rect& bounds,
            std::span<const cv::Point> offsets,
            cv::Mat& mask,
            cv::Mat* objectMm) override
  {
    if (m_table.failed || !depth.isContinuous())
      return false;
    try
    {
      static_assert(sizeof(cv::Point) == sizeof(cl_int2));
      const auto& search = m_search.Upload(m_table.queue, offsets.data(), offsets.size_bytes());
      const auto& codes = m_codes.Upload(m_table.queue, samples);
      const auto& ranges = m_depth.Upload(m_table.queue, depth);
      const auto& candidates = m_candidates.Upload(m_table.queue, mask);
      const size_t bytes = bounds.area() * sizeof(uint16_t);
      const auto& result = m_result.Reserve(m_context, bytes);
      m_table.Run(bounds.size(), codes, ranges, candidates, search,
                  static_cast<int>(offsets.size()), samples.cols, samples.rows, bounds.x, bounds.y,
                  result);
      // Read a complete tile before modifying either CPU fallback input
      cv::Mat tile(bounds.size(), CV_16U);
      m_table.queue.enqueueReadBuffer(result, CL_TRUE, 0, bytes, tile.data);
      if (objectMm)
        tile.copyTo((*objectMm)(bounds));
      cv::compare(tile, 0, mask(bounds), cv::CMP_GT);
      m_table.Ready(m_report, "tabletop occlusion");
      return true;
    }
    catch (const cl::Error& error)
    {
      m_table.failed = true;
      m_report(false, "tabletop occlusion: " + Description(error));
      return false;
    }
  }

private:
  void Unmap()
  {
    if (m_pixels)
    {
      m_orbit.queue.enqueueUnmapMemObject(m_nearest.Buffer(), m_pixels);
      m_pixels = nullptr;
    }
  }

  cl::Context m_context;
  Pass m_orbit, m_table;
  Report m_report;
  StagingBuffer m_colors, m_ranges, m_ink, m_surfaces, m_nearest;
  StagingBuffer m_search, m_codes, m_depth, m_candidates, m_result;
  uint64_t* m_pixels{};
};
} // namespace
#endif

std::shared_ptr<HallwayGpu> HallwayGpu::Create(Report report)
{
#ifdef OASIS_HALLWAY_OPENCL
  try
  {
    std::vector<cl::Platform> platforms;
    cl::Platform::get(&platforms);
    for (const auto& platform : platforms)
    {
      std::vector<cl::Device> devices;
      platform.getDevices(CL_DEVICE_TYPE_GPU, &devices);
      for (const auto& device : devices)
      {
        if (device.getInfo<CL_DEVICE_EXTENSIONS>().find("cl_khr_int64_extended_atomics") ==
            std::string::npos)
          continue;
        const cl::Context context(device);
        cl::Program program(context, HALLWAY_KERNELS);
        const auto flags = "-DPRINT=" + std::to_string(HudDepth::Print) +
                           " -DBOXCAR=" + std::to_string(HudDepth::Boxcar);
        try
        {
          program.build({device}, flags.c_str());
        }
        catch (const cl::Error&)
        {
          report(false, program.getBuildInfo<CL_PROGRAM_BUILD_LOG>(device));
          return {};
        }
        auto gpu = std::make_shared<OpenClRenderer>(context, device, program, report);
        report(true, device.getInfo<CL_DEVICE_NAME>());
        return gpu;
      }
    }
    report(false, "no GPU supporting 64-bit atomic maximum");
  }
  catch (const cl::Error& error)
  {
    report(false, Description(error));
  }
#else
  report(false, "built without OpenCL");
#endif
  return {};
}
} // namespace OASIS::TRAIN
