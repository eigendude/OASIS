# GPU utilization on Door

The host sampler publishes a valid percentage once a second on
`/oasis/<host>/gpu_utilization` (std_msgs/Float32). Kodi displays the
nearest whole percent between CPU temperature and RAM. A zero is a
measurement, including values that round to zero. A missing sample,
an unsupported GPU or an offline host leaves the cell blank after
three seconds without a new value. Microcontroller and process rows
have no independent GPU reading.

`/oasis/<host>/gpu_sample` (std_msgs/String, JSON) carries the source,
the unrounded percentage, the ROS read timestamp in nanoseconds and the
native readings. Both topics describe the same observation. Timer jitter,
driver averaging and differences in engine accounting limit comparisons
between hosts. No statistical error model is available.

| Driver | Meaning of 100% |
| --- | --- |
| V3D | The busiest render, binning, compute or texture queue ran for the interval. |
| Intel i915 | The busiest render or compute engine ran for the interval. |
| NVIDIA NVML | The device reported continuous kernel activity over its sampling window. |
| Apple IOAccelerator | Device Utilization reached 100% in the driver's sample. |
| Radeon R600 | The graphics engine was active on every sampled tick. |
| DRM gpu_busy_percent | The kernel driver reported full utilization. |

For cumulative counters, subtract consecutive snapshots on the same
clock. V3D supplies queue timestamps and runtimes in nanoseconds.
Intel samples the PMU against the host monotonic clock. Overlapping
engines can run concurrently, so use their maximum. Reject resets and
nonpositive intervals. Bound outlying deltas at 100% for display and
keep the original readings. Radeon polls at a nominal 103 Hz, so brief
bursts can fall between ticks. Dedicated video and camera hardware can
operate with idle graphics queues.

## Runtime

Linux uses `oasis_gpu.service`. On Intel, `oasis_i915.service` alone
holds CAP_PERFMON and exports fresh counters through
`/run/oasis-i915/busy.json`. On Curie, the `curie-gpu-monitor` package
loads V3D before starting the sampler. Native macOS launches the sampler
with the drivers. All use the ROS host ID from the home configuration.

To investigate a zero on a Pi, compare two reads of
`/sys/class/drm/renderD*/device/gpu_stats` a second apart. Check that the
clock advances. Compare the runtime deltas with the raw topic and the
value in Door's `smarthome.gpuutilization` list property.
