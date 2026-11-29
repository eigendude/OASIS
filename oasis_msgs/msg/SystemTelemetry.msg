################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

#
# Telemetry about running processes and system utilization
#

# Timestamp and frame_id
std_msgs/Header header

# The time when the system was booted (Unix timestamp)
float64 bootstrap_time

# CPU utilization, as a percent
float32 cpu_utilization

# Thermal states, relative to the device's operating temperature limits
string THERMAL_UNKNOWN=UNKNOWN
string THERMAL_NORMAL=NORMAL
string THERMAL_WARM=WARM
string THERMAL_HOT=HOT
string THERMAL_CRITICAL=CRITICAL

# CPU temperature (C), or NaN if unavailable
float64 cpu_temperature

# Thermal state based on platform-specific thresholds, or UNKNOWN if unavailable
string cpu_thermal_state

# CPU thermal throttling threshold in degrees Celsius (NaN if unknown)
float64 cpu_thermal_limit

# CPU frequency (GHz), or NaN if unavailable
float64 cpu_frequency_ghz

# CPU core count (physical cores)
uint32 cpu_physical_core_count

# CPU core count (logical cores)
uint32 cpu_logical_core_count

# RAM utilization, as a percent
float32 memory_utilization

# Physical RAM in use (bytes), equal to total minus available
uint64 memory_used_bytes

# Currently unused physical RAM (bytes), excluding reclaimable caches
uint64 memory_free_bytes

# Total physical RAM visible to the operating system (bytes)
uint64 memory_total_bytes

# Disk partitions
DiskPartition[] disk_partitions

# Network interfaces
NetworkInterface[] network_interfaces

# True if a battery is present, false otherwise
bool has_battery

# Battery percent, or NaN if unavailable
float32 battery_percent

# Time remaining on the battery (minutes), or NaN if unavailable
float64 battery_remaining_mins

# True if the power is plugged, false if operating on battery power
bool power_plugged

# System platform power (W), or NaN if unavailable
float32 system_power

# Input supply voltage (V), or NaN if unavailable
float32 input_voltage
