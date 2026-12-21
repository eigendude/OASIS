################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Exact analog_readings and rail_scan stamp. NaN means unavailable.
std_msgs/Header header
float64 rail_v
float64 supply_v

# ADC absolute accuracy at datasheet test conditions, in codes.
# Typical scale only. A1 uses the host profile, A2 reports it on the wire.
bool firmware_reported
float64 adc_typical_lsb
float64 supply_typical_v
float64 rail_typical_v

# Observed spread within the two sequential ten-code windows.
# Population SD per tap and their sum (unknown covariance), in volts.
float64 blue_sd_v
float64 green_sd_v
float64 rail_sd_ceiling_v

# Sum of maximum observed deviations from each tap mean, in volts.
float64 rail_excursion_v
bool blue_at_zero
bool green_at_zero

# Across reports, using the existing conductor filters, in volts.
float64 supply_stream_sd_v
float64 rail_stream_sd_v

# Uno contribution to the traction power proxy at fixed feeder current.
# Excludes meter error and does not describe measured active power.
float64 proxy_current_a
float64 proxy_typical_w
float64 proxy_excursion_w
