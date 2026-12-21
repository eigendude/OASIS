################################################################################
#
#  Copyright (C) 2022-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import abc
from collections.abc import Sequence
from datetime import datetime
from typing import Optional

from oasis_drivers.mcu.mcu_readings import AnalogReadingSample
from oasis_drivers.mcu.rail_scan import RailScan


class TelemetrixCallback:
    def on_rail_scan(
        self, timestamp: datetime, received_us: int, scan: RailScan
    ) -> None:
        """Optional Station quality data accompanying on_analog_readings."""

    @abc.abstractmethod
    def on_air_quality(
        self,
        timestamp: datetime,
        i2c_port: int,
        i2c_address: int,
        equivalent_co2_ppm: int,
        tvoc_ppb: int,
        air_quality_index: Optional[int],
    ) -> None:
        """
        Handle reports of an air quality sensor with AQI and gas modalities.
        """
        pass

    @abc.abstractmethod
    def on_analog_reading(
        self,
        timestamp: datetime,
        analog_pin: int,
        analog_value: float,
        reference_voltage: float,
    ) -> None:
        pass

    @abc.abstractmethod
    def on_analog_readings(
        self, timestamp: datetime, readings: Sequence[AnalogReadingSample]
    ) -> None:
        pass

    @abc.abstractmethod
    def on_cpu_fan_rpm(self, timestamp: datetime, digital_pin: int, rpm: int) -> None:
        pass

    @abc.abstractmethod
    def on_digital_reading(
        self, timestamp: datetime, digital_pin: int, digital_value: bool
    ) -> None:
        pass

    @abc.abstractmethod
    def on_imu_6_axis(
        self,
        timestamp: datetime,
        i2c_port: int,
        i2c_address: int,
        ax: int,
        ay: int,
        az: int,
        gx: int,
        gy: int,
        gz: int,
    ) -> None:
        """
        Handle reports of a 6-axis IMU.
        """
        pass

    @abc.abstractmethod
    def on_memory_data(
        self,
        total_ram: int,
        static_data_size: int,
        heap_size: int,
        stack_size: int,
        free_ram: int,
        free_heap: int,
        cpu_percent: Optional[int],
    ) -> None:
        pass

    @abc.abstractmethod
    def on_string_data(self, data: str) -> None:
        pass
