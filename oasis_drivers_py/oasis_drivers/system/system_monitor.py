################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import math
from typing import TYPE_CHECKING
from typing import List
from typing import Optional

import psutil
import rclpy.publisher
from builtin_interfaces.msg import Time as TimeMsg
from std_msgs.msg import Header as HeaderMsg

from oasis_drivers.network.network_utils import NetworkUtils
from oasis_drivers.ros.float_field import to_ros_float
from oasis_drivers.system.cpu_thermal import CpuThermal
from oasis_drivers.system.cpu_thermal import PackageThrottle
from oasis_drivers.system.cpu_thermal import read_cpu_thermal
from oasis_drivers.system.system_power import read_battery_discharge_watts
from oasis_drivers.system.system_types import Battery
from oasis_drivers.system.system_types import DiskPartition
from oasis_drivers.system.system_types import NetworkAddress
from oasis_drivers.system.system_types import NetworkInterface
from oasis_msgs.msg import DiskPartition as DiskPartitionMsg
from oasis_msgs.msg import NetworkAddress as NetworkAddressMsg
from oasis_msgs.msg import NetworkInterface as NetworkInterfaceMsg
from oasis_msgs.msg import SystemTelemetry as SystemTelemetryMsg


if TYPE_CHECKING:
    from psutil._ntuples import svmem


class SystemMonitor:
    """
    Utility class for interacting with psutil, the cross-platform library for
    retrieving process and system information.

    Reports the following data:

      - CPU utilization
      - CPU frequency
      - CPU temperature
      - Memory utilization
      - Disk utilization
      - Network I/O

    Reports the following state:

      - CPU counts
      - CPU frequencies
      - Memory configuration
      - Disk configuration
      - Network addresses
    """

    # One counter history per telemetry publisher process
    _package_throttle: PackageThrottle = PackageThrottle()

    @classmethod
    def read_psutil(
        cls,
        telemetry_pub: rclpy.publisher.Publisher,
        timestamp: TimeMsg,
        frame_id: str,
        system_power: Optional[float] = None,
        input_voltage: Optional[float] = None,
    ) -> None:
        """Publish a system telemetry sample."""
        from rclpy.impl.implementation_singleton import rclpy_implementation

        # Read information from psutil
        bootstrap_time = float(psutil.boot_time())
        cpu_utilization = float(psutil.cpu_percent())
        thermal: CpuThermal = cls._package_throttle.update(read_cpu_thermal())
        cpu_frequency_ghz = cls._read_cpu_frequency_ghz()
        logical_core_count = psutil.cpu_count(logical=True)
        cpu_logical_core_count = (
            int(logical_core_count) if logical_core_count is not None else 0
        )

        #
        # psutil.cpu_count() can return None on RPi because /proc/cpuinfo has a
        # different format and psutil doesn't want to play guessing games.
        #
        # See:
        #
        #   https://github.com/giampaolo/psutil/issues/1078
        #
        physical_core_count = psutil.cpu_count(logical=False)
        if physical_core_count is not None:
            cpu_physical_core_count = int(physical_core_count)
        else:
            cpu_physical_core_count = cpu_logical_core_count

        memory: svmem = psutil.virtual_memory()
        disk_partitions = cls._get_disk_partitions()
        network_interfaces = cls._get_network_interfaces()
        battery = cls._get_battery()
        if system_power is None and battery is not None and not battery.power_plugged:
            system_power = read_battery_discharge_watts()

        # Timestamp in ROS header
        header = HeaderMsg()
        header.stamp = timestamp
        header.frame_id = frame_id

        # Create the message
        telemetry_msg = SystemTelemetryMsg()

        # Populate the message
        telemetry_msg.header = header
        telemetry_msg.system_power = to_ros_float(system_power)
        telemetry_msg.input_voltage = to_ros_float(input_voltage)
        telemetry_msg.bootstrap_time = bootstrap_time
        telemetry_msg.cpu_utilization = cpu_utilization
        telemetry_msg.cpu_temperature = to_ros_float(thermal.temperature)
        telemetry_msg.cpu_thermal_state = thermal.state
        telemetry_msg.cpu_thermal_limit = to_ros_float(thermal.limit)
        telemetry_msg.cpu_frequency_ghz = to_ros_float(cpu_frequency_ghz)
        telemetry_msg.cpu_physical_core_count = cpu_physical_core_count
        telemetry_msg.cpu_logical_core_count = cpu_logical_core_count
        telemetry_msg.memory_utilization = float(memory.percent)
        telemetry_msg.memory_used_bytes = memory.total - memory.available
        telemetry_msg.memory_free_bytes = memory.free
        telemetry_msg.memory_total_bytes = memory.total
        for partition in disk_partitions:
            disk_partition_msg = DiskPartitionMsg()
            disk_partition_msg.device_name = partition.device_name
            disk_partition_msg.filesystem = partition.filesystem
            disk_partition_msg.mount_point = partition.mount_point
            disk_partition_msg.mount_options = partition.mount_options
            disk_partition_msg.disk_total = partition.disk_total
            disk_partition_msg.disk_used = partition.disk_used
            disk_partition_msg.disk_free = partition.disk_free
            disk_partition_msg.disk_utilization = partition.disk_utilization
            telemetry_msg.disk_partitions.append(disk_partition_msg)
        for interface in network_interfaces:
            network_interface_msg = NetworkInterfaceMsg()
            network_interface_msg.name = interface.name
            network_interface_msg.provider = interface.provider
            network_interface_msg.bytes_sent = interface.bytes_sent
            network_interface_msg.bytes_received = interface.bytes_received
            for address in interface.addresses:
                network_address_msg = NetworkAddressMsg()
                network_address_msg.family = address.family
                network_address_msg.address = address.address
                network_address_msg.netmask = address.netmask
                network_interface_msg.addresses.append(network_address_msg)
            telemetry_msg.network_interfaces.append(network_interface_msg)
        if battery is not None:
            telemetry_msg.has_battery = True
            telemetry_msg.battery_percent = battery.battery_percent
            telemetry_msg.battery_remaining_mins = to_ros_float(
                battery.battery_remaining_time
            )
            telemetry_msg.power_plugged = battery.power_plugged
        else:
            telemetry_msg.has_battery = False
            telemetry_msg.battery_percent = math.nan
            telemetry_msg.battery_remaining_mins = math.nan

        # SIGTERM can shut down ROS while this sample is being collected
        try:
            telemetry_pub.publish(telemetry_msg)
        except rclpy_implementation.RCLError as exc:
            if rclpy.ok() or not str(exc).startswith(
                "Failed to publish: publisher's context is invalid,"
            ):
                raise

    @staticmethod
    def _read_cpu_frequency_ghz() -> Optional[float]:
        freq = psutil.cpu_freq()

        if freq:
            return float(freq.current) / 1000.0

        return None

    @staticmethod
    def _get_disk_partitions() -> List[DiskPartition]:
        disk_partitions: List[DiskPartition] = []

        for partition in psutil.disk_partitions():
            mount_point: str = str(partition.mountpoint)

            # Skip snap mounts
            if mount_point.startswith("/snap"):
                continue

            try:
                disk_usage = psutil.disk_usage(mount_point)
            except OSError:
                # A listed mount may disappear or deny access to this process
                continue

            disk_partitions.append(
                DiskPartition(
                    device_name=str(partition.device),
                    filesystem=str(partition.fstype),
                    mount_point=mount_point,
                    mount_options=str(partition.opts),
                    disk_total=int(disk_usage.total),
                    disk_used=int(disk_usage.used),
                    disk_free=int(disk_usage.free),
                    disk_utilization=float(disk_usage.percent),
                )
            )

        return disk_partitions

    @classmethod
    def _get_network_interfaces(cls) -> List[NetworkInterface]:
        net_io_counters = psutil.net_io_counters(pernic=True)
        net_addresses = psutil.net_if_addrs()

        interfaces = [
            NetworkInterface(
                name=interface,
                provider=cls._get_interface_provider(interface),
                bytes_sent=int(netio.bytes_sent),
                bytes_received=int(netio.bytes_recv),
                addresses=[
                    NetworkAddress(
                        family=NetworkUtils.get_network_address_family(snicaddr.family),
                        address=str(snicaddr.address),
                        netmask=str(snicaddr.netmask) if snicaddr.netmask else "",
                    )
                    for snicaddr in net_addresses.get(interface, [])
                ],
            )
            for interface, netio in net_io_counters.items()
            if interface != "lo"
        ]

        return interfaces

    @staticmethod
    def _get_interface_provider(interface_name: str) -> str:
        # TODO
        return ""

    @staticmethod
    def _get_battery() -> Optional[Battery]:
        battery = psutil.sensors_battery()

        if battery:
            return Battery(
                battery_percent=float(battery.percent),
                battery_remaining_time=(
                    float(battery.secsleft) / 60.0 if battery.secsleft >= 0 else None
                ),
                power_plugged=bool(battery.power_plugged),
            )

        return None
