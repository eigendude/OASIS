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
# Bridge from ROS 2 to Telemetrix server running on a microcontroller.
#
# Dependencies:
#
#   * telemetrix-aio
#

import gc
import os
import signal

import rclpy
from rclpy.signals import SignalHandlerOptions

from oasis_drivers.nodes.telemetrix_bridge_node import TelemetrixBridgeNode


################################################################################
# ROS entry point
################################################################################


def retained_args(station: bool) -> list[str]:
    # Run this single node as systemd's main process. A ROS launcher
    # starts a subprocess and would lose the activation fd
    from oasis_drivers.hardware.hosts import STATION_MOTOR_PWM_PIN
    from oasis_drivers.launch.mcu_descriptions import telemetrix_remaps
    from oasis_drivers.serial.inherited import inherited_tty

    port: str = os.path.realpath(os.environ["OASIS_UNO"])
    inherited_tty(port)
    args: list[str] = [
        "telemetrix_bridge",
        "--ros-args",
        "-r",
        "__ns:=/oasis",
        "-r",
        (
            "__node:=conductor_bridge_station"
            if station
            else "__node:=engineer_bridge_falcon"
        ),
        "-p",
        f"com_port:={port}",
        "-p",
        f"reset_pwm_pin:={STATION_MOTOR_PWM_PIN if station else -1}",
    ]
    for src, dst in telemetrix_remaps("conductor" if station else "engineer"):
        args.extend(["-r", f"{src}:={dst}"])
    return args


def main(args: list[str] | None = None) -> None:
    station: bool = os.environ.get("OASIS_STATION_DRIVER") == "bridge"
    retained: bool = station or os.getenv("OASIS_FALCON_UNO") == "bridge"
    if retained:
        args = retained_args(station)
        # Exclude the long-lived import graph before opening ROS or the
        # device. Cyclic collection stays enabled for all runtime objects
        gc.collect()
        gc.freeze()
    # Keep the context live through the shutdown zero and reader exit
    rclpy.init(
        args=args, signal_handler_options=SignalHandlerOptions.NO if retained else None
    )
    if retained:
        signal.signal(signal.SIGINT, signal.default_int_handler)

    node = TelemetrixBridgeNode()

    try:
        if station:
            from oasis_drivers.ros.station import spin_station

            spin_station(node)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        if retained:
            rclpy.try_shutdown()
