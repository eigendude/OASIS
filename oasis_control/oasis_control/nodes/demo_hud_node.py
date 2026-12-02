################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Control the MacBook Demo HUD camera layout."""

from __future__ import annotations

import rclpy
from rclpy.client import Client
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.publisher import Publisher
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from oasis_control.input.button_edges import ButtonEdges
from oasis_control.ros.qos_profiles import reliable_measurement_qos
from oasis_control.ros.qos_profiles import reliable_state_qos
from oasis_msgs.msg import DigitalButton
from oasis_msgs.msg import PeripheralConstants
from oasis_msgs.msg import PeripheralInfo
from oasis_msgs.msg import PeripheralInput
from oasis_msgs.msg import PeripheralScan
from oasis_msgs.srv import CaptureInput


SINGLE_CAMERA: str = "single_camera"
SINGLE_CAMERA_POSE: str = "single_camera_pose"
SHOW_SLAM: str = "show_slam"
CAMERA_BUTTONS: tuple[str, ...] = ("down", "right", "up", "left")
CONTROLLER_PROFILE: str = "game.controller.default"

# Kodi's volatile property reader needs a fresh value after a skin reload
STATE_REFRESH_SECONDS: float = 1.0


class DemoHudNode(Node):
    def __init__(self) -> None:
        super().__init__("demo_hud")
        self._buttons: dict[str, ButtonEdges] = {
            button: ButtonEdges() for button in CAMERA_BUTTONS
        }
        self.declare_parameter(SINGLE_CAMERA, False)
        self.declare_parameter(SINGLE_CAMERA_POSE, False)
        self.declare_parameter(SHOW_SLAM, False)
        self._state: Publisher[Bool] = self.create_publisher(
            Bool, SINGLE_CAMERA, reliable_state_qos()
        )
        self._single_pose_pub: Publisher[Bool] = self.create_publisher(
            Bool, SINGLE_CAMERA_POSE, reliable_state_qos()
        )
        self._show_slam_pub: Publisher[Bool] = self.create_publisher(
            Bool, SHOW_SLAM, reliable_state_qos()
        )
        self.add_post_set_parameters_callback(self._on_parameters)
        self.create_service(Trigger, "toggle_camera_view", self._on_toggle)
        self._capture: Client[CaptureInput.Request, CaptureInput.Response] = (
            self.create_client(CaptureInput, "capture_input")
        )
        self.create_subscription(PeripheralScan, "peripherals", self._on_scan, 1)
        self.create_subscription(
            PeripheralInput, "input", self._on_input, reliable_measurement_qos()
        )
        self.create_timer(STATE_REFRESH_SECONDS, self._publish_view)
        self._publish_view()

    def _on_scan(self, scan: PeripheralScan) -> None:
        connected: set[str] = set()
        device: PeripheralInfo
        for device in scan.peripherals:
            if device.type != PeripheralConstants.TYPE_JOYSTICK:
                continue
            connected.add(device.address)
            if not device.capturing_input and self._capture.service_is_ready():
                request: CaptureInput.Request = CaptureInput.Request()
                request.capture = 1
                request.peripheral_address = device.address
                request.controller_profile = CONTROLLER_PROFILE
                self._capture.call_async(request)
        for edges in self._buttons.values():
            edges.keep_connected(connected)

    def _on_input(self, report: PeripheralInput) -> None:
        pressed: str | None = None
        button: DigitalButton
        for button in report.digital_buttons:
            edges: ButtonEdges | None = self._buttons.get(button.name)
            if edges is not None and edges.pressed(
                report.address, bool(button.pressed)
            ):
                pressed = button.name
        if pressed is not None:
            self.set_parameters_atomically(
                [
                    Parameter(SINGLE_CAMERA, value=pressed in ("down", "right")),
                    Parameter(SINGLE_CAMERA_POSE, value=pressed == "right"),
                    Parameter(SHOW_SLAM, value=pressed == "left"),
                ]
            )

    def _on_toggle(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        response.success = self._toggle()
        response.message = (
            "single" if self.get_parameter(SINGLE_CAMERA).value else "quad"
        )
        return response

    def _toggle(self) -> bool:
        single: bool = not self.get_parameter(SINGLE_CAMERA).value
        return self.set_parameters_atomically(
            [Parameter(SINGLE_CAMERA, value=single)]
        ).successful

    def _on_parameters(self, parameters: list[Parameter]) -> None:
        if any(
            parameter.name in (SINGLE_CAMERA, SINGLE_CAMERA_POSE, SHOW_SLAM)
            for parameter in parameters
        ):
            self._publish_view()

    def _publish_view(self) -> None:
        self._show_slam_pub.publish(Bool(data=self.get_parameter(SHOW_SLAM).value))
        self._single_pose_pub.publish(
            Bool(data=self.get_parameter(SINGLE_CAMERA_POSE).value)
        )
        self._state.publish(Bool(data=self.get_parameter(SINGLE_CAMERA).value))


def main(args: list[str] | None = None) -> None:
    with rclpy.init(args=args):
        node: DemoHudNode = DemoHudNode()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
