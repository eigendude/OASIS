################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

from __future__ import annotations

import os

from oasis_drivers.audio.core_audio import CARD as MACBOOK_MIC
from oasis_drivers.hardware import station_camera as optics
from oasis_drivers.hardware.config import AhrsConfig
from oasis_drivers.hardware.config import AhrsMountingConfig
from oasis_drivers.hardware.config import AvFoundationConfig
from oasis_drivers.hardware.config import Bno086Config
from oasis_drivers.hardware.config import CameraConfig
from oasis_drivers.hardware.config import CameraImplementation
from oasis_drivers.hardware.config import HostHardwareConfig
from oasis_drivers.hardware.config import LibcameraConfig
from oasis_drivers.hardware.config import MCUConfig
from oasis_drivers.hardware.config import MCUImplementation
from oasis_drivers.hardware.config import PowerMeterConfig
from oasis_drivers.hardware.config import Ssd1305DisplayConfig
from oasis_drivers.hardware.station_meter import BANKS


DEFAULT_IMAGE_SIZE: tuple[int, int] = (640, 480)

# White wire from Station conductor D5 to the traction motor driver
STATION_MOTOR_PWM_PIN: int = 5
STATION_METER_HZ: int = 30


def station_camera(fps: int) -> CameraConfig:
    """Request a physical IMX219 mode, never resample an encoded stream."""
    if fps not in optics.MODES:
        raise ValueError("Unsupported Station camera rate")
    period_us: int = round(1_000_000 / fps)
    return CameraConfig(
        implementation=CameraImplementation.LIBCAMERA,
        image_format="YUV420",
        image_size=DEFAULT_IMAGE_SIZE,
        sensor_mode=optics.MODES[fps],
        # The physical frame is shared with StationGridLayout and OpticalInput.
        camera_frame_id="camera",
        jpeg_backend="v4l2",
        libcamera=LibcameraConfig(
            exposure_time_usec=8000,
            exposure_time_mode=1,
            frame_duration_limits_usec=(period_us, period_us),
        ),
    )


def get_host_hardware_config(
    host_id: str,
    zone_id: str,
) -> HostHardwareConfig:
    """Return installed hardware for a smarthome host and deployment zone"""

    if not zone_id:
        raise ValueError("zone_id must not be empty")

    if host_id == "airlab":
        # The TCA9548A mux address is fixed at 0x70 by the Raspberry Pi
        # device-tree overlay:
        #
        # dtoverlay=i2c-mux,pca9548,addr=0x70
        #
        # Linux exposes each mux channel as a separate child I2C adapter, so
        # the runtime driver only needs the parent bus and channel.
        #
        # Discover the parent I2C bus, mux child adapters, and attached
        # devices:
        #
        #   i2cdetect -l
        #
        # Scan the parent Raspberry Pi I2C bus:
        #
        #   i2cdetect -y 1
        #
        # List mux child adapters and their channel IDs:
        #
        #   for dev in /sys/class/i2c-dev/i2c-*; do
        #     bus="${dev##*-}"
        #     printf "i2c-%-3s " "${bus}"
        #     cat "${dev}/name"
        #   done
        #
        # Scan every TCA9548A mux channel:
        #
        #   for dev in /sys/class/i2c-dev/i2c-*; do
        #     bus="${dev##*-}"
        #     name="$(cat "${dev}/name")"
        #
        #     case "${name}" in
        #       *mux*)
        #         echo "=== i2c-${bus}: ${name} ==="
        #         i2cdetect -y "${bus}"
        #         ;;
        #     esac
        #   done
        #
        # Expected topology on airlab:
        #
        #   /dev/i2c-1
        #     0x3c  SSD1305 OLED
        #     0x68  DS3231 RTC, shown as UU when claimed by the kernel
        #     0x70  TCA9548A mux, shown as UU when claimed by the kernel
        #
        return HostHardwareConfig(
            ssd1305_display=Ssd1305DisplayConfig(
                i2c_device="/dev/i2c-1",
                i2c_address=0x3C,
                width=128,
                height=32,
                column_offset=4,
                contrast=0xFF,
                threshold=127,
                invert_pixels=False,
                rotation=0,
                update_rate_hz=45.0,
                reconnect_interval_sec=1.0,
                display_power_settle_sec=0.25,
                display_state_refresh_interval_sec=30.0,
                enabled=True,
                blank_on_shutdown=True,
                reject_wrong_dimensions=True,
                clip_wrong_dimensions=False,
                enable_partial_updates=True,
            ),
        )
    if host_id in ("bar", "kitchen"):
        return HostHardwareConfig(
            cameras=(
                CameraConfig(
                    implementation=CameraImplementation.V4L2,
                    image_format="bgr8" if host_id == "bar" else None,
                    image_size=DEFAULT_IMAGE_SIZE,
                    video_device="/dev/video0",
                ),
            ),
        )
    if host_id == "door":
        return HostHardwareConfig(
            mcu=MCUConfig(
                node_name="lab",
                wifi_port=31335,
                baud_rate=9600,
                implementation=MCUImplementation.TELEMETRIX,
                serial_port=(
                    "/dev/serial/by-id/"
                    "usb-ATMEL_mEDBG_CMSIS-DAP_FAB7FF60FC852AF484FD-if01"
                ),
            ),
        )
    if host_id == "falcon":
        return HostHardwareConfig(
            cameras=(
                CameraConfig(
                    implementation=CameraImplementation.LIBCAMERA,
                    enabled=True,
                    # Feed the ISP planes directly to the software JPEG encoder
                    image_format="YUV420",
                    image_size=(1920, 1080),
                    # 2×2 binned 16:9 mode with full field of view that scales
                    # cleanly to 1080p
                    sensor_mode="2304:1296",
                    # Lower JPEG quality to cap Wi-Fi bandwidth from the Falcon
                    jpeg_quality=60,
                    camera_frame_id="camera_link",
                    # Low-blur, full-FOV binned mode at exactly 15 fps. The
                    # IMX708 2304×1296 minimum frame time is about 17,849 µs
                    libcamera=LibcameraConfig(
                        # Disable auto-exposure
                        ae_enable=False,
                        # 8 ms exposure time, approximately 1/125 second
                        exposure_time_usec=8000,
                        # Manual exposure mode, available since libcamera 0.5
                        exposure_time_mode=1,
                        # Equal 66.667 ms limits produce exactly 15.000 fps
                        frame_duration_limits_usec=(66667, 66667),
                    ),
                ),
            ),
            ahrs=AhrsConfig(
                # BNO086 interrupt line on the Falcon's GPIO header
                imu=Bno086Config(interrupt_gpio=23),
                # Default Falcon boot-time AHRS mounting calibration policy
                mounting=AhrsMountingConfig(
                    parent_frame_id="base_link",
                    child_frame_id="imu_link",
                    calibration_duration_sec=2.0,
                    stationary_angular_speed_threshold_rads=0.35,
                    min_sample_count=10,
                ),
                enable_zupt=True,
                enable_magnetometer=True,
                # Optional process prefix for deployments that grant scheduler
                # privileges through systemd and want the GPIO/I2C drain loop
                # to outrank perception work
                launch_prefix=os.getenv("OASIS_BNO086_LAUNCH_PREFIX") or None,
            ),
            mcu=MCUConfig(
                node_name="engineer",
                implementation=MCUImplementation.TELEMETRIX,
                serial_port="/dev/ttyACM0",
            ),
            ssd1305_display=Ssd1305DisplayConfig(
                i2c_device="/dev/i2c-1",
                i2c_address=0x3C,
                width=128,
                height=32,
                column_offset=4,
                # Brownouts have occurred at 0x80
                contrast=0x10,
                threshold=127,
                invert_pixels=False,
                rotation=0,
                update_rate_hz=10.0,
                reconnect_interval_sec=1.0,
                display_power_settle_sec=0.25,
                display_state_refresh_interval_sec=30.0,
                enabled=True,
                blank_on_shutdown=True,
                reject_wrong_dimensions=True,
                clip_wrong_dimensions=False,
                enable_partial_updates=True,
            ),
        )
    if host_id == "datacenter":
        return HostHardwareConfig(mac_sensors=True)

    if host_id == "satellite":
        return HostHardwareConfig(
            mac_sensors=True,
            cameras=(
                CameraConfig(
                    implementation=CameraImplementation.AVFOUNDATION,
                    image_size=(1280, 720),
                    camera_frame_id="satellite_camera_optical_frame",
                    avfoundation=AvFoundationConfig(calibration_name="satellite"),
                ),
            ),
        )

    if host_id == "macbook":
        return HostHardwareConfig(
            mac_sensors=True,
            microphone_card=MACBOOK_MIC,
            cameras=(
                CameraConfig(
                    implementation=CameraImplementation.AVFOUNDATION,
                    image_size=(1920, 1080),
                    camera_frame_id="desk_camera_optical_frame",
                    jpeg_quality=80,
                    # At the transport's 100 Hz clock this targets 1.5 Mbit per
                    # independent frame, about 22.5 Mbit/s at 15 fps
                    avfoundation=AvFoundationConfig(hevc_bit_rate=150_000_000),
                ),
            ),
        )

    if host_id == "nas":
        return HostHardwareConfig(
            cameras=(
                CameraConfig(
                    implementation=CameraImplementation.KINECT_V2,
                    publish_viridis=True,
                    publish_native_color=True,
                ),
            )
        )
    if host_id == "station":
        # The Adafruit PCA9548A mux address is fixed at 0x70 by the Raspberry
        # Pi device-tree overlay:
        #
        # dtoverlay=i2c-mux,pca9548,addr=0x70
        #
        # The PCA9548A is software-compatible with the TCA9548A and uses the
        # same Raspberry Pi pca9548 overlay.
        #
        # The controller-side STEMMA QT / Qwiic connection is wired to the
        # Raspberry Pi I2C1 header:
        #
        #   Qwiic red     -> pin 1, 3.3 V
        #   Qwiic blue    -> pin 3, GPIO2 / SDA1
        #   Qwiic yellow  -> pin 5, GPIO3 / SCL1
        #   Qwiic black   -> pin 9, GND
        #
        # Linux exposes each mux channel as a separate child I2C adapter.
        #
        # Discover the parent I2C bus, mux child adapters, and attached
        # devices:
        #
        #   i2cdetect -l
        #
        # Scan the parent Raspberry Pi I2C bus:
        #
        #   i2cdetect -y 1
        #
        # List mux child adapters and their channel IDs:
        #
        #   for dev in /sys/class/i2c-dev/i2c-*; do
        #     bus="${dev##*-}"
        #     printf "i2c-%-3s " "${bus}"
        #     cat "${dev}/name"
        #   done
        #
        # Scan every PCA9548A mux channel:
        #
        #   for dev in /sys/class/i2c-dev/i2c-*; do
        #     bus="${dev##*-}"
        #     name="$(cat "${dev}/name")"
        #
        #     case "${name}" in
        #       *mux*)
        #         echo "=== i2c-${bus}: ${name} ==="
        #         i2cdetect -y "${bus}"
        #         ;;
        #     esac
        #   done
        #
        # Expected topology on station:
        #
        #   /dev/i2c-1
        #     0x70  Adafruit PCA9548A mux, shown as UU when claimed by kernel
        #
        #   mux channel 1
        #     0x60  SparkFun ACS37800 power meter
        #
        #   mux channel 6
        #     0x60  SparkFun ACS37800 power meter
        #
        # The two ACS37800 boards share address 0x60, so they must remain on
        # separate mux channels.
        #
        # Meter IDs are assigned in increasing mux-channel order:
        #
        #   channel 1 -> power_meter_0
        #   channel 6 -> power_meter_1
        #
        return HostHardwareConfig(
            power_meter=PowerMeterConfig(
                publish_rate_hz=float(STATION_METER_HZ),
                mux_address=0x70,
                power_meter_address=0x60,
                power_meter_ids=("power_meter_0", "power_meter_1"),
                # SparkFun Power Meter ACS37800 (SEN-29259):
                # 2 MΩ from IP+/HI to VINP and 8.2 kΩ from VINP to grounded
                # VINN
                current_sense_range_amps=30.0,
                voltage_divider_resistance_ohms=2_000_000.0,
                voltage_sense_resistance_ohms=8_200.0,
                # crs_sns is checked against register 0x1B at startup; it does
                # not select the physical current range used for SI conversion
                expected_crs_sns=4,
                disconnect_after_failures=9,
                expected_inventory=tuple(value for bank in BANKS for value in bank),
                filter_length=3,
                rms_sample_count=1023,
            ),
            cameras=(
                station_camera(
                    int(os.getenv("OASIS_STATION_CAMERA_FPS", str(optics.DEFAULT_FPS)))
                ),
            ),
            mcu=MCUConfig(
                node_name="conductor",
                implementation=MCUImplementation.TELEMETRIX,
                serial_port="/dev/ttyACM0",
                reset_pwm_pin=STATION_MOTOR_PWM_PIN,
            ),
        )

    return HostHardwareConfig()
