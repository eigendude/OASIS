################################################################################
#
#  Copyright (C) 2021-2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

import glob
import os
import xml.etree.ElementTree

import setuptools


# Colcon symlinks setup.py to an out-of-source build directory
SCRIPT_PATH = os.path.realpath(__file__)
SCRIPT_DIRECTORY = os.path.abspath(os.path.dirname(SCRIPT_PATH))
PACKAGE_MANIFEST = os.path.join(SCRIPT_DIRECTORY, "package.xml")

tree = xml.etree.ElementTree.parse(PACKAGE_MANIFEST)
root = tree.getroot()

PACKAGE_NAME: str = root.find("name").text  # type: ignore
SYSTEMD_FILES = sorted(glob.glob(os.path.join("config", "systemd", "*")))

setuptools.setup(
    name=PACKAGE_NAME,
    version=root.find("version").text,  # type: ignore
    author=root.find("author").text,  # type: ignore
    author_email=root.find("author").attrib["email"],  # type: ignore
    maintainer=root.find("maintainer").text,  # type: ignore
    maintainer_email=root.find("maintainer").attrib["email"],  # type: ignore
    description=root.find("description").text,  # type: ignore
    url=root.find("url").text,  # type: ignore
    license=root.find("license").text,  # type: ignore
    zip_safe=True,
    keywords=[
        "ROS",
    ],
    classifiers=[
        "Programming Language :: Python :: 3",
        "Programming Language :: Python :: 3.9",
        "Topic :: Scientific/Engineering",
        "Topic :: Scientific/Engineering :: Chemistry",
        "Topic :: Scientific/Engineering :: Physics",
    ],
    packages=setuptools.find_packages(exclude=["test"]),
    data_files=[
        # Ament resources
        (os.path.join("share", PACKAGE_NAME), ["package.xml"]),
        (
            os.path.join("share", "ament_index", "resource_index", "packages"),
            ["resource/" + PACKAGE_NAME],
        ),
        # Launch files
        (os.path.join("share", PACKAGE_NAME), ["launch/control_launch.py"]),
        # Systemd units
        (
            os.path.join("share", PACKAGE_NAME, "systemd"),
            SYSTEMD_FILES,
        ),
    ],
    install_requires=[
        "numpy",
        "setuptools",
    ],
    entry_points={
        "console_scripts": [
            "ahrs_speedometer = oasis_control.cli.ahrs_speedometer_cli:main",
            "conductor_manager_firmata = oasis_control.cli.conductor_manager_firmata_cli:main",
            "conductor_manager_telemetrix = oasis_control.cli.conductor_manager_telemetrix_cli:main",
            "demo_hud = oasis_control.nodes.demo_hud_node:main",
            "engine_manager = oasis_control.cli.engine_manager_cli:main",
            "engineer_manager = oasis_control.cli.engineer_manager_cli:main",
            "home_manager = oasis_control.cli.home_manager_cli:main",
            "lab_manager_firmata = oasis_control.cli.lab_manager_firmata_cli:main",
            "lab_manager_telemetrix = oasis_control.cli.lab_manager_telemetrix_cli:main",
            "leonardo_manager = oasis_control.cli.leonardo_manager_cli:main",
            "motor01 = oasis_control.cli.motor01_cli:main",
            "train_shadow = oasis_control.nodes.train_shadow:main",
            "train_hud_manager = oasis_control.cli.train_hud_cli:main",
            "zupt_detector = oasis_control.cli.zupt_detector_cli:main",
        ],
    },
)
