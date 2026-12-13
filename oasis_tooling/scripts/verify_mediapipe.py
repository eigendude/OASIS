################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

"""Check the installed MediaPipe wheel and C++ adapter in separate processes."""

import ctypes
import os
import sys
from importlib.metadata import version
from pathlib import Path


def verify_python() -> None:
    import cv2
    import mediapipe as mp
    from mediapipe.tasks.python.core.mediapipe_c_bindings import load_raw_library

    opencv: Path = Path(os.environ["OPENCV_PYTHON_INSTALL_DIR"]).resolve()
    if not Path(cv2.__file__).resolve().is_relative_to(opencv):
        sys.exit(f"Unexpected OpenCV module: {cv2.__file__}")
    installed: str = version("mediapipe")
    if installed != os.environ["MEDIAPIPE_VERSION"]:
        sys.exit(f"Unexpected MediaPipe version: {installed}")

    load_raw_library()
    print("MediaPipe", installed, mp.__file__)


def verify_cpp(library: Path, models: Path) -> None:
    adapter: ctypes.CDLL = ctypes.CDLL(str(library))
    adapter.OasisMpCreate.argtypes = [
        ctypes.c_char_p,
        ctypes.c_char_p,
        ctypes.c_char_p,
        ctypes.c_int,
        ctypes.c_bool,
    ]
    adapter.OasisMpCreate.restype = ctypes.c_void_p
    adapter.OasisMpDestroy.argtypes = [ctypes.c_void_p]
    adapter.OasisMpDestroy.restype = None

    paths: list[bytes] = [
        os.fsencode(models / f"{part}_landmarker.task")
        for part in ("pose", "face", "hand")
    ]
    detector: int | None = adapter.OasisMpCreate(*paths, 1, False)
    if not detector:
        sys.exit("Cannot load MediaPipe pose, face and hand models")
    adapter.OasisMpDestroy(detector)
    print("MediaPipe C++ landmarkers loaded")


if __name__ == "__main__":
    match sys.argv[1:]:
        case ["python"]:
            verify_python()
        case ["cpp", library, models]:
            verify_cpp(Path(library), Path(models))
        case _:
            sys.exit("Usage: verify_mediapipe.py python | cpp LIBRARY MODEL_DIRECTORY")
