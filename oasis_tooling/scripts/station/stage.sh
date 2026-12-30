#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
# Build a private Station control overlay. No upload, unit edits or restarts.
set -eo pipefail
if [[ ( $# != 3 && $# != 4 ) || $(hostname -s) != station ]]; then
    echo "On Station use $0 NEW_DIRECTORY CAMERA_CALIBRATION PYAV_DIRECTORY [CAMERA_FPS]" >&2
    exit 2
fi
scripts=$(cd "$(dirname "$0")" && pwd)
src=$(realpath -e "$scripts/../../../oasis_control")
source_root=$(dirname "$src")
if [[ -f "$source_root/REVISION" ]]; then
  revision=$(cat "$source_root/REVISION")
  (cd "$source_root"; sha256sum --quiet -c SOURCE.sha256)
else
  [[ -z $(git -C "$source_root" status --porcelain --untracked-files=no) ]]
  revision=$(git -C "$source_root" rev-parse HEAD)
fi
[[ $revision =~ ^[0-9a-f]{40}$ ]]
cal=$(realpath -e "$2")
av=$(realpath -e "$3")
ws="$HOME/Documents/oasis/ros-ws"
root="$HOME/.local/state/oasis/motor01"
mkdir -m 700 "$1"
dest=$(realpath -e "$1")
[[ $dest =~ ^/[a-zA-Z0-9_./-]+$ ]]
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
cd "$dest"
# A relocated colcon setup.bash can pull in its original build prefix
cat > underlay.bash <<EOF
unset COLCON_CURRENT_PREFIX AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export LD_LIBRARY_PATH="$ws/cv/install/lib"
source "$ws/ros2-desktop-lyrical/install/local_setup.bash"
source "$ws/oasis-depends-lyrical/install/local_setup.bash"
source "$ws/oasis-lyrical/install/local_setup.bash"
EOF
source ./underlay.bash
colcon --log-base log build --base-paths "$src" "$src/../oasis_msgs" "$src/../oasis_drivers_py" "$src/../oasis_perception_py" \
    --packages-select oasis_msgs oasis_control oasis_drivers_py oasis_perception_py \
    --merge-install --build-base build --install-base "$dest/install"

mkdir cal
cp "$cal"/{full.jpg,tilted.jpg,intrinsics.json,registration.json} cal/
cp -R "$av" av
cat > bridge.bash <<EOF
source "$dest/underlay.bash"
source "$dest/install/local_setup.bash"
EOF
uno=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_758303334383514071D1-if00
cat > run-bridge <<EOF
#!/bin/bash
set -e
source "$dest/bridge.bash"
exec python3 -m oasis_drivers.launch.fastdds "$dest/install/lib/oasis_drivers_py/telemetrix_bridge"
EOF
chmod 755 run-bridge
cat > 90-motor01-bridge.conf <<EOF
[Service]
Restart=always
RestartSec=3s
# Keep the bridge in system.slice, independent of the camera
Slice=system.slice
# Give the sole serial writer CPU time under concurrent camera and build load
Nice=-5
CPUWeight=800
FileDescriptorStoreMax=1
FileDescriptorStorePreserve=yes
NonBlocking=true
NotifyAccess=main
Environment=OASIS_ENV=$dest/bridge.bash
Environment=OASIS_UNO=$uno
ExecStart=
ExecStart=$dest/run-bridge
EOF
# Use the Python bindings from the same OpenCV build as the shared libraries
cv_python="$ws/cv/install/python"
cat > overlay.bash <<EOF
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
source "$dest/bridge.bash"
export PYTHONPATH="$dest/av:$cv_python:\$PYTHONPATH"
EOF
cat > 90-motor01.conf <<EOF
[Service]
Restart=always
RestartSec=3s
Environment=OASIS_ENV=$dest/overlay.bash
Environment=OASIS_STATION_DIR=$root
Environment=OASIS_TRAIN_ROUTES=$dest/routes/routes.json
# Give the conductor its own scheduling share alongside login sessions
# and system services. Keep the reader below the writer, bridge and meters.
Slice=oasiscontrol.slice
Nice=-10
CPUWeight=200
EOF
cat > 90-station.conf <<EOF
[Service]
Restart=always
RestartSec=3s
Environment=OASIS_ENV=$dest/bridge.bash
EOF
cp 90-station.conf 90-camera.conf
# Protect the two 30 Hz feeder reads from competing system services.
# This is a relative share, with no reservation or real-time scheduling
echo CPUWeight=800 >> 90-station.conf
cat >> 90-camera.conf <<EOF
NotifyAccess=all
WatchdogSec=45s
WatchdogSignal=SIGINT
TimeoutAbortSec=10s
EOF
source "$dest/overlay.bash"
# Only the camera drop-in selects acquisition. The observer and replay
# always use exposure clocks, even across releases with different rates.
if [[ $# == 4 ]]; then
  python3 -sBP -c 'from oasis_drivers.hardware.hosts import station_camera
import sys
station_camera(int(sys.argv[1]))' "$4"
  printf 'Environment=OASIS_STATION_CAMERA_FPS=%d\n' "$4" >>90-camera.conf
fi
test "$(ros2 pkg prefix oasis_msgs)" = "$dest/install"
test "$(ros2 pkg prefix oasis_control)" = "$dest/install"
test "$(ros2 pkg prefix oasis_drivers_py)" = "$dest/install"
python3 -B - "$cv_python" <<'PY'
import sys
import sysconfig
from pathlib import Path
import av
import cv2
import numpy
import oasis_control
import oasis_perception
from oasis_msgs.msg import PowerMeterV3
from oasis_control.nodes.station_service import StationService
from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_control.train.camera import Camera
assert PowerMeterV3.IRMS_Q16 == 3
for lib in (oasis_control, oasis_perception, cv2, av, numpy):
    print(lib.__file__)
for package in (oasis_control, oasis_perception):
    assert Path(package.__file__).is_relative_to(Path.cwd() / "install")
print("OpenCV", cv2.__version__, "NumPy", numpy.__version__)
if not Path(cv2.__file__).resolve().is_relative_to(Path(sys.argv[1]).resolve()):
    raise SystemExit("Expected the OASIS OpenCV Python bindings")
if not Path(numpy.__file__).resolve().is_relative_to(sysconfig.get_path("platlib")):
    raise SystemExit("Expected Station's pip NumPy installation")
# Incompatible bindings can import successfully but reject NumPy arrays
image: numpy.ndarray = numpy.zeros((16, 16), dtype=numpy.uint8)
cv2.GaussianBlur(image, (3, 3), 0)
cv2.matchTemplate(image, image[:8, :8], cv2.TM_CCOEFF_NORMED)
Camera(Path("cal"))
PY
printf '%s\n' "$revision" > REVISION
cp "$scripts/status.py" .
cc -std=c11 -Wall -Wextra -Werror -O2 "$scripts/status.c" -o status_native
prior=$(dirname "$av")
prior_src="$prior/.."
if [[ -d $prior_src/src/oasis_tooling/scripts/station/recorder ]]; then
  prior_src="$prior_src/src"
fi
if [[ -x $prior/record_native && -d $prior_src/oasis_tooling/scripts/station/recorder ]] &&
    diff -qr "$scripts/recorder" "$prior_src/oasis_tooling/scripts/station/recorder" &&
    (cd "$prior_src"; sha256sum -c --quiet SOURCE.sha256) &&
    (cd "$prior"; sha256sum -c --quiet SHA256SUMS); then
  cp "$prior/record_native" .
else
  cmake -S "$scripts/recorder" -B recorder-build -DCMAKE_BUILD_TYPE=Release
  cmake --build recorder-build -j1
  cp recorder-build/record_native .
fi
ldd ./record_native > recorder-libraries
if grep -q 'not found' recorder-libraries; then exit 1; fi
cat > electrical <<EOF
#!/bin/bash
set -e
source "$dest/overlay.bash"
export OASIS_STATION_DIR="$root" OASIS_STATION_READER="$dest/record_native"
exec python3 -m oasis_drivers.launch.fastdds /usr/bin/python3 -B -P -m oasis_control.cli.station_electrical "\$@"
EOF
# Passive calls use the installed socket protocol without sourcing ROS.
# Only a recorder launch needs the full ROS overlay and discovery policy.
# Resolve installed search paths once. Do not cache discovery configuration,
# credentials, dynamic permissions or a snapshot of the staging shell.
for key in PYTHONNOUSERSITE OPENBLAS_NUM_THREADS PYTHONPATH LD_LIBRARY_PATH \
           AMENT_PREFIX_PATH ROS_VERSION ROS_PYTHON_VERSION ROS_DISTRO; do
    printf 'export %s=%q\n' "$key" "${!key}"
done > recorder.bash
cat > train <<EOF
#!/bin/bash
set -eu
export OASIS_STATION_DIR="$root" OASIS_STATION_READER="$dest/record_native"
export OASIS_TRAIN_ROUTES="$dest/routes/routes.json"
case "\${1:-}" in
  status) exec "$dest/status_native" "$root" ;;
  lap|laps|observe)
    for option in "\$@"; do
      if [[ \$option == --research ]]; then
        source "$dest/recorder.bash"
        exec /usr/bin/python3 -sBP -m oasis_control.cli.train "\$@"
      fi
    done
    ;;&
  *) export PYTHONPATH="$dest/install/lib/python$(python3 -c 'import sys; print("%d.%d"%sys.version_info[:2])')/site-packages" ;;
esac
exec /usr/bin/python3 -sBPS -m oasis_control.cli.train "\$@"
EOF
chmod 755 train electrical
./train --help
./electrical --help
find install cal av -type f ! -path '*/__pycache__/*' -print0 |
  LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS
sha256sum 90-*.conf *.bash status.py status_native record_native electrical train REVISION run-bridge >> SHA256SUMS
