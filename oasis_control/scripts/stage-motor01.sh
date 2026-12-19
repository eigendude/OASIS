#!/bin/bash
# Build a private Station control overlay. No upload, unit edits or restarts.
set -eo pipefail
if [[ $# != 3 || $(hostname -s) != station ]]; then
    echo "On Station use $0 NEW_DIRECTORY CAMERA_CALIBRATION PYAV_DIRECTORY" >&2
    exit 2
fi
src=$(cd "$(dirname "$0")/.." && pwd)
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
colcon --log-base log build --base-paths "$src" "$src/../oasis_drivers_py" \
    --packages-select oasis_control oasis_drivers_py \
    --merge-install --build-base build --install-base "$dest/install"
mkdir -m 700 -p "$root"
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
exec "$dest/install/lib/oasis_drivers_py/telemetrix_bridge"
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
cat > overlay.bash <<EOF
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
source "$dest/bridge.bash"
export PYTHONPATH="$dest/av:/usr/lib/python3/dist-packages:\$PYTHONPATH"
EOF
cat > 90-motor01.conf <<EOF
[Service]
Restart=always
RestartSec=3s
Environment=OASIS_ENV=$dest/overlay.bash
Environment=OASIS_MOTOR01_DIR=$root
# Give the conductor its own scheduling share alongside login sessions
# and system services. The camera reader still runs at normal priority.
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
# Protect the two 10 Hz feeder reads from competing system services.
# This is a relative share, with no reservation or real-time scheduling
echo CPUWeight=800 >> 90-station.conf
cat >> 90-camera.conf <<EOF
NotifyAccess=all
WatchdogSec=45s
WatchdogSignal=SIGINT
TimeoutAbortSec=10s
EOF
source "$dest/overlay.bash"
test "$(ros2 pkg prefix oasis_control)" = "$dest/install"
test "$(ros2 pkg prefix oasis_drivers_py)" = "$dest/install"
python3 -B - <<'PY'
from pathlib import Path
import av
import cv2
import numpy
import oasis_control
import oasis_perception
from oasis_control.nodes.motor01 import StationRun
from oasis_control.nodes.conductor_manager_telemetrix_node import ConductorManagerNode
from oasis_control.train.camera import Camera
for lib in (oasis_control, oasis_perception, cv2, av, numpy):
    print(lib.__file__)
assert Path(oasis_control.__file__).is_relative_to(Path.cwd() / "install")
Camera(Path("cal"))
PY
cli=$(python3 -B -c 'import oasis_control.cli.motor01_cli as c; print(c.__file__)')
cat > motor01 <<EOF
#!/bin/bash
set -e
exec /usr/bin/python3 -I "$cli" "\$@"
EOF
chmod 755 motor01
./motor01 --help
find install cal av -type f ! -path '*/__pycache__/*' -print0 |
  LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS
sha256sum 90-*.conf *.bash motor01 run-bridge >> SHA256SUMS
