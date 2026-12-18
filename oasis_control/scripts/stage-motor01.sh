#!/bin/bash
# Build a private Station control overlay. No upload, unit edits or restarts.
set -e
if [[ $# != 3 || $(hostname -s) != station ]]; then
    echo "On Station use $0 NEW_DIRECTORY CAMERA_CALIBRATION PYAV_DIRECTORY" >&2
    exit 2
fi
src=$(cd "$(dirname "$0")/.." && pwd)
cal=$(realpath -e "$2")
av=$(realpath -e "$3")
base="$HOME/Documents/oasis/ros-ws/oasis-lyrical/install"
root="$HOME/.local/state/oasis/motor01"
mkdir -m 700 "$1"
dest=$(realpath -e "$1")
[[ $dest =~ ^/[a-zA-Z0-9_./-]+$ ]]
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
source "$base/setup.bash"
cd "$dest"
colcon --log-base log build --base-paths "$src" "$src/../oasis_drivers_py" \
    --packages-select oasis_control oasis_drivers_py \
    --merge-install --build-base build --install-base "$dest/install"
mkdir -m 700 -p "$root"
mkdir cal
cp "$cal"/{full.jpg,tilted.jpg,intrinsics.json,registration.json} cal/
cp -R "$av" av
cat > bridge.bash <<EOF
source "$base/setup.bash"
source "$dest/install/local_setup.bash"
EOF
cat > 90-motor01-bridge.conf <<EOF
[Service]
Environment=OASIS_ENV=$dest/bridge.bash
EOF
cat > overlay.bash <<EOF
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
source "$dest/bridge.bash"
export PYTHONPATH="$dest/av:/usr/lib/python3/dist-packages:\$PYTHONPATH"
EOF
cat > 90-motor01.conf <<EOF
[Service]
Environment=OASIS_ENV=$dest/overlay.bash
Environment=OASIS_MOTOR01_DIR=$root
Nice=-5
CPUWeight=200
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
