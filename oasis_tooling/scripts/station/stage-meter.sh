#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
# Attach the two tested meter libraries to a fresh, inactive Station overlay.
set -eo pipefail
[[ $(hostname -s) == station && $# == 2 ]] || exit 2
release=$(realpath -e "$1")
build=$(realpath -e "$2")
cd "$release"
test -x train
# A meter-only overlay cannot upgrade message types in the runtime.
test -r install/share/oasis_msgs/msg/PowerMeterV3.msg || {
  echo "Stage a complete PowerMeterV3 release before adding the component" >&2
  exit 1
}
sha256sum --quiet -c SHA256SUMS
index=install/share/ament_index/resource_index/rclcpp_components
test ! -e "$index/oasis_drivers_cpp"
for lib in libacs37800_power_meter_component.so libpower_meter_core.so; do
  test -f "$build/$lib"
  test ! -e "install/lib/$lib"
done
mkdir -p "$index"
echo 'OASIS::ROS::Acs37800PowerMeterNode;lib/libacs37800_power_meter_component.so' >"$index/oasis_drivers_cpp"
for lib in libacs37800_power_meter_component.so libpower_meter_core.so; do
  install -m 755 "$build/$lib" "install/lib/$lib"
done
# Only the telemetry unit sources this. Keep bridge and control unchanged.
cat >meter.bash <<EOF
source "$release/bridge.bash"
export LD_LIBRARY_PATH="$release/install/lib:\$LD_LIBRARY_PATH"
EOF
sed -i 's@/bridge.bash$@/meter.bash@' 90-station.conf
source ./meter.bash
ldd install/lib/libacs37800_power_meter_component.so | grep -F "=> $release/install/lib/libpower_meter_core.so "
find install cal av -type f ! -path '*/__pycache__/*' -print0 |
  LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS
sha256sum 90-*.conf *.bash status.py status_native record_native electrical train REVISION run-bridge >> SHA256SUMS
sha256sum --quiet -c SHA256SUMS
