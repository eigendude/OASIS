#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
#
# Station local replacement. The fallback is another installed release with
# the same retained-tty contract. Never fall back to a serial-opening bridge.
set -eo pipefail
[[ $(hostname -s) == station && $(id -un) == ubuntu && $# == 3 ]] || {
  echo "On Station: $0 traction|control|camera|telemetry|all RELEASE FALLBACK" >&2
  exit 2
}
scripts=$(cd "$(dirname "$0")" && pwd)
scope=$1
next=$(realpath -e "$2")
prior=$(realpath -e "$3")
run=$HOME/.local/state/oasis/motor01
etc=/etc/systemd/system
control=oasis_control.service
bridge=oasis_drivers@bridge.service
camera=oasis_drivers@camera.service
telemetry=oasis_drivers.service
uno=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_758303334383514071D1-if00
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$HOME/Documents/oasis/ros-ws/cv/install/lib
cd /
ws=$HOME/Documents/oasis/ros-ws
exec 9>"$HOME/.local/state/oasis/station.lock"
flock -n 9
case "$scope" in
  traction) units=("$bridge" "$control");;
  control) units=("$control");;
  camera) units=("$camera");;
  telemetry) units=("$telemetry");;
  all) units=("$telemetry" "$camera" "$bridge" "$control");;
  *) exit 2;;
esac
system() { sudo -n systemctl "$@"; }
has() { [[ " ${units[*]} " == *" $1 "* ]]; }
health() {
  (source "$1/bridge.bash"; timeout 60 python3 -B "$scripts/health.py" "$2")
}
stored() {
  [[ $(systemctl show "$bridge" --value -p NFileDescriptorStore) == 1 ]] &&
    sudo -n systemd-analyze fdstore "$bridge" | grep -F "$(realpath -e "$uno")"
}
owners() {
  local pids
  pids=$(sudo -n fuser "$uno" 2>/dev/null || :)
  # PID 1 holds a passive reference and never reads or writes frames
  printf '%s\n' $pids | awk 'NF && $1!=1 { print $1 }'
}
verify() {
  local unit=$1 release=$2 process=$3 group pid env expected
  systemctl is-active --quiet "$unit"
  group=$(systemctl show "$unit" --value -p ControlGroup)
  [[ -n $group ]]
  expected="$release/install/lib/$process"
  if [[ -n ${4:-} ]]; then
    expected="$ws/ros2-desktop-lyrical/install/lib/rclcpp_components/component_container"
  fi
  for pid in $(cat "/sys/fs/cgroup$group/cgroup.procs"); do
    if tr '\0' '\n' <"/proc/$pid/cmdline" | grep -Fx "$expected"; then
      env=$(sudo -n cat "/proc/$pid/environ" | tr '\0' '\n')
      grep -Fx "RMW_IMPLEMENTATION=rmw_fastrtps_cpp" <<<"$env"
      grep -F "AMENT_PREFIX_PATH=$release/install:" <<<"$env"
      grep -F "$release/install/lib/python" <<<"$env"
      if [[ -n ${4:-} ]]; then
        # procfs shows the resolved target of the current install symlink
        local library="$ws/$4"
        if [[ $process == camera && -f $release/install/lib/libcamera_component.so ]]; then
          # Confirm the exact release-local component was loaded. A base
          # workspace fallback would silently omit the encoder fix.
          library="$release/install/lib/libcamera_component.so"
        fi
        if [[ $process == meter && -f $release/meter.bash ]]; then
          library="$release/install/lib/${4##*/}"
          sudo -n cat "/proc/$pid/maps" | grep -F " $release/install/lib/libpower_meter_core.so" | sed -n 1p
        fi
        sudo -n cat "/proc/$pid/maps" | grep -F " $(realpath -e "$library")" | sed -n 1p
      fi
      return
    fi
  done
  echo "$unit missing $process" >&2
  return 1
}
# Validate both prefixes before changing any units
for prefix in "$next" "$prior"; do
  [[ $prefix =~ ^/[a-zA-Z0-9_./-]+$ ]]
  test -x "$prefix/run-bridge"
  test -r "$prefix/overlay.bash"
  grep -Fx "ExecStart=$prefix/run-bridge" "$prefix/90-motor01-bridge.conf"
  grep -Fx "Environment=OASIS_UNO=$uno" "$prefix/90-motor01-bridge.conf"
  (cd "$prefix"; sha256sum --quiet -c SHA256SUMS)
  # Older releases that source a relocated setup can import stale overlays
  (source "$prefix/bridge.bash"
   [[ $AMENT_PREFIX_PATH == "$prefix/install:$ws/oasis-lyrical/install:$ws/oasis-depends-lyrical/install:$ws/ros2-desktop-lyrical/install" ]])
done
# Bind both camera activation and manual rollback to the release still
# installed under this lock. A later deployment owns its own fallback.
if [[ $scope == camera ]]; then
  previous="$prior/90-camera.conf"
  if [[ ! -f $previous ]]; then previous="$prior/90-station.conf"; fi
  cmp "$previous" "$etc/$camera.d/90-station.conf" &&
    systemctl show "$camera" -p Environment --value |
      tr ' ' '\n' | grep -Fxq "OASIS_ENV=$prior/bridge.bash" || {
        echo "Camera predecessor changed. Leaving installation intact." >&2
        exit 75
      }
fi
# Use the same predecessor check for a control-only switch in either
# direction. Check the manager and on-disk file under station.lock.
if [[ $scope == control ]]; then
  cmp "$prior/90-motor01.conf" "$etc/$control.d/90-motor01.conf" &&
    systemctl show "$control" -p Environment --value |
      tr ' ' '\n' | grep -Fxq "OASIS_ENV=$prior/overlay.bash" || {
        echo "Control predecessor changed. Leaving installation intact." >&2
        exit 75
      }
fi
# Check the new network policy before any stop. Keep the health probe on
# this profile even when rolling back to a release without the helper.
if [[ -z ${FASTRTPS_DEFAULT_PROFILES_FILE:-} ]]; then
  FASTDDS_DEFAULT_PROFILES_FILE=$(source "$next/bridge.bash"; python3 -m oasis_drivers.launch.fastdds)
  export FASTDDS_DEFAULT_PROFILES_FILE
fi
# Serialize with install and uninstall. Reject old environment overrides
for unit in "${units[@]}"; do
  for path in $(systemctl show --value -p DropInPaths "$unit"); do
    case ${path##*/} in
      90-oasis-fastdds-registration.conf|override.conf|95-split-launch.conf|90-motor01*.conf|90-station.conf|95-uno-boot.conf) ;;
      *) echo "Unmanaged override $path" >&2; exit 1;;
    esac
  done
done
backup=$(mktemp -d "$HOME/.local/state/oasis/motor01/replacement.XXXXXXXX")
date -Ins | tee "$backup/start"
systemctl cat "${units[@]}" >"$backup/before"
for unit in "${units[@]}"; do
  systemctl is-active --quiet "$unit" || { echo "Preserving stop of $unit"; exit 1; }
done
if systemctl is-active --quiet "$control"; then
  python3 -I "$scripts/status.py" "$run" | tee "$backup/status"
  # Completed objectives retain their outcome in status after release.
  # Check the whole demand value. A text prefix also matches 0.05.
  python3 -I - "$backup/status" <<'PYTHON'
import json
import sys

with open(sys.argv[1]) as stream:
    state = json.load(stream)
terminal = {"idle", "hold", "parked", "stopped", "observed", "observation stopped"}
if state["phase"] not in terminal or state["duty"] != 0 or any(
    state.get(k) for k in ("audio","manual_owner","autonomous","pending","preparing","park","cruise","child","fault")
) or state["programmed"] != 0 or abs(state["volts"]) > 0.05 or not state["endpoint"]:
    sys.exit("Station has an active owner, demand or capture")
PYTHON
fi
if has "$control"; then
  if [[ ! -e $run/cal ]]; then cp -R "$next/cal" "$run/cal"; fi
  # Only a control-only replacement can change camera calibration.
  # Refuse to overwrite operator edits outside the release pair.
  if [[ $scope != control ]]; then
    diff -qr "$next/cal" "$run/cal"
    diff -qr "$prior/cal" "$run/cal"
  elif ! diff -qr "$prior/cal" "$run/cal" >/dev/null; then
    diff -qr "$next/cal" "$run/cal"
  fi
  if systemctl is-active --quiet "$control"; then
    health "$next" all | tee "$backup/idle"
    if grep -Fx 'estop True' "$backup/idle"; then touch "$run/estop"; fi
  fi
fi
apply() {
  local release=$1 unit conf base package
  echo "$(date -Ins) activating $scope from $release"
  for unit in "${units[@]}"; do
    package=oasis_drivers_py
    base=$unit
    case $unit in
      "$bridge") base=oasis_drivers@.service; conf=90-motor01-bridge.conf;;
      "$control") package=oasis_control; conf=90-motor01.conf;;
      "$camera") base=oasis_drivers@.service; conf=90-station.conf;;
      "$telemetry") conf=90-station.conf;;
    esac
    sed 's/@ROS2_DISTRO@/lyrical/g' "$release/install/share/$package/systemd/$base" >"$backup/$base"
    if ! cmp -s "$backup/$base" "$etc/$base"; then
      sudo -n install -m644 "$backup/$base" "$etc/$base"
    fi
    # Keep the same destination when rolling back to pre-watchdog units
    if [[ $unit == "$camera" && -f $release/90-camera.conf ]]; then
      sudo -n install -Dm644 "$release/90-camera.conf" "$etc/$unit.d/$conf"
    else
      sudo -n install -Dm644 "$release/$conf" "$etc/$unit.d/$conf"
    fi
  done
  system daemon-reload
  for unit in "${units[@]}"; do
    systemctl show "$unit" -p Environment --value | grep -F "OASIS_ENV=$release/"
  done
  if has "$bridge"; then
    # A live target reference keeps the inactive unit and its fd store
    # loaded across explicit stops. Preserve an installed boot dependency
    if [[ ! -L $etc/multi-user.target.wants/$bridge && ! -L /run/systemd/system/multi-user.target.wants/$bridge ]]; then
      system enable --runtime "$bridge"
    fi
    if ! stored; then
      sudo -n python3 -I "$scripts/retain.py"
      for i in {1..20}; do if stored; then break; fi; sleep .1; done
      stored
    fi
  fi
  if has "$control"; then
    if [[ $release == "$next" ]]; then python3 -I "$scripts/status.py" "$run" --idle; fi
    system stop "$control"
    # Switch complete calibration directories only while the reader is
    # stopped. The same step restores the prior files on rollback.
    if [[ $scope == control ]] && ! diff -qr "$release/cal" "$run/cal" >/dev/null; then
      local staging
      staging=$(mktemp -d "$backup/cal.XXXXXXXX")
      cp -R "$release/cal" "$staging/new"
      diff -qr "$release/cal" "$staging/new"
      if [[ -e $run/cal ]]; then mv "$run/cal" "$staging/previous"; fi
      mv "$staging/new" "$run/cal"
      diff -qr "$release/cal" "$run/cal"
    fi
  fi
  if has "$bridge"; then
    system stop "$bridge"
    stored
    [[ -z $(owners) ]]
  fi
  for unit in "${units[@]}"; do
    if systemctl is-failed --quiet "$unit"; then system reset-failed "$unit"; fi
    system restart "$unit"
    case $unit in
      "$bridge")
        health "$release" bridge
        stored
        [[ $(owners) == "$(systemctl show --value -p MainPID "$bridge")" ]]
        verify "$unit" "$release" oasis_drivers_py/telemetrix_bridge;;
      "$control")
        # Let service discovery and the startup configuration replies complete
        # before adding a second ROS participant. Never extend a command lease
        for i in {1..90}; do
          if python3 -I "$scripts/status.py" "$run" >"$backup/starting" 2>>"$backup/startup.log"; then
            break
          fi
          sleep 1
        done
        test -s "$backup/starting"
        health "$release" all
        verify "$unit" "$release" oasis_control/conductor_manager_telemetrix
        ready=false
        for i in {1..20}; do
          python3 -I "$scripts/status.py" "$run" >"$backup/status" || { sleep 1; continue; }
          if python3 -I - "$backup/status" "$backup/starting" <<'PYTHON'
import json
import sys
current, first = (json.load(open(path)) for path in sys.argv[1:])
view = current["view"]
if not (
    current["observer"] and current["sources_ready"]
    and view.get("pipeline_valid", True)
    and view.get("ns", 0) > first["view"].get("ns", 0)
    and current.get("camera_progress_ns", 1) > first.get("camera_progress_ns", 0)
):
    sys.exit(1)
PYTHON
          then ready=true; break; fi
          sleep 1
        done
        cat "$backup/status"
        [[ $ready == true ]]
        grep -F '"phase": "idle"' "$backup/status"
        grep -F '"endpoint": true' "$backup/status"
        grep -F '"fault": ""' "$backup/status"
        python3 -I "$scripts/status.py" "$run" --idle
        stored
        [[ $(owners) == "$(systemctl show --value -p MainPID "$bridge")" ]];;
      "$camera")
        health "$release" camera
        verify "$unit" "$release" camera oasis-depends-lyrical/install/lib/libcamera_component.so;;
      "$telemetry")
        health "$release" telemetry
        if grep -q '^CPUWeight=' "$release/90-station.conf"; then
          systemctl show "$unit" -p CPUWeight | grep -Fx -f "$release/90-station.conf"
        fi
        verify "$unit" "$release" oasis_drivers_py/system_monitor
        verify "$unit" "$release" meter oasis-lyrical/install/lib/libacs37800_power_meter_component.so;;
    esac
    systemctl show "$unit" -p Environment --value | grep -F "OASIS_ENV=$release/"
  done
  systemctl cat "${units[@]}" >"$backup/after"
  date -Ins | tee "$backup/end"
}
rollback() {
  trap - ERR
  echo "Replacement failed. Restoring $prior" >&2
  trap 'if has "$control"; then system stop "$control"; fi' ERR
  (apply "$prior")
  exit 1
}
trap rollback ERR
(apply "$next")
trap - ERR
