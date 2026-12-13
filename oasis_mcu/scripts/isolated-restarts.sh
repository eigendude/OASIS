#!/usr/bin/env bash
################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Idle software checks only. Requires continuous physical isolation.
set -euo pipefail
umask 077
[[ $(hostname -s) == station && $EUID != 0 && $# == 1 ]] || exit 2
here=$(dirname "$(realpath "$0")")
probe=$here/../../oasis_control/integration/maintenance_probe.py
[[ -f $probe ]] || probe=$here/maintenance_probe.py
state=$HOME/.local/state/oasis/train-restart
exec 9>"$state/maintenance.lock"
flock -n 9
run=$(mktemp -d "$state/idle-XXXXXXXX")
exec > >(tee "$run/log") 2>&1
echo "Running $1 in $run"
control=oasis_control.service
drivers=oasis_drivers.service
boot=/proc/sys/kernel/random/boot_id

check() {
  systemctl is-active --quiet "$control"
  systemctl is-active --quiet "$drivers"
  python3 "$probe" latched "$run"
  local holders
  holders=$(sudo -n fuser /dev/ttyACM0 2>/dev/null)
  local pids
  read -ra pids <<<"$holders"
  [[ ${#pids[@]} == 1 ]]
  grep -Fq "/$drivers" "/proc/${pids[0]}/cgroup"
  grep -aq '/telemetrix_bridge' "/proc/${pids[0]}/cmdline"
}

case $1 in
  isolated-services)
    check
    for failure in orderly crash; do
      echo "$failure conductor"
      mapfile -t pids < <(pgrep -f '/conductor_manager_telemetrix --ros-args')
      [[ ${#pids[@]} == 1 ]]
      pid=${pids[0]}
      grep -Fq "/$control" "/proc/$pid/cgroup"
      # Restore the passive service even if the listener fails to attach
      trap 'sudo -n systemctl start oasis_control.service' EXIT
      if [[ $failure == crash ]]; then
        kill -KILL "$pid"
        sleep 1
      fi
      sudo -n systemctl stop "$control"
      [[ ! -d /proc/$pid ]]
      mkdir "$run/$failure"
      touch "$run/$failure/latched"
      python3 -u "$probe" startup "$run/$failure" &
      observer=$!
      for _ in {1..200}; do
        [[ -f $run/$failure/listening ]] && break
        kill -0 "$observer"
        sleep 0.1
      done
      [[ -f $run/$failure/listening ]]
      sudo -n systemctl start "$control"
      trap - EXIT
      wait "$observer"
      check
    done
    echo "Telemetrix service restart"
    sudo -n systemctl restart "$drivers"
    for _ in {1..60}; do
      sudo -n fuser -s /dev/ttyACM0 && break
      sleep 1
    done
    check
    ;;
  isolated-reboot)
    check
    systemctl is-enabled --quiet "$drivers"
    systemctl is-enabled --quiet "$control"
    cat "$boot" > "$state/isolated.boot"
    sync
    sudo -n systemctl reboot
    exit 0
    ;;
  after-reboot)
    [[ -s $state/isolated.boot && $(cat "$boot") != "$(cat "$state/isolated.boot")" ]]
    cat "$boot"
    check
    mv "$state/isolated.boot" "$run/previous.boot"
    ;;
  *) exit 2 ;;
esac
echo "PASS $1 software observations only"
