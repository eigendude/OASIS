#!/bin/bash
################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

set -euo pipefail

# No launchers exist yet. A stop during environment setup is a normal exit.
trap 'exit 0' INT TERM

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
source "${SCRIPT_DIR}/env_oasis.sh"

if [[ ! -r "${OASIS_INSTALL_DIRECTORY}/setup.bash" ]]; then
  echo "Missing OASIS install at ${OASIS_INSTALL_DIRECTORY}. Run ${SCRIPT_DIR}/build_oasis.sh" >&2
  exit 1
fi

set +u
source "${OASIS_INSTALL_DIRECTORY}/setup.bash"
set -u

for package in oasis_drivers_py oasis_control oasis_home oasis_msgs; do
  if ! ros2 pkg prefix "$package" >/dev/null; then
    echo "Missing ROS package $package. Run ${SCRIPT_DIR}/build_oasis.sh" >&2
    exit 1
  fi
done

drivers_pid=
control_pid=
perception_pid=
stop_requested=false

stop_launchers() {
  trap '' INT TERM
  local pid
  for pid in "$drivers_pid" "$control_pid" "$perception_pid"; do
    if [[ -n "$pid" ]]; then
      if [[ ${OASIS_SUPERVISED:-0} == 1 ]]; then
        kill -INT "$pid" 2>/dev/null || true
      else
        kill -INT -- "-$pid" 2>/dev/null || true
      fi
    fi
  done
  wait
}

check_exit_status() {
  local status=0
  wait "$2" || status=$?
  if (( status != 0 )); then
    echo "$1 launch failed with status $status" >&2
    exit "$status"
  fi
}

trap 'stop_requested=true' INT TERM
trap stop_launchers EXIT

# Each launcher maintains a latest symlink under its own log directory
log_root="${ROS_LOG_DIR:-${ROS_HOME:-${HOME}/.ros}/log}"

# Keep supervised jobs in the runner's group so the supervisor can drain it
# even if the runner is killed. Bash ignores INT in such background jobs.
launch_ros() {
  if [[ ${OASIS_SUPERVISED:-0} == 1 ]]; then
    exec python3 -c '
import os
import signal
import sys

signal.signal(signal.SIGINT, signal.SIG_DFL)
os.execvp("ros2", ["ros2", "launch", "--noninteractive", *sys.argv[1:]])
' "$@"
  fi
  exec ros2 launch "$@"
}

if [[ ${OASIS_SUPERVISED:-0} != 1 ]]; then
  set -m
fi
ROS_LOG_DIR="${log_root}/drivers" launch_ros oasis_drivers_py drivers_launch.py &
drivers_pid=$!
ROS_LOG_DIR="${log_root}/control" launch_ros oasis_control control_launch.py &
control_pid=$!
if [[ "$OSTYPE" == darwin* ]]; then
  ROS_LOG_DIR="${log_root}/perception" launch_ros oasis_perception_py perception_launch.py &
  perception_pid=$!
fi
set +m

# Bash 3.2 has no wait -n. An empty control launch may finish immediately.
while [[ "$stop_requested" == false ]]; do
  if [[ -n "$control_pid" ]] && ! kill -0 "$control_pid" 2>/dev/null; then
    check_exit_status oasis_control "$control_pid"
    control_pid=
  fi
  if [[ -n "$perception_pid" ]] && ! kill -0 "$perception_pid" 2>/dev/null; then
    check_exit_status oasis_perception_py "$perception_pid"
    perception_pid=
  fi
  if ! kill -0 "$drivers_pid" 2>/dev/null; then
    check_exit_status oasis_drivers_py "$drivers_pid"
    echo "Drivers exited unexpectedly" >&2
    exit 1
  fi
  sleep 0.5 || true
done

exit 0
