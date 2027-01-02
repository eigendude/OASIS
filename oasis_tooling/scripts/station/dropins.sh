#!/bin/bash
# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
#
# Default kit/entry.sh for already staged releases. Only switch reviewed
# drop-ins. No edits to calibration, boot policy, packages or live worktrees.
set -euo pipefail
umask 077
id=$1 direction=$2 phase=$3
[[ $id =~ ^[a-f0-9]{32}$ && $(hostname -s) == station && $(id -un) == ubuntu ]]
[[ $(pwd -P) == "$HOME/.local/state/oasis/2l27/$id" ]]
grep -Fxq "0::/system.slice/oasis-recovery-$id.service" /proc/self/cgroup
[[ /proc/$$/fd/9 -ef ../../station.lock ]]
cmp local-claim ../../station-incomplete
[[ $phase == prepare || $phase == install ]]
[[ $direction == forward || $direction == inverse ]]
etc=/etc/systemd/system
declare -A paths=(
  [control]=oasis_control.service.d/90-motor01.conf
  [bridge]=oasis_drivers@bridge.service.d/90-motor01-bridge.conf
  [camera]=oasis_drivers@camera.service.d/90-station.conf
  [telemetry]=oasis_drivers.service.d/90-station.conf
  [gpu]=oasis_gpu.service.d/90-station.conf
)
# A dependency may be cycled without having its own file replaced
seen=0
mapfile -t plan <kit/plan
if [[ -f kit/forward.boot || -f kit/inverse.boot ]]; then
  # A cold-start interlock only runs on a future ExecCondition. A sealed
  # retained-bridge witness lets this file be installed without cycling
  # the live USB owner. The guard verifies it through both directions.
  if ! grep -Fxq bridge kit/plan; then
    grep -Fxq control kit/plan
    read -r pid invocation fd <guard/retained-bridge
    [[ $pid =~ ^[1-9][0-9]*$ && $invocation =~ ^[0-9a-f]{32}$ && $fd =~ ^[0-9]+$ ]]
    unit=oasis_drivers@bridge.service
    [[ $(systemctl show --value -p MainPID "$unit") == "$pid" ]]
    [[ $(systemctl show --value -p InvocationID "$unit") == "$invocation" ]]
    [[ /proc/$pid/fd/$fd -ef /dev/ttyACM0 ]]
    [[ $(systemctl show --value -p NFileDescriptorStore "$unit") == 1 ]]
  fi
  plan+=(boot)
fi
shopt -s nullglob
for f in kit/{forward,inverse}.*; do
  [[ " ${plan[*]} " == *" ${f#*.} "* ]] || exit 1
done
for role in "${plan[@]}"; do
  next=kit/forward.$role
  prior=kit/inverse.$role
  if [[ ! -e $next && ! -e $prior ]]; then continue; fi
  ((++seen))
  if [[ $role == boot ]]; then
    file=/usr/local/libexec/oasis/boot.py
  else
    file=$etc/${paths[$role]}
  fi
  [[ -f $file && $(realpath -e "$file") == "$file" &&
     $(stat -c '%u %g %a %h' "$file") == '0 0 644 1' ]]
  [[ -s $next && -s $prior && ! -L $prior && ! -L $next ]]
  if [[ $phase == prepare ]]; then
    cmp "$prior" "$file"
    continue
  fi
  if [[ $direction == inverse ]]; then
    if cmp -s "$prior" "$file"; then continue; fi
    src=$prior before=$next
  else
    src=$next before=$prior
  fi
  cmp "$before" "$file"
  stage=$(sudo -n mktemp "$file.stage.XXXXXXXX")
  trap 'sudo -n rm -f -- "$stage"' EXIT
  sudo -n install -o root -g root -m 0644 "$src" "$stage"
  cmp "$stage" "$src"
  sync -d "$stage"
  cmp "$before" "$file"
  sudo -n mv -T "$stage" "$file"
  trap - EXIT
  sync "$(dirname "$file")"
  cmp "$src" "$file"
done
(( seen > 0 ))
