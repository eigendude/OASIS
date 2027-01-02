#!/bin/bash
# Copyright (C) 2026-2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
#
# Station-only coordinated downtime. The versioned kit implements the
# release-specific file switch and the guard owns independent evidence.
# Neither a cached controller reply nor the B file is proof of isolation.
set -euo pipefail
umask 077
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
unset PYTHONPATH PYTHONHOME BASH_ENV
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
state=$HOME/.local/state/oasis
bridge=oasis_drivers@bridge.service
control=oasis_control.service
camera=oasis_drivers@camera.service
telemetry=oasis_drivers.service
gpu=oasis_gpu.service
uno=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_758303334383514071D1-if00
stop_file=$state/motor01/estop
clock() { /usr/bin/python3 -IB -c 'import time; print(time.monotonic_ns())'; }
identity() { stat -c '%d %i %y' "$stop_file"; }
retained() {
  [[ $(systemctl show "$bridge" --value -p NFileDescriptorStore) == 1 ]]
  [[ $(systemctl show "$bridge" --value -p FileDescriptorStorePreserve) == yes ]]
  [[ -L /etc/systemd/system/multi-user.target.wants/$bridge ||
     -L /run/systemd/system/multi-user.target.wants/$bridge ]]
  sudo -n systemd-analyze fdstore "$bridge" | grep -F -- "$(realpath -e "$uno")"
}
owners() {
  local pids
  pids=$(sudo -n fuser "$uno" 2>/dev/null)
  [[ " $pids " =~ [[:space:]]1[[:space:]] ]]
  printf '%s\n' $pids | awk 'NF && $1!=1 { print $1 }'
}
# A release can select any affected subset under all. Dependencies cannot
# be omitted when the bridge, either meter or the acquisition reader stops.
plan() {
  local role
  declare -gA units=()
  while IFS= read -r role || [[ -n $role ]]; do
    [[ $role =~ ^[a-z]+$ && -z ${units[$role]+x} ]] || return 1
    case $role in
      control|bridge|camera|telemetry|gpu) units[$role]=${!role} ;;
      *) return 1 ;;
    esac
  done <kit/plan
  (( ${#units[@]} > 0 )) || return 1
  if has bridge || has telemetry; then has control || return 1; fi
  # A stop propagates through PartOf even if the child never appears in
  # Requires or Wants. Never implicitly acquire a stopped operator service.
  if has telemetry; then
    local children
    children=$(systemctl show -p ConsistsOf --value "$telemetry")
    if [[ -n $children ]]; then
      [[ $children == "$gpu" ]] || return 1
      if ! has gpu; then
        # A reviewed inverse may have to restore an implicit predecessor
        [[ -s guard/recover && -s guard/restore-gpu &&
           $(cat guard/restore-gpu) == "$gpu" ]] || return 1
        units[gpu]=$gpu
      fi
    fi
  fi
  case $scope in
    all) ;;
    control|conductor) has control && (( ${#units[@]} == 1 )) ;;
    camera|optical) has camera && (( ${#units[@]} == 1 )) ;;
    traction|bridge) has control && has bridge && (( ${#units[@]} == 2 )) ;;
    telemetry|monitor) has telemetry && has control && ! has bridge && ! has camera ;;
    gpu) has gpu && (( ${#units[@]} == 1 )) ;;
    drivers) ! has gpu ;;
    *) return 1 ;;
  esac
}
has() { [[ -n ${units[$1]+x} ]]; }
check() {
  [[ $(cat /proc/sys/kernel/random/boot_id) == "$boot" ]]
  [[ -f $stop_file && ! -L $stop_file && $(identity) == "$latch" ]]
  cmp local-claim "$state/station-incomplete"
  [[ ! -e $state/motor01/operation.pending && ! -e $state/motor01/resident-current.json ]]
  if ! has gpu; then systemctl is-active --quiet "$gpu"; fi
  # The sealed verifier must authenticate the live guardian and fresh
  # phase-appropriate evidence, including any physical isolation witness.
  kill -0 "$OASIS_WORKER_PARENT"
  kill -0 "$OASIS_OBSERVER_PID"
  /bin/bash guard/check.sh "$id" "$direction" "$@"
  kill -0 "$OASIS_OBSERVER_PID"
}
publish() { /bin/bash kit/entry.sh "$id" "$direction" "$@"; }
change() {
  local role=$1 op=$2 unit=${units[$1]}
  if [[ $op == stop ]]; then
    if [[ $role == bridge ]]; then retained; fi
    check before-stop "$role"
    sudo -n systemctl --job-mode=fail stop "$unit"
    [[ $(systemctl show -p MainPID --value "$unit") == 0 ]]
    case "$(systemctl show -p ActiveState --value "$unit")" in
      inactive|failed) ;;
      *) return 1 ;;
    esac
    if [[ $role == bridge ]]; then
      retained
      local writers
      writers=$(owners)
      [[ -z $writers ]]
    fi
    check stopped "$role"
  else
    if [[ $role == bridge ]]; then retained; fi
    # Readiness is a consumer rendezvous, never a requirement that an
    # intentionally stopped camera already have a fresh frame.
    if [[ $role == camera ]]; then check reader "$role"; fi
    check before-start "$role"
    sudo -n systemctl --job-mode=fail start "$unit"
    systemctl is-active --quiet "$unit"
    if [[ $role == bridge ]]; then
      retained
      local pid
      pid=$(systemctl show -p MainPID --value "$unit")
      [[ $pid =~ ^[1-9][0-9]*$ ]]
      # Type=simple reports active before the new process adopts its fd.
      # PID 1 must retain the very same device throughout the bounded wait.
      local until=$((SECONDS+20)) observed
      while :; do
        observed=$(owners)
        [[ $(systemctl show -p MainPID --value "$unit") == "$pid" ]]
        if [[ $observed == "$pid" ]]; then break; fi
        # A shell launcher can pass inherited fd 3 to its own helpers
        # before the final exec. Never admit more than one holder. Only
        # await an in-group handoff, abort on a foreign process.
        local child
        for child in $observed; do
          [[ $child =~ ^[1-9][0-9]*$ ]]
          if [[ -d /proc/$child ]]; then
            grep -Fxq "0::/system.slice/$bridge" "/proc/$child/cgroup" || [[ ! -d /proc/$child ]]
          fi
        done
        (( SECONDS < until ))
        sleep .2
      done
    fi
    check started "$role"
  fi
}
switch() {
  local role
  check admission
  if [[ $direction == forward ]]; then
    [[ ! -e guard/resume ]]
    for role in "${!units[@]}"; do
      # A stopped unit can only be recovered under an explicit, independently
      # proven predecessor. Never turn an operator stop into a restart.
      if ! systemctl is-active --quiet "${units[$role]}"; then
        check owned-stop "$role"
      fi
    done
  fi
  if has control; then
    check independent-inhibition
  fi
  retained
  if [[ $direction == forward ]]; then
    local writer
    writer=$(owners)
    [[ $writer =~ ^[1-9][0-9]*$ && $writer == "$(systemctl show -p MainPID --value "$bridge")" ]]
    # Save all old state and validate both staged releases before mutation
    publish prepare
    check prepared
    check before-outage
    : >dirty
    sync -d dirty
    sync .
  else
    check rollback-ownership
  fi
  if [[ -e guard/resume ]]; then
    # A sealed inverse-only repair can finish a partial startup without
    # cycling already restored services. Verify every original file first.
    [[ $direction == inverse && -s guard/recover && $(cat guard/action) == recover ]]
    publish prepare
    check resume
    for role in telemetry gpu bridge control camera; do
      has "$role" || continue
      if systemctl is-active --quiet "${units[$role]}"; then
        check retained "$role"
      else
        check owned-stop "$role"
        change "$role" start
      fi
    done
  else
    for role in control bridge camera telemetry gpu; do
      if has "$role"; then change "$role" stop; fi
    done
    check offline
    publish install
    sudo -n systemctl daemon-reload
    retained
    check installed
    for role in telemetry gpu bridge control camera; do
      if has "$role"; then change "$role" start; fi
    done
  fi
  # Early process startup does not establish fresh service health
  check continuity
  check identities
  check postflight >".post-$direction"
  [[ -s .post-$direction ]]
  mv -T ".post-$direction" postflight16
}
# The recovery unit owns station.lock until the writer has gone. The
# monitor is an independently reviewed Station-local process. On loss the
# worker stops and the inverse must establish fresh authority of its own.
run_phase() {
  local limit=$1 rc
  timeout -k 2s "${limit}s" /bin/bash guard/monitor.sh "$id" "$direction" \
    >"monitor-$direction.log" 2>&1 &
  local observer=$!
  export OASIS_OBSERVER_PID=$observer
  timeout -k 2s "$((limit-5))s" /bin/bash kit/outage.sh worker "$id" "$k" "$g" "$end" \
    >"worker-$direction.log" 2>&1 &
  local worker=$!
  local exited
  wait -n -p exited "$observer" "$worker"
  rc=$?
  if [[ ${exited:-} != "$worker" ]]; then
    kill -TERM "$worker" 2>/dev/null || :
    wait "$worker" || :
    return 1
  fi
  if ! kill -TERM "$observer" 2>/dev/null; then rc=1; fi
  wait "$observer" || :
  return "$rc"
}
main() {
  [[ $# == 5 && $(hostname -s) == station && $(id -un) == ubuntu ]]
  id=$2 k=$3 g=$4 end=$5
  [[ $id =~ ^[a-f0-9]{32}$ && $end =~ ^[0-9]+$ ]]
  job=$state/2l27/$id
  cd "$job"
  [[ $(pwd -P) == "$job" ]]
  grep -Fxq "0::/system.slice/oasis-recovery-$id.service" /proc/self/cgroup
  read -r boot birth nonce scope kit_hash guard_hash <local-claim
  [[ $boot == "$(cat /proc/sys/kernel/random/boot_id)" && $nonce == "$id" &&
     $kit_hash == "$k" && $guard_hash == "$g" ]]
  for part in guard kit; do
    (cd "$part"
     hash=$k
     if [[ $part == guard ]]; then hash=$g; fi
     printf '%s  SHA256SUMS\n' "$hash" | sha256sum -c --quiet -
     sha256sum --quiet --strict -c SHA256SUMS)
  done
  plan
  if [[ $1 == worker ]]; then
    [[ $OASIS_WORKER_PARENT =~ ^[0-9]+$ ]]
    grep -Eq "^PPid:[[:space:]]+$OASIS_WORKER_PARENT$" "/proc/$PPID/status"
    [[ /proc/$$/fd/9 -ef $state/station.lock ]]
    grep -q 'FLOCK .*WRITE' "/proc/$OASIS_WORKER_PARENT/fdinfo/9"
    switch
    return
  fi
  [[ $1 == guardian && -f guard/monitor.sh && -f guard/check.sh ]]
  exec 9>>"$state/station.lock"
  flock -n 9
  cmp local-claim "$state/station-incomplete"
  [[ -f $stop_file && ! -L $stop_file ]]
  latch=$(identity)
  export latch OASIS_WORKER_PARENT=$$ direction
  (( end - $(clock) > 285000000000 ))
  printf '%s %s\n' "$id" "$boot" >armed
  local result=RESTORED
  if [[ $(cat guard/action) != recover ]]; then
    direction=forward
    if run_phase 145; then
      result=ACCEPTED
    else
      echo "Forward stopped" >abort
    fi
  fi
  if [[ $result == RESTORED ]]; then
    # A clean pre-admission refusal must never cycle a service
    if [[ ! -e dirty && ! -e guard/recover ]]; then
      printf '%s NO_MUTATION\n' "$id" >refused
      sync -d refused
      exit 1
    fi
    direction=inverse
    run_phase 130 || exit 1
  fi
  [[ -s postflight16 && $(identity) == "$latch" ]]
  printf '%s %s motion=false\n' "$id" "$result" >result
  printf '%s %s' "$result" "$id" >.exit
  for file in local-claim result postflight16; do
    printf ' %s' "$(sha256sum "$file" | cut -d' ' -f1)" >>.exit
  done
  echo >>.exit
  mv -T .exit guardian-exit
  sync .
}
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then main "$@"; fi
