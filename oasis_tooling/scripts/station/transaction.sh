#!/bin/bash
# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
#
# Run only reviewed, sealed Station adapters. No shell command from a client.
# The service-specific guardian owns station.lock and the inverse even when
# this entire unit disappears. Only it can change the installation.
set -euo pipefail
umask 077
export PATH=/usr/sbin:/usr/bin:/sbin:/bin
unset PYTHONPATH PYTHONHOME BASH_ENV
[[ $(hostname -s) == station && $(id -un) == ubuntu && $HOME == /home/ubuntu ]]
action=${1:-}
id=${2:-}
[[ $id =~ ^[0-9a-f]{32}$ ]]
state=$HOME/.local/state/oasis
# Retain the existing guardian spool and single-use transaction IDs
job=$state/2l27/$id
unit=oasis-local-$id.service
cd "$job"
[[ $(pwd -P) == "$job" && -O . && $(stat -c %a .) == 700 ]]
verify_exit() {
  [[ -s guardian-exit && -s result && -s postflight16 ]]
  read -r reported guard_id claim_digest result_digest post_digest <guardian-exit
  [[ $guard_id == "$id" && $claim_digest =~ ^[0-9a-f]{64}$ &&
     $result_digest =~ ^[0-9a-f]{64}$ && $post_digest =~ ^[0-9a-f]{64}$ ]]
  grep -Fxq "$id $reported motion=false" result
  printf '%s  %s\n' "$claim_digest" local-claim "$result_digest" result \
    "$post_digest" postflight16 | sha256sum --quiet --strict -c -
  [[ $reported == ACCEPTED || $reported == RESTORED ]]
}
status() {
  systemctl show "$unit" -p ActiveState -p SubState -p Result || :
  for file in local-claim armed abort result withdrawal16 postflight16 finished; do
    if [[ -s $file ]]; then printf '%s ' "$file"; cat "$file"; echo; fi
  done
  if [[ -e $state/station-incomplete ]]; then
    printf 'unresolved outage '
    cat "$state/station-incomplete"
    return 1
  fi
  # A missing unit or an SSH exit code cannot certify success
  [[ -f finished && $(cat finished) == ACCEPTED && -s result && -s postflight16 &&
     ! -e abort && ! -e withdrawal16 ]] || return 1
  verify_exit
  [[ $reported == ACCEPTED ]]
}
if [[ $action == status ]]; then status; exit; fi
[[ ( $action == start || $action == supervise ) && $# == 5 && $4 =~ ^[a-f0-9]{64}$ && $5 =~ ^[a-f0-9]{64}$ ]]
scope=$3
case "$scope" in
  camera|drivers|telemetry|control|conductor|bridge|optical|monitor|gpu|traction|all) ;;
  *) echo "Unknown deployment scope" >&2; exit 2 ;;
esac
verify() {
  local dir=$1 manifest=$2
  (
    cd "$dir"
    [[ $(pwd -P) == "$job/$dir" && -O . && ! -L SHA256SUMS ]]
    printf '%s  SHA256SUMS\n' "$manifest" | sha256sum --quiet -c -
    awk 'NF!=2 || length($1)!=64 || $1!~/^[0-9a-f]+$/ ||
         $2!~/^[a-zA-Z0-9_.-]+$/ || a[$2]++ {exit 1}' SHA256SUMS
    sha256sum --strict --quiet -c SHA256SUMS
    shopt -s dotglob nullglob
    local files=(*) f
    [[ ${#files[@]} == $((1 + $(wc -l <SHA256SUMS))) ]]
    for f in "${files[@]}"; do [[ -f $f && ! -L $f && -O $f ]]; done
  )
}
verify kit "$4"
verify guard "$5"
[[ $(cat guard/scope) == "$scope" && -s kit/entry.sh && -s guard/entry.sh ]]
operation=$(cat guard/action)
case "$operation" in
  install|uninstall) [[ ! -e guard/recover ]] ;;
  recover) [[ -s guard/recover ]] ;;
  *) exit 2 ;;
esac
[[ -s kit/outage.sh && -s kit/plan && -s guard/transaction.sh &&
   -s guard/check.sh && -s guard/monitor.sh ]]
boot=$(cat /proc/sys/kernel/random/boot_id)
clock() { /usr/bin/python3 -IB -c 'import time; print(time.monotonic_ns())'; }
if [[ $action == start ]]; then
  if [[ $operation != recover ]]; then
    [[ ! -e $state/station-incomplete && ! -L $state/station-incomplete ]]
  else
    cmp guard/recover "$state/station-incomplete"
  fi
  # A lost response is reconciled by status, never by a second submission
  shopt -s dotglob
  for name in *; do
    [[ $name == kit || $name == guard ]] || exit 1
  done
  [[ ! -e local-claim && ! -e ticket && ! -e result && ! -e finished ]]
  born=$(clock)
  (set -C; echo "$boot $born $id $scope $4 $5" >local-claim)
  sync -d local-claim
  sync .
  # Isolation from the invoking TTY, session, cgroup and SSH pipes is
  # intentional. The service budget includes the independent inverse.
  sudo -n systemd-run --collect --wait --service-type=exec --uid=ubuntu \
    --unit="$unit" --setenv=HOME=/home/ubuntu \
    --property=RuntimeMaxSec=340s --property=TimeoutStopSec=8s \
    --property="CPUAffinity=0 1 2" --property=KillMode=control-group --property=Restart=no \
    --property=ExitType=cgroup --property=Nice=-2 \
    "$HOME/.local/bin/oasis-agent-run" --maintenance --emoji 🚉 \
    --label "Station-$scope" --detach "local-$id" \
    /bin/bash "$job/guard/transaction.sh" supervise "$id" "$scope" "$4" "$5"
  status
  exit
fi
[[ $action == supervise ]]
grep -Fxq "0::/system.slice/$unit" /proc/self/cgroup
read -r origin born rest <local-claim
[[ $origin == "$boot" && $born =~ ^[0-9]+$ && $rest == "$id $scope $4 $5" ]]
# Only the Station monotonic clock can start or expire a maintenance lease
now=$(clock)
(( now >= born && now - born < 30000000000 ))
exec 8>>"$state/station-transaction.lock"
flock -n 8
# Record ownership before the first possible change. A crashed host cannot
# replay a forward plan. Only a reviewed inverse bound to the exact previous
# claim can supersede this marker, even if the transient service vanished.
pending=$state/station-incomplete
if [[ $operation == recover ]]; then
  [[ -f $pending && ! -L $pending ]]
  cmp guard/recover "$pending"
  read -r old_boot old_birth old_id old_scope old_kit old_guard <guard/recover
  [[ $old_id =~ ^[a-f0-9]{32}$ && $old_id != "$id" && $old_scope == "$scope" ]]
  previous=$state/2l27/$old_id
  cmp guard/recover "$previous/local-claim"
  [[ $old_kit =~ ^[a-f0-9]{64}$ ]]
  (cd "$previous/kit"
   printf '%s  SHA256SUMS\n' "$old_kit" | sha256sum --quiet -c -
   sha256sum --quiet --strict -c SHA256SUMS)
  cmp kit/plan "$previous/kit/plan"
  diff <(awk '$2 ~ /^(inverse|forward)\./' kit/SHA256SUMS) \
       <(awk '$2 ~ /^(inverse|forward)\./' "$previous/kit/SHA256SUMS")
else
  [[ ! -e $pending && ! -L $pending ]]
fi
(set -C; echo "$now" >running)
cp local-claim .pending
sync -d .pending
mv -T .pending "$pending"
sync "$state"
outcome=WITHDRAWN
finish() {
  printf '%s\n' "$outcome" >.finished
  mv -T .finished finished
  sync -d finished
  sync .
  # Fail closed on an unverified inverse. A verified restoration is a
  # terminal failure of the upgrade, never an accepted installation.
  if [[ $outcome == ACCEPTED || $outcome == RESTORED || $outcome == REFUSED ]]; then
    cmp local-claim "$pending"
    rm -- "$pending"
    sync "$state"
  fi
}
trap finish EXIT
# Keep the orchestration lock out of children. The detached recovery
# guardian separately holds the installation lock through worker exit.
# The adapter verifies admission, guardian identity, local health receipts,
# commit and postflight. It must fail closed on missing service evidence.
rc=0
bash guard/entry.sh "$id" "$4" "$5" "$((born+330000000000))" \
  8>&- </dev/null >local.log 2>&1 || rc=$?
if [[ -f refused && ! -e dirty && $operation != recover &&
      $(cat refused) == "$id NO_MUTATION" ]]; then
  outcome=REFUSED
  exit 1
fi
# Require a bound terminal record from the independent guardian. A successful
# systemd-run or detached Screen exit alone carries no deployment authority.
verify_exit
if [[ $reported == RESTORED ]]; then
  outcome=RESTORED
  exit 1
fi
[[ $rc == 0 && $operation != recover && ! -e abort && ! -e withdrawal16 ]]
outcome=ACCEPTED
