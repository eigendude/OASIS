#!/bin/bash
# Copyright (C) 2027 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
#
# Disconnected Linux rehearsal. No system manager, privileges or serial I/O.
set -euo pipefail
umask 077
src=$(cd "$(dirname "$0")" && pwd -P)
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
export HOME=$tmp
root=$HOME/.local/state/oasis
mkdir -p "$root"/{motor01,2l27} "$tmp/scripts"
touch "$root/motor01/estop"
cd "$tmp/scripts"
cp "$src/replace.sh" .
# Substitute the two PID 1 launches and the physical host boundary. Keep the
# clock, locks, manifest, supervision, timeouts, ordering and journal real.
sed -e '/^\[\[ $(hostname -s)/d' -e 's|^grep -Fxq .*cgroup$|true|' \
    -e 's/^  systemctl show .*$/  true/' \
    -e '/^  sudo -n systemd-run /,/^    \/bin\/bash /c\  setsid bash guard/transaction.sh supervise "$id" "$scope" "$4" "$5" </dev/null >session 2>error \&\n  wait' \
    "$src/transaction.sh" >transaction.sh
sed -e '/^\[\[ $(hostname -s)/d' -e '/^grep -Fxq .*cgroup$/d' \
    -e '/^sudo -n systemd-run /,$d' "$src/guardian.sh" >guardian.sh
echo 'exec bash kit/outage.sh guardian "$@"' >>guardian.sh
sed -e 's/^  \[\[ $# == 5 .*/  [[ $# == 5 ]]/' -e '/^  grep -Fxq .*cgroup$/d' \
    -e '/^retained()/,/^}/c\retained() { [[ ! -e missing-fd ]]; }' \
    -e '/^owners()/,/^}/c\owners() { if [[ ! -f bridge-down ]]; then echo 112; fi; }' \
    -e '/^if \[\[ .*BASH_SOURCE/d' "$src/outage.sh" >outage.sh
cat >>outage.sh <<'MOCK'
systemctl() {
  case "$*" in
    is-active*) if [[ -e guard/resume && $3 == "$camera" && ! -e camera-up ]]; then return 3; fi; return 0 ;;
    "show -p ConsistsOf --value "*) if [[ -e guard/implicit ]]; then echo oasis_gpu.service; fi ;;
    "show -p MainPID --value "*) if [[ ! -e bridge-down && $5 == "$bridge" ]]; then echo 112; else echo 0; fi ;;
    "show -p ActiveState --value "*) echo inactive ;;
    *) return 1 ;;
  esac
}
sudo() {
  [[ "$1 $2" == "-n systemctl" ]]
  if [[ $3 == daemon-reload ]]; then return 0; fi
  [[ $3 == --job-mode=fail ]]
  printf '%s %s %s\n' "$direction" "$4" "$5" >>changes
  if [[ $4 == start && $5 == "$camera" ]]; then touch camera-up; fi
  if [[ $5 == "$bridge" ]]; then
    if [[ $4 == stop ]]; then touch bridge-down; else rm -f bridge-down; fi
  fi
}
main "$@"
MOCK
if grep -Eq '^ *sudo -n (systemd-run|systemctl|systemd-analyze)' transaction.sh guardian.sh; then exit 1; fi
make_job() {
  id=$(printf '%032x' "$1")
  job=$root/2l27/$id
  mkdir -p "$job"/{kit,guard}
  cd "$job"
  cp "$tmp/scripts/transaction.sh" guard/
  cp "$tmp/scripts/guardian.sh" guard/entry.sh
  cp "$tmp/scripts/outage.sh" kit/
  echo all >guard/scope
  echo "${2:-install}" >guard/action
  printf '%s\n' control bridge camera telemetry >kit/plan
  echo "${3:-normal}" >guard/scenario
  cat >guard/check.sh <<'CHECK'
set -eu
echo "$2 $3 ${4:-}" >>checks
case "$(cat guard/scenario) $2 $3" in
  "unsafe forward independent-inhibition") exit 1 ;;
  "missing forward before-outage") touch missing-fd ;;
  "stop forward prepared") touch "$HOME/.local/state/oasis/motor01/estop" ;;
  "failure forward continuity") exit 1 ;;
  "observer forward installed") kill -TERM "$OASIS_OBSERVER_PID"; sleep .2; exit 1 ;;
  "withdraw forward offline") kill -KILL "$PPID"; exit 1 ;;
  "normal forward prepared") sleep .25 ;;
esac
if [[ $3 == postflight ]]; then echo fresh; fi
CHECK
  echo 'exec sleep 30' >guard/monitor.sh
  echo 'echo "$2 $3" >>changes' >kit/entry.sh
}
seal() {
  for dir in guard kit; do (cd "$dir"; sha256sum * >SHA256SUMS); done
  k=$(sha256sum kit/SHA256SUMS | cut -d' ' -f1)
  g=$(sha256sum guard/SHA256SUMS | cut -d' ' -f1)
}
run() { bash "$tmp/scripts/replace.sh" "$1" "$id" "$k" "$g" "${@:2}"; }
refuse() { if "$@" >/dev/null 2>&1; then echo "Unexpected pass: $*"; exit 1; fi; }
make_job 1
seal
refuse run install control
refuse run uninstall
echo drift >>kit/entry.sh
refuse run install
test ! -e local-claim
sed -i '$d' kit/entry.sh
bash "$tmp/scripts/replace.sh" install "$id" "$k" "$g" &
client=$!
for n in {1..200}; do [[ ! -f running ]] || break; sleep .01; done
test -f running
kill "$client"
wait "$client" || :
for n in {1..400}; do [[ ! -f finished ]] || break; sleep .01; done
if ! bash "$tmp/scripts/replace.sh" status "$id" >readback 2>&1; then
  cat error local.log worker-*.log readback >&2; exit 1
fi
grep -q 'finished ACCEPTED' readback
refuse run install
diff - changes <<'EXPECTED'
forward prepare
forward stop oasis_control.service
forward stop oasis_drivers@bridge.service
forward stop oasis_drivers@camera.service
forward stop oasis_drivers.service
forward install
forward start oasis_drivers.service
forward start oasis_drivers@bridge.service
forward start oasis_control.service
forward start oasis_drivers@camera.service
EXPECTED
grep -q 'reader camera' checks
echo tamper >postflight16
refuse bash "$tmp/scripts/replace.sh" status "$id"
echo "PASS direction, scope, seal, disconnect, ordering, veto, replay"
for scenario in failure observer withdraw; do
  make_job "$((++n))" install "$scenario"
  seal
  refuse run install
  [[ $(cat finished) == RESTORED && ! -e "$root/station-incomplete" ]]
  grep -q 'inverse install' changes
done
echo 'PASS inverse after failed health, monitor loss and worker death'
make_job 498 install stop
seal
refuse run install
[[ ! -e dirty && $(cat finished) == REFUSED ]]
make_job 499
echo bridge >kit/plan
seal
refuse run install
[[ ! -e changes && -e "$root/station-incomplete" ]]
# Remove only this test fixture's synthetic, never-admitted interrupted claim
rm "$root/station-incomplete"
make_job 500 install unsafe
seal
refuse run install
[[ ! -f changes && ! -e "$root/station-incomplete" && $(cat finished) == REFUSED ]]
# Simulate an unclean shutdown after admission without a guardian disposition
cp local-claim "$root/station-incomplete"
make_job 501
seal
refuse run install
test ! -e local-claim
make_job 502 recover
touch guard/implicit
echo oasis_gpu.service >guard/restore-gpu
cp "$root/station-incomplete" guard/recover
seal
refuse run recover
[[ $(cat finished) == RESTORED && ! -e "$root/station-incomplete" ]]
! grep -q '^forward' changes
grep -q '^inverse start oasis_gpu.service' changes
make_job 504
touch guard/implicit
seal
refuse run install
test ! -e changes
test -e "$root/station-incomplete"
make_job 505 recover
touch guard/implicit guard/resume
echo oasis_gpu.service >guard/restore-gpu
cp "$root/station-incomplete" guard/recover
seal
refuse run recover
[[ $(cat finished) == RESTORED && ! -e "$root/station-incomplete" ]]
grep -qx 'inverse start oasis_drivers@camera.service' changes
test "$(wc -l <changes)" = 2
grep -qx 'inverse retained bridge' checks
echo 'PASS inhibited inverse resume without cycling live bridge or monitors'
echo 'PASS inhibition veto, interrupted transaction fence and inverse only'

# Use the actual file switch in a temporary root. Leave no privileged tools.
make_job 503
fixture=$tmp/fixture
mkdir -p "$fixture/oasis_drivers@camera.service.d"
file=$fixture/oasis_drivers@camera.service.d/90-station.conf
echo old >kit/inverse.camera
echo new >kit/forward.camera
cp kit/inverse.camera "$file"
echo camera >kit/plan
cat >kit/entry.sh <<'MOCK'
sudo() {
  [[ $1 == -n ]]
  shift
  if [[ $1 == install ]]; then
    shift 5
    command install "$@"
  else
    "$@"
  fi
}
MOCK
sed -e 's/ && $(hostname -s) == station && $(id -un) == ubuntu//' \
    -e '/^grep -Fxq .*cgroup$/d' -e "s|^etc=/etc/systemd/system|etc=$fixture|" \
    -e "s/'0 0 644 1'/'$(id -u) $(id -g) 644 1'/" "$src/dropins.sh" >>kit/entry.sh
chmod 644 "$file"
exec 9>>"$root/station.lock"
flock -n 9
echo bound >local-claim
cp local-claim "$root/station-incomplete"
bash kit/entry.sh "$id" forward prepare
echo foreign >"$file"
refuse bash kit/entry.sh "$id" forward install
grep -qx foreign "$file"
echo old >"$file"
bash kit/entry.sh "$id" forward install
cmp "$file" kit/forward.camera
bash kit/entry.sh "$id" inverse install
cmp "$file" kit/inverse.camera
bash kit/entry.sh "$id" inverse install
echo 'PASS drop-in drift veto, forward switch and idempotent inverse'
