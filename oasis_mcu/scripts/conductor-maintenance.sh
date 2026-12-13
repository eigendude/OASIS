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

# Run on Station as the management user, inside the OASIS environment.
# Only the isolated operation touches hardware. No connected flash mode.
set -euo pipefail
umask 077
fail() { echo "STOP $*" >&2; exit 1; }

[[ $# -ge 3 ]] || fail "build|flash-isolated MCU_SOURCE BUILD [EXPECTED_SHA256]"
action=$1
src=$(realpath "$2")
build=$(realpath -m "$3")
here=$(dirname "$(realpath "$0")")
state=$HOME/.local/state/oasis/train-restart
port=/dev/ttyACM0
control=oasis_control.service
drivers=oasis_drivers.service
image=$build/telemetrix_node.hex
probe=$here/../../oasis_control/integration/maintenance_probe.py
test_src=$here/../test/conductor_sim.cpp
[[ -f $probe ]] || probe=$here/maintenance_probe.py
[[ -f $test_src ]] || test_src=$here/conductor_sim.cpp

case $action in
  build) [[ $# == 3 ]] || fail "unexpected build arguments" ;;
  flash-isolated)
    [[ $# == 4 && $4 =~ ^[a-f0-9]{64}$ ]] || fail "pin the reviewed image"
    [[ $(hostname -s) == station && $EUID != 0 ]] || fail "wrong Station user or host"
    [[ -f $probe ]] || fail "no Station verification probe"
    ;;
  *) fail "only build and flash-isolated are supported" ;;
esac
mkdir -p "$state"
exec 9>"$state/maintenance.lock"
flock -n 9 || fail "maintenance already running"
run=$(mktemp -d "$state/operation-XXXXXXXX")
echo "Artifacts $run"
exec > >(tee "$run/log") 2>&1
date -u
[[ -f $src/src/telemetrix/profiles/conductor/motor_pwm_watchdog.cpp ]] ||
  fail "missing conductor firmware"
if [[ $action == build ]]; then
  nice -n 15 cmake -S "$src" -B "$build" -G 'Unix Makefiles' \
    -DOASIS_MCU_PROFILE=conductor -DARDUINO_INSTALL_PATH="$(realpath "$src/arduino-1.8.19")" \
    '-DCMAKE_TRY_COMPILE_PLATFORM_VARIABLES=ARDUINO_INSTALL_PATH;ARDUINO_BOARD_OPTIONS_FILE;ARDUINO_VARIANT;ARDUINO_BOARD'
fi
grep -Fx "CMAKE_HOME_DIRECTORY:INTERNAL=$src" "$build/CMakeCache.txt"
grep -Fx 'OASIS_MCU_PROFILE:STRING=conductor' "$build/CMakeCache.txt"
grep -Fx 'ARDUINO_BOARD:STRING=Arduino Uno [avr.uno]' "$build/CMakeCache.txt"
grep -q -- '-mmcu=atmega328p' "$build/ArduinoSystem.cmake"
grep -q 'profiles/conductor/motor_pwm_watchdog.cpp' \
  "$build/CMakeFiles/oasis_mcu_telemetrix.dir/build.make"
nice -n 15 cmake --build "$build" --target telemetrix_node -j2
sha256sum "$image" | tee "$run/image.sha256"
cp "$image" "$run/candidate.hex"
sim=$state/sim/usr
lib=$sim/lib/$(gcc -dumpmachine)
args=()
if [[ -f $sim/include/simavr/sim_avr.h ]]; then
  args=(-isystem "$sim/include/simavr" "-L$lib" "-Wl,-rpath,$lib")
else
  args=(-isystem /usr/include/simavr)
fi
g++ -Wall -Wextra -Werror -std=c++17 -O2 "${args[@]}" "$test_src" -lsimavr -o "$run/check"
nice -n 12 "$run/check" "$run/candidate.hex"
[[ $action == flash-isolated ]] || exit 0

# This subcommand is only for a physically isolated fixture. A zero reading
# cannot establish that fact. Require the known Uno, even after re-enumeration.
identify() {
  local usb=/sys/class/tty/ttyACM0/device/..
  [[ -c $port && $(cat "$usb/idVendor") == 2341 &&
     $(cat "$usb/idProduct") == 0043 &&
     $(cat "$usb/serial") == 758303334383514071D1 ]] || fail "wrong USB device"
  [[ -r $port && -w $port ]] || fail "serial permissions"
}
echo "$4  $run/candidate.hex" | sha256sum -c -
identify
sudo -n true
# Recheck the pinned input just before cbut. Keep the known-good image
# separate from the build directory, which CMake can regenerate.
recipe=$build/.scripts/upload.cmake
avrdude=$(awk -F'"' '/\/bin\/avrdude -C/ {split($2,f," "); print f[1];exit}' "$recipe")
conf=$(dirname "$avrdude")/../etc/avrdude.conf
[[ -x $avrdude && -r $conf ]] || fail "unrecognized AVR programmer"
grep -q -- '-patmega328p -carduino' "$recipe"
programmer=("$avrdude" -C "$conf" -p atmega328p -c arduino -P "$port" -b 115200 -D)
# Active services and a functioning passive probe are prerequisites. Do
# not start a service that an operator has intentionally left down.
for unit in "$control" "$drivers"; do
  systemctl is-active --quiet "$unit" || fail "inactive $unit"
  systemctl show -p Id -p MainPID -p InvocationID "$unit"
done
python3 "$probe" before "$run"
holders=$(sudo -n fuser "$port" 2>"$run/serial-before") || fail "no active bridge"
for pid in $holders; do
  if ! grep -Fq "/$drivers" "/proc/$pid/cgroup" ||
     ! grep -aq '/telemetrix_bridge' "/proc/$pid/cmdline"; then
    fail "foreign serial owner"
  fi
done
restore=1
stopped_control=0
stopped_drivers=0
finish() {
  local rc=$?
  trap - EXIT
  if ((restore)); then
    if ((stopped_drivers)); then sudo -n systemctl start "$drivers" || rc=1; fi
    if ((stopped_control)); then sudo -n systemctl start "$control" || rc=1; fi
  else
    echo "Firmware programming or verification failed. Keep traction isolated."
  fi
  exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT TERM HUP
stopped_control=1
sudo -n systemctl stop "$control"
[[ $(systemctl is-active "$control" || true) == inactive ]] || fail "control stop"
stopped_drivers=1
sudo -n systemctl stop "$drivers"
[[ $(systemctl is-active "$drivers" || true) == inactive ]] || fail "drivers stop"
for _ in {1..30}; do
  if ! sudo -n fuser -s "$port"; then break; fi
  sleep 0.2
done
identify
if sudo -n fuser -s "$port"; then fail "unmanaged port contention"; fi
timeout 60 "${programmer[@]}" -U "flash:r:$run/before.bin:r"
[[ $(wc -c < "$run/before.bin") -eq 32768 ]] || fail "incomplete backup"
sha256sum "$run/before.bin"
identify
sha256sum -c "$run/image.sha256"
cmp "$image" "$run/candidate.hex"
restore=0
# cbut target, default verification enabled, then explicit independent readback
timeout 120 cmake --build "$build" --target upload -- \
  TARGET=telemetrix_node SERIAL_PORT="$port" VERIFY=1
identify
timeout 60 "${programmer[@]}" -U "flash:v:$run/candidate.hex:i"
timeout 60 "${programmer[@]}" -U "flash:r:$run/after.bin:r"
[[ $(wc -c < "$run/after.bin") -eq 32768 ]] || fail "incomplete readback"
cmp -i 32256 "$run/before.bin" "$run/after.bin" || fail "bootloader changed"
sha256sum "$run/after.bin"
restore=1
sudo -n systemctl start "$drivers"
stopped_drivers=0
python3 -u "$probe" startup "$run" > "$run/startup.log" 2>&1 &
observer=$!
for _ in {1..200}; do
  [[ -f $run/listening ]] && break
  kill -0 "$observer" || fail "observer exited"
  sleep 0.1
done
[[ -f $run/listening ]] || fail "observer unavailable"
sudo -n systemctl start "$control"
stopped_control=0
wait "$observer" || { cat "$run/startup.log"; fail "startup unverified"; }
cat "$run/startup.log"
for unit in "$drivers" "$control"; do
  systemctl is-active --quiet "$unit" || fail "inactive $unit"
  systemctl show -p Id -p MainPID -p InvocationID "$unit"
done
identify
owners=$(sudo -n fuser "$port" 2>"$run/serial-after")
read -ra pids <<<"$owners"
if [[ ${#pids[@]} != 1 ]] ||
   ! grep -Fq "/$drivers" "/proc/${pids[0]}/cgroup" ||
   ! grep -aq '/telemetrix_bridge' "/proc/${pids[0]}/cmdline"; then
  fail "bridge ownership"
fi
echo "PASS isolated upload, flash verify, bootloader comparison and ROS startup"
echo "Physical pulses unqualified. Leave the fixture isolated."
