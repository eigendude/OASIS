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

# Run as the perception service account in a verified private installation.
# The two channel instances have separate ownership and rollback receipts.
set -eo pipefail
root=$PWD
exec 9>"$root/component.lock"
flock -w 120 9
case "${2:-}" in
  color) bit=2 ;;
  depth) bit=8 ;;
  *) exit 2 ;;
esac
name=hallway_${2}_native
node=/oasis/hallway/$name
manager=/oasis/vision_container_nas
owner=oasis_perception.service
receipt=$root/$2.owner
invocation=$(systemctl show -p InvocationID --value "$owner")

# Never start a camera or adopt another component with a matching name.
for attempt in {1..45}; do
  main=$(systemctl show -p MainPID --value "$owner")
  pid=
  if ((main > 1)); then
    pid=$(pgrep -P "$main" -f 'component_container .*__node:=vision_container_nas' || :)
  fi
  if [[ "$pid" =~ ^[0-9]+$ && -r /proc/$pid/environ ]]; then break; fi
  if [[ $1 == stop ]]; then exit 0; fi
  sleep 1
done
[[ "$pid" =~ ^[0-9]+$ ]]
envfile=$(tr '\0' '\n' <"/proc/$pid/environ" | sed -n 's/^OASIS_ENV=//p')
source "$envfile"
cd "$root"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=""
unset FASTDDS_DEFAULT_PROFILES_FILE FASTRTPS_DEFAULT_PROFILES_FILE
hallway_inventory() {
  ros2 component list --no-daemon --spin-time 2 "$manager"
}
hallway_component_id() {
  awk -v node="$node" '$2==node {print $1}'
}
hallway_same_process() {
  test -n "$invocation" &&
    test "$invocation" = "$(systemctl show -p InvocationID --value "$owner")" &&
    test "$main" = "$(systemctl show -p MainPID --value "$owner")" &&
    grep -Fq "$root/install/lib/libhallway_native_component.so" "/proc/$pid/maps"
}
if [[ $1 == stop ]]; then
  # Perception may already have exited. Never reuse an ID after restart.
  test -f "$receipt" || exit 0
  read -r previous previous_pid id < "$receipt"
  [[ $previous == "$invocation" && $previous_pid == "$pid" ]] || exit 0
  hallway_same_process
  [[ "$(hallway_inventory | hallway_component_id)" == "$id" ]]
  ros2 component unload --no-daemon --spin-time 2 "$manager" "$id"
  after=$(hallway_inventory)
  [[ -z "$(hallway_component_id <<< "$after")" ]]
  mv "$receipt" "$receipt.last"
  exit 0
fi
test "$1" = start
sha256sum -c verified
viz=$(ros2 pkg prefix oasis_visualization)
for file in train.yml.gz registered.yml.gz; do
  cmp "$viz/share/oasis_visualization/config/$file" "src/oasis_visualization/config/$file"
done
pkg=oasis_hallway_$(cut -c1-10 revision)
test "$(readlink "$viz/lib/$pkg.so")" = "$root/install/lib/libhallway_native_component.so"
cmp component.index "$viz/share/ament_index/resource_index/rclcpp_components/$pkg"
track=$(cat track)
[[ "$track" =~ ^[0-9a-f]{64}$ ]]
# Let the launch process finish loading the bridge, optics and codecs first.
for attempt in {1..24}; do
  if existing=$(hallway_inventory) &&
     grep -q ' /oasis/kinect2_bridge_hallway$' <<< "$existing" &&
     grep -q ' /oasis/hallway/hd/hallway_registration$' <<< "$existing" &&
     grep -q ' /oasis/hallway/qhd/metric_depth$' <<< "$existing" &&
     grep -q ' /oasis/hallway_color_hevc$' <<< "$existing"; then
    [[ -z "$(hallway_component_id <<< "$existing")" ]]
    test "$invocation" = "$(systemctl show -p InvocationID --value "$owner")"
    ros2 component load --no-daemon --spin-time 2 "$manager" "$pkg" \
      oasis_visualization::HallwayNative --node-name "$name" \
      --node-namespace /oasis/hallway -e use_intra_process_comms:=true \
      -p source_id:="$bit" -p track_sha256:="$track"
    id=$(hallway_inventory | hallway_component_id)
    [[ "$id" =~ ^[0-9]+$ ]]
    hallway_same_process
    printf '%s %s %s\n' "$invocation" "$pid" "$id" > "$receipt.new"
    mv "$receipt.new" "$receipt"
    exit 0
  fi
  sleep 1
done
echo "Hallway acquisition unavailable" >&2
exit 1
