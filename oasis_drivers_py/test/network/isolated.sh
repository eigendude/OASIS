#!/bin/bash
# Copyright (C) 2026 Garrett Brown
# SPDX-License-Identifier: Apache-2.0
#
# Run as a normal user with the built ROS and OASIS overlays sourced.
set -euo pipefail
cd "$(dirname "$0")"
if (( EUID != 0 )); then
  exec sudo -n unshare --net --ipc --mount --pid --mount-proc --fork --kill-child \
    --propagation private bash isolated.sh "$LD_LIBRARY_PATH" "$PYTHONPATH" "$AMENT_PREFIX_PATH" "$(readlink /proc/self/ns/net)"
fi
# Never touch a host interface or its shared memory
[[ $# == 4 && $(readlink /proc/self/ns/net) != "$4" ]]
[[ $(ip -o link | wc -l) == 1 ]]
mount -t tmpfs tmpfs /dev/shm
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
chmod 711 "$tmp"
install -d -o "$SUDO_UID" -g "$SUDO_GID" -m 700 "$tmp/home"
run=(setpriv --reuid="$SUDO_UID" --regid="$SUDO_GID" --clear-groups env -i
     PATH=/usr/bin:/bin HOME="$tmp/home" LD_LIBRARY_PATH="$1" PYTHONPATH="$2" AMENT_PREFIX_PATH="$3"
     RMW_IMPLEMENTATION=rmw_fastrtps_cpp)
managed=("${run[@]}" OASIS_DDS_INTERFACES=lan python3 -m oasis_drivers.launch.fastdds)
ip link set lo up
ip link add lan type veth peer name peer
# Fast DDS compares machine IDs before GUIDs. A network namespace alone
# is still treated as a same-host participant.
tr -d '-' </proc/sys/kernel/random/uuid > "$tmp/id"
unshare --net --ipc --mount --propagation private bash -ec \
  'mount -t tmpfs tmpfs /dev/shm; mount --bind "$1/id" /etc/machine-id; touch "$1/ready"; exec sleep 150' _ "$tmp" &
peer=$!
until [[ -f $tmp/ready ]]; do kill -0 "$peer"; sleep 0.05; done
other=(nsenter -t "$peer" -n -m -i)
ip link set peer netns "$peer"
"${other[@]}" ip link set lo up
"${other[@]}" ip link set peer up
"${other[@]}" ip addr add 192.0.2.2/24 dev peer
# Legacy reader advertises two unicast addresses. Its second NIC is not
# connected to the sender. All off-link traffic must traverse the veth.
"${other[@]}" ip link add tunnel type dummy
"${other[@]}" ip link set tunnel up
"${other[@]}" ip addr add 198.51.100.7/24 dev tunnel

capture() {
  dumpcap -q -i any -f 'ip proto 17' -w "$tmp/$1.pcapng" 2>"$tmp/capture" &
  cap=$!
  until [[ -s $tmp/$1.pcapng ]]; do
    kill -0 "$cap" || { cat "$tmp/capture"; exit 1; }
    sleep 0.05
  done
}

finish() {
  kill -INT "$cap"
  wait "$cap"
  tshark -nr "$tmp/$1.pcapng" -T fields -e ip.src -e ip.dst -e udp.length \
    -e rtps.guidPrefix -e rtps.locator.ipv4 > "$tmp/$1.tsv"
}

# A VPN or container must not satisfy readiness
ip link add vpn type dummy
ip link set vpn up
ip addr add 203.0.113.8/24 dev vpn
ip route add default dev vpn
if "${run[@]}" OASIS_SKIP_NETWORK_READY_CHECK=1 python3 -m oasis_drivers.launch.fastdds true 2>"$tmp/error"; then
  exit 1
fi
grep -q 'No active DDS LAN' "$tmp/error"
"${managed[@]}" > "$tmp/path" &
waiting=$!
sleep 0.3
kill -0 "$waiting"
ip link set lan up
ip addr add 192.0.2.1/24 dev lan
wait "$waiting"
profile=$(cat "$tmp/path")
ip link del vpn
ip route add default via 192.0.2.2
reader=("${other[@]}" "${run[@]}" python3 "$PWD/exchange.py" reader 256 192)
writer=(python3 "$PWD/exchange.py" writer 256 192)
capture control
"${reader[@]}" &
sub=$!
"${run[@]}" "${writer[@]}"
wait "$sub"
finish control
# Confirm the actual control can expose both discovery and large user packets
awk -F '\t' '
  $2=="198.51.100.7" && $3+0>16384 {large++}
  $2=="198.51.100.7" && $5~/192\.0\.2\.1/ {discovery++}
  END {print "Control off-link announcements",discovery+0,"large datagrams",large+0
       exit (!large || !discovery)}
' "$tmp/control.tsv"

rm -f "$tmp/home/writer"
capture protected
"${managed[@]}" "${writer[@]}" &
pub=$!
# Wait for an actual LAN-only participant before changing the topology
until [[ -f "$tmp/home/writer" ]]; do kill -0 "$pub"; sleep 0.05; done
for dev in vpn docker0 vm0; do
  ip link add "$dev" type dummy
  ip link set "$dev" up
done
ip addr add 203.0.113.9/24 dev vpn
ip addr add 172.17.0.1/16 dev docker0
ip addr add 10.12.0.1/24 dev vm0
ip link set vpn down
ip addr flush dev vpn
ip addr add 203.0.113.10/24 dev vpn
ip link set vpn up
"${reader[@]}"
wait "$pub"
# Start a second default participant with the virtual links already active
launcher=$("${run[@]}" python3 -c 'from ament_index_python.packages import get_package_prefix; print(get_package_prefix("oasis_drivers_py"))')
for mode in default kinect localhost; do
  "${reader[@]}" &
  sub=$!
  if [[ $mode == default ]]; then
    "${run[@]}" OASIS_DDS_INTERFACES=lan "$launcher/lib/oasis_drivers_py/delay_launch.sh" "${writer[@]}"
  elif [[ $mode == kinect ]]; then
    "${run[@]}" FASTDDS_DEFAULT_PROFILES_FILE="${profile%/*}/fastdds-kinect.xml" "${writer[@]}"
  else
    "${run[@]}" OASIS_DDS_INTERFACES=lan ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      ROS_STATIC_PEERS=192.0.2.2 python3 -m oasis_drivers.launch.fastdds "${writer[@]}"
  fi
  wait "$sub"
done
finish protected
awk -F '\t' '
  $1=="192.0.2.2" && $5~/198\.51\.100\.7/ && $5~/192\.0\.2\.2/ {mixed++}
  $1=="192.0.2.1" {
    if ($2=="192.0.2.2" && $3+0>16384) frames++
    if ($5~/192\.0\.2\.1/) {split($4,ids,","); senders[ids[1]]=1}
    if ($2!="192.0.2.2" && $2!="239.255.0.1") bad++
    if ($5~/203\.0\.113\.|172\.17\.|10\.12\./) bad++
  }
  $1~/^(203\.0\.113\.|172\.17\.|10\.12\.)/ {bad++}
  END {print "Mixed announcements",mixed+0,"senders",length(senders),"LAN fragments",frames+0,"leaks",bad+0
       exit (bad || !mixed || length(senders)<4 || !frames)}
' "$tmp/protected.tsv"

# Fast DDS resolves the same interface name again after DHCP renewal
ip addr del 192.0.2.1/24 dev lan
ip addr add 192.0.2.3/24 dev lan
# Independent processes, full-size frames and no frame-sized UDP transfer
capture local
local_run=("${run[@]}" FASTDDS_DEFAULT_PROFILES_FILE="${profile%/*}/fastdds-kinect.xml" python3 "$PWD/exchange.py")
"${local_run[@]}" reader 1920 1080 &
sub=$!
"${local_run[@]}" writer 1920 1080
wait "$sub"
finish local
# Discovery can exceed 4 KiB. Even one frame would require 6,220,800 bytes.
awk -F '\t' '
  {bytes+=$3}
  $1=="192.0.2.3" && $5~/192\.0\.2\.3/ {renewed++}
  END {print "Total local UDP bytes",bytes,"renewed announcements",renewed+0
       exit (!renewed || bytes>=6220800)}
' "$tmp/local.tsv"
