# Fast DDS on the OASIS LAN

During the December 22 incident Cinder advertised a second IPv4 address,
probably from PIA. Participants kept advertising it after the address
disappeared. MegaPegasus sent camera traffic to both destinations. The OS
forwarded the off-link copies to the default gateway and the router sent
them over the WAN. A private destination address alone provides no protection.

## Policy

The [launcher](../oasis_drivers_py/oasis_drivers/launch/fastdds.py) selects
up interfaces with an IPv4 subnet. Linux requires an Ethernet-type link
backed by a device in sysfs, including Wi-Fi on Raspberry Pi. macOS uses
`en` followed by digits. Loopback remains available for local discovery.
A default route, tunnel address, link-local address or host-only /32
cannot establish readiness.

All eligible physical links are trusted by default. On a machine with
unrelated physical networks set `OASIS_DDS_INTERFACES` to a space-separated
list of exact LAN names, for example `eth0 wlan0`. This **replaces** hardware
detection and can explicitly authorize a bridge or a test veth. Only ready
entries are used. The launcher waits up to 120 seconds for at least one,
then fails so systemd can retry. `OASIS_SKIP_NETWORK_READY_CHECK=1` makes
the check immediate. No usable LAN still means failure.

Profiles use interface names so DHCP renewals need no file edits. Fast DDS
snapshots addresses and masks at participant creation. After a LAN address,
mask or adapter change, relaunch affected processes and verify their
sockets and announcements. VPN changes alone need no restart. Netmask
filtering assumes accurate LAN masks and ordinary on-link routes. It cannot
override a VPN that blocks LAN access or redirects an on-link destination.

The installed XML files are templates. The normal Linux template alone
allows only loopback. The macOS template also allows en0 for existing
standalone tools. Managed launches replace the list and atomically publish
each file under `~/.local/state/oasis/fastdds/<digest>/`. Keep this directory
available for child launches and respawns. Kinect uses the matching
`fastdds-kinect.xml` with a 16 MiB send buffer and 32 MiB SHM segment.
The macOS default keeps 32 MiB SHM and non-blocking 4 MiB UDP sends.

The systemd delay wrapper, package launch descriptions, retained bridge
launchers and Kodi runner apply the policy before ROS initialization.
For standalone commands, source the same install and use the helper.

```bash
python3 -m oasis_drivers.launch.fastdds             # print the selected file
python3 -m oasis_drivers.launch.fastdds ros2 topic list --no-daemon
```

A custom `FASTDDS_DEFAULT_PROFILES_FILE` or legacy
`FASTRTPS_DEFAULT_PROFILES_FILE` takes responsibility for both protections,
network readiness and Kinect sizing. Use one variable. The exact current
package share path to `fastdds.xml` in the modern variable selects managed
defaults for compatibility with service drop-ins. A different overlay's
path counts as custom. Managed launches suppress the extra working-directory
XML search. A bare ROS command, an existing ROS daemon or an independently
installed service can still use its own configuration.

## Transport behavior

Both [3.6.2](https://fast-dds.docs.eprosima.com/en/v3.6.2/fastdds/transport/interfaces.html)
and [3.6.3](https://fast-dds.docs.eprosima.com/en/v3.6.3/fastdds/transport/interfaces.html)
support explicit UDPv4 allowlists. OASIS disables built-ins and registers
SHM and UDPv4. Each allowed socket has `netmask_filter="ON"`.
[UDPv4Transport](https://github.com/eProsima/Fast-DDS/blob/54feba3eb3e9d80f25469a64a5ac2bff8d0a944b/src/cpp/rtps/transport/UDPv4Transport.cpp)
normalizes advertised unicast locators against that list.
[UDPTransportInterface](https://github.com/eProsima/Fast-DDS/blob/237b08a2bbe1dde83060fba0135bd66eada51f72/src/cpp/rtps/transport/UDPTransportInterface.cpp)
checks unicast destinations against the sending socket's mask before
sending. Multicast discovery remains available on selected interfaces.

The [precondition check](https://github.com/eProsima/Fast-DDS/blob/54feba3eb3e9d80f25469a64a5ac2bff8d0a944b/src/cpp/rtps/network/utils/netmask_filter.cpp)
requires `ignore_non_matching_locators` on the participant and endpoints
when filtering is ON at transport level with an empty allowlist. With
explicit per-entry filtering, both can keep their defaults. No routed
external locator is configured in OASIS. Falcon's named peers and the
observed Kodi static peers use the LAN.

Lyrical's [LOCALHOST branch](https://github.com/ros2/rmw_fastrtps/blob/b70d17a2b6cdf2b87eee41aa0ff7f777d2935aa0/rmw_fastrtps_shared_cpp/src/participant.cpp)
appends an unrestricted UDP and an extra SHM transport. The
[OASIS dependency patch](../oasis_tooling/config/rmw_fastrtps/0001-Respect-explicit-transports-for-localhost.patch)
retains the explicit transport set while keeping the local discovery and
static peer logic. XML supplies the same 32-participant search range.
Rebuild the shared RMW library as well as the packages.

## Isolated verification

On Linux with iproute2, util-linux, dumpcap, tshark and noninteractive
sudo, source the candidate install and run from the repository root.

```bash
timeout 100 bash oasis_drivers_py/test/network/isolated.sh
```

The test uses private network, mount, IPC and PID namespaces with a
separate machine ID and SHM for the remote peer. The only gateway is
the other end of a veth. Require the unrestricted control to leak both
announcements and large datagrams. Require mixed peer locators, four
protected GUIDs, LAN frames, telemetry and zero leaks. After changing
the LAN address, require fresh announcements and a full HD frame in
another process with less than one frame of total UDP traffic.

## Targeted deployment and rollback

Keep the router mitigation throughout. It covers only the original
stream. Obtain approval before production restarts or VPN operations.
Preserve PIA privacy settings, existing stops and every unrelated drop-in.

1. Record the active services, children, `systemctl cat` output, user
   services, mapped libraries, profile files, release paths, revisions and
   edits. Save copies under `~/.local/state/oasis/fastdds-rollout/` on each
   host. Keep the old releases runnable. Check disk space. Apply the
   changes to matching sources for each release, preserving local edits.
2. Stage the shared library against **each host's own Lyrical underlay**.
   The normal ROS dependency build applies the patch. For a targeted Linux
   build use a fresh directory outside the running install. From OASIS,
   with `stage` set to that absolute directory, run the following once.

   ```bash
   ros=$PWD/ros-ws/ros2-desktop-lyrical
   mkdir -p "$stage/src"
   git -C "$ros/src/ros2/rmw_fastrtps" archive HEAD rmw_fastrtps_shared_cpp |
     tar -x -C "$stage/src"
   (cd "$stage/src" && git apply "$OLDPWD"/oasis_tooling/config/rmw_fastrtps/*.patch)
   source "$ros/install/setup.bash"
   (cd "$stage" && colcon build --merge-install --base-paths src \
     --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF)
   source "$stage/install/local_setup.bash"
   ```

3. Build the affected Python packages in a fresh overlay against the
   corresponding OASIS release. Source the original setup, the staged
   RMW local setup, then the new overlay's local setup in that order.
   Run the isolated test. Use that same sequence in a release setup
   script for each service. Point `OASIS_ENV` at it or adjust the setup
   path in custom commands. Check the effective `ros2 pkg prefix`, helper
   and XML files as the service user. Retire obsolete stock XML pins
   such as `98-oasis-fastdds.conf` when they point to a different prefix.
   Audit any real operator profile separately.

   For a matching source tree, a fresh Python overlay can be built as
   follows. Use a separate stage for each retained release. Set `base` to
   that release's absolute setup script.

   ```bash
   source "$base"
   source "$stage/install/local_setup.bash"
   colcon --log-base "$stage/overlay-log" build --merge-install \
     --base-paths oasis_drivers_py oasis_control oasis_perception_py oasis_home \
     --build-base "$stage/overlay-build" --install-base "$stage/overlay"
   source "$stage/overlay/local_setup.bash"
   python3 -m oasis_drivers.launch.fastdds
   timeout 100 bash oasis_drivers_py/test/network/isolated.sh
   ```

4. Start with MegaPegasus (`oceanplatform`, enp86s0). Keep the telemetry-only
   driver launch and the perception overlays. Wrap the custom telemetry
   command with `python3 -m oasis_drivers.launch.fastdds` after sourcing
   the release. Include Kodi, drivers, perception, control, UPS and the
   user room observer. For the latter prepend
   `python3 -P -m oasis_drivers.launch.fastdds` to the observer command so
   the partial package in its working directory cannot hide the helper.
5. After verifying the sender, repeat on Cinder (`nas`, enp3s0). Drivers
   and perception used the retained `vision-container-nas-20261213/pattern`
   install at inspection. Rebuild that overlay with its existing features.
   Check the vision container gets the generated Kinect sibling. Include
   Kodi, UPS, the room observer and the separate TV location service.
   Wrap the TV executable too. Leave inactive control stopped.
6. After approval, reload changed unit definitions and restart only the
   previously active affected units one at a time. Check the user manager
   separately. Inspect each child's `/proc/PID/environ`, `/proc/PID/maps`
   and `ss -unp`. Require the staged `librmw_fastrtps_shared_cpp`, current
   Fast DDS, correct profile, expected UDP sockets and no XML errors.
   Check active GUIDs on the wire, including any standalone tools.

On each host set `nic` and `lan` to its verified interface and current IPv4
address. Capture positive discovery and check **all** off-subnet RTPS
destinations, including new VPN assignments. Repeat on VPN interfaces as
appropriate. Check routes and WAN counters alongside the capture.

```bash
sudo -n tshark -ni "$nic" -a duration:15 -f "src host $lan and udp port 7400" \
  -T fields -e rtps.guidPrefix -e rtps.locator.ipv4 -e rtps.locator.port | sort -u
sudo -n tshark -ni any -a duration:10 -c 5 \
  -f 'udp and not dst net 192.168.0.0/24 and not dst net 127.0.0.0/8 and not dst net 224.0.0.0/4 and udp[8:4]=0x52545053' \
  -T fields -e ip.src -e ip.dst -e udp.dstport -e udp.length
```

Require advancing camera and telemetry samples at their actual consumers,
normal rates and frame age against baseline, and responsive Kodi controls.
With approval, repeat through PIA connection, server changes, disconnect,
reconnect and service startup while connected. Stop validation on unexpected
traffic, missing participants or degraded delivery. Keep mitigation in place.

For rollback, restore the saved setup paths, launchers, profile settings
and unit drop-ins on the affected host, reload definitions and restart
only the previously active changed units with approval. Verify mapped
libraries, child environments, LAN delivery and captures again. Reverting
the sender restores exposure to stale locators. Avoid further VPN trials
until the protections are verified again.
