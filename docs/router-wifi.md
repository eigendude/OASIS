# Router Wi-Fi telemetry

The OASIS Home Assistant bridge can collect Wi-Fi statistics from an ASUS
router with the Broadcom `wl` utility. Every 30 seconds a worker polls the
router over SSH on the serving channels. The bridge publishes one
`oasis_msgs/msg/Wifi` snapshot on `/oasis/router/wifi`. Subscribers using
`diagnostic_msgs/msg/DiagnosticArray` on `/oasis/homeassistant/wifi` need to
change both the topic and the message type.

## Enable on the Home Assistant host

Build and install `oasis_msgs` and `oasis_home` in your OASIS workspace.
Choose an SSH destination (for example, an existing alias named `oasis-router`).
The account running `oasis_home.service` needs a working SSH identity and a
verified known-hosts entry for this destination. You can check the account with
`systemctl show oasis_home.service -p User --value`.

Run the following as that account to verify the router credentials and read access.

```sh
ssh -T -o BatchMode=yes -o StrictHostKeyChecking=yes oasis-router 'nvram get wl_ifnames'
```

Set `OASIS_WIFI_ROUTER=oasis-router` in the service environment to enable polling.
For a systemd installation, run `sudo systemctl edit oasis_home.service` and add

```ini
[Service]
Environment=OASIS_WIFI_ROUTER=oasis-router
```

Restart the service and read a report from a shell with OASIS sourced.

```sh
sudo systemctl restart oasis_home.service
ros2 topic type /oasis/router/wifi
ros2 topic echo /oasis/router/wifi --once --full-length
```

For a foreground launch, set the same environment variable or specify the
bridge's `wifi_router` parameter. An empty SSH destination disables polling.
The separate `wifi_system_id` launch argument sets the bridge parameter of
the same name. It defaults to `router` and selects `/oasis/<wifi_system_id>/wifi`.
For example, this publishes on `/oasis/upstairs/wifi` without moving the plug
or RGB topics.

```sh
OASIS_WIFI_ROUTER=oasis-router ros2 launch oasis_home home_launch.py wifi_system_id:=upstairs
```

## Read a snapshot

`header.stamp` is the ROS publication time. The polling host supplies
`local_time` (ISO 8601 with UTC offset) and `local_weekday` once per poll.
`system_id` identifies the logical router and `router` gives its SSH destination.

- Each entry in `radios` has a radio name, channel specification, busy,
  in-BSS, other-BSS and transmit airtime percentages, and noise in dBm.
- Each radio's `interfaces` contains the primary and virtual BSS interfaces.
  When the interface's `error` is empty, `associated_clients` is the number of
  entries in `clients`. Zero means the query succeeded and nobody is connected.
  A nonempty interface error means the count is unknown.
- Each client has a MAC address, smoothed RSSI in dBm, last TX and RX PHY
  rates in kbps, unicast TX and data RX byte counters, TX retries and packets
  that exhausted retries. TX and RX are relative to the router. The 64-bit
  counters can reset on reassociation.

Check the corresponding `has_*` flag before reading a radio or client
measurement. For example, `has_tx_retries` distinguishes zero retries from
an unavailable counter. An empty `chanspec` means the channel is unavailable.

A failed SSH poll sets the snapshot's `error` and leaves `radios` empty.
Individual query failures set `error` on the affected record. A failed
channel query can still have readable interfaces, and a client whose
statistics failed still counts as associated. The next poll retries.
