# Router Wi-Fi telemetry

The OASIS Home Assistant bridge can collect Wi-Fi statistics from an ASUS
router with the Broadcom `wl` utility. The bridge polls the router over SSH
every 30 seconds and publishes a timestamped `diagnostic_msgs/msg/DiagnosticArray`
on `/oasis/homeassistant/wifi`. Each poll enumerates the current radios, their
BSS interfaces, and associated clients. All queries run on the serving channel.

## Enable on the Home Assistant host

Build and install the updated `oasis_home` package in your usual OASIS workspace.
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
ros2 topic echo /oasis/homeassistant/wifi --once
```

For a foreground launch, set the same environment variable before running
`ros2 launch oasis_home home_launch.py`. An empty destination disables polling.

## Read a report

- `wifi/radio/<radio>` includes the channel specification, total busy percentage,
  in-BSS, other-BSS, transmit airtime percentages and noise floor (dBm).
  The weekday and ISO local time use the Home Assistant host's timezone.
- `wifi/bss/<radio>/<interface>` gives the count of currently associated clients
  on that interface. A successful empty association list has count zero.
- `wifi/station/<radio>/<interface>/<MAC>` includes signal strength (dBm),
  the most recent TX and RX PHY rates (kbps), unicast TX and data RX byte
  counters, TX retries, and retry-exhausted packets when the driver supplies
  them. TX and RX are relative to the router. Counters can reset on reassociation.
- An SSH failure produces an error status for the router. An unreadable radio,
  BSS, or station produces an error on that entry. Subsequent polls retry.
