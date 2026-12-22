# Falcon Uno

The engineer bridge runs directly as the main process of
`oasis-falcon-uno.service`. Keep the camera, power and BNO086 stack in
`oasis_drivers.service`. Install `96-retained.conf` on that parent unit
with a launcher that honors `OASIS_FALCON_UNO=external`. For a parent
still pinned to an older overlay, bind the matching updated
`oasis_drivers/launch/driver_nodes.py` over its installed file read-only
in the parent service namespace. Check for a single engineer bridge
whenever changing that overlay.

Install the verified driver Python package under
`/usr/local/lib/oasis/falcon-uno/oasis_drivers`, the executable
`falcon-uno` and [boot helper](../station/boot.py) under
`/usr/local/libexec/oasis`, and the unit under `/etc/systemd/system`.
These files are root-owned. Enable the service for multi-user startup.
Use the [managed Fast DDS profiles](../../../docs/fastdds.md) on both units.
Install the matching profile templates and patched Lyrical RMW first.

The Falcon startup helper checks its hostname, cgroup, USB identity and
exclusive access. On the first cold open the stock ACM driver asserts DTR,
resetting the Uno through its capacitor. The helper waits out the bootloader
and stores the nonblocking 115200 descriptor. A warm restart uses the
store and resumes Telemetrix without opening the port, sending RESET_DATA
or writing Station motor pins. Do not use a software data reset to mimic
an AVR reset. Station keeps its distinct control-line suppression and
boot stop latch.

For a one-time live migration, first verify the existing engineer child
is the sole owner on Falcon and belongs to the parent unit. Keep its
session running while installing the new files. Stage `adopt.py` with
the [retention](../station/retain.py) and boot helpers together in a
root-only runtime directory. Temporarily replace the new unit's
ExecCondition with that script using privileged isolated Python.
Start the dedicated service. The helper duplicates the old file description,
waits for PID 1 to store it, signals just the old child through its pidfd
and waits for the writer to exit. Remove the temporary condition, reload
systemd and confirm the normal boot condition. Never run the adoption
hook during routine restarts.

Verify PID 1 and only the dedicated main process hold the Uno. Check the
retained uptime before and after a warm restart, configuration replay,
1 Hz memory and 10 Hz engineer state. If the store disappears mid-boot,
investigate device identity and USB state before any new serial open.
