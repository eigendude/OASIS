# Uno simulation

Start with a bootstrapped oasis_mcu checkout and the usual OASIS build
environment. Install simavr development headers and library on the host.
From the oasis_mcu directory run these commands.

```sh
out=$(mktemp -d)
cmake -S . -B "$out/uno" -G 'Unix Makefiles' \
  -DOASIS_MCU_PROFILE=conductor -DARDUINO_INSTALL_PATH="$PWD/arduino-1.8.19" \
  '-DCMAKE_TRY_COMPILE_PLATFORM_VARIABLES=ARDUINO_INSTALL_PATH;ARDUINO_BOARD_OPTIONS_FILE;ARDUINO_VARIANT;ARDUINO_BOARD'
cmake --build "$out/uno" --target telemetrix_node
cmake -S test -B "$out/host" -DFIRMWARE_BUILD="$out/uno"
cmake --build "$out/host"
ctest --test-dir "$out/host" -V
```

The host reads the application HEX and simulates serial input at the
Uno clock rate. The conductor test watches D4 and D5, including the last
rising edge after an interrupted packet. No serial device or upload target
is used. The bootloader, reset transients and external bridge are outside
this model.

For Falcon, repeat in a fresh build directory with
`-DOASIS_MCU_PROFILE=engineer`. The test checks the D3 pulse range,
full and off modes, and the CPU estimate over a complete 1.8 s pulse
before and after interval replay and a reporting pause.

### Uno resource reports

Both Uno profiles append a CPU estimate to the six big-endian 24-bit
fields in Telemetrix memory report 21. The last byte is 0–100 percent
or 255 while the first timing block fills. The scheduler continuously
polls. The estimate measures lost polling capacity relative to the fastest
block of 16 passes since boot. Measurement begins before the bridge
configures the workload. Replaying the interval discards a partial window
and retains the fastest block. Serial waits and interrupts count as load.
Work present in every block since boot can still be underestimated.

The Falcon idle LED updates at most once every 4 ms. Compare the pulse
with a steady LED at the same reporting interval. Check the D3 duty cycle
as well as the percentage so a stopped animation cannot pass as a saving.

Check the SRAM total against static data, heap span, stack and free gap.
The stack pointer is an address in the AVR data space. The free gap
includes the byte at SP. The HUD shows total minus the gap.
Check both `/oasis/conductor/system_telemetry` and
`/oasis/engineer/system_telemetry` at the display. Legacy packets
still provide RAM. Temperature and missing CPU readings are NaN.
