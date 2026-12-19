# Conductor simulation

Start with a bootstrapped oasis_mcu checkout and the usual OASIS build
environment. Install simavr development headers and library on the host
(tested with 1.7). From the oasis_mcu directory run these commands.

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
Uno clock rate. It watches D4 and D5, including the last rising edge after
an interrupted packet. No serial device or upload target is used. The
bootloader, reset transients and external bridge are outside this model.

### Unloaded voltage burst

For the isolated bench image only, add `-DOASIS_RAIL_BURST=ON` to the
conductor configure command. Reconfigure the host tests too. The option is
off by default. The image captures at every observed D5 enable transition.
Restore the ordinary image before returning to service.

Each burst uses one tap, A4 forward or A3 reverse, selected at the rising
write. Repeated duty renewals do not retrigger. After the protected write
the observer reads Timer0's compare interrupt enable, OCR0B and D4. This
identifies a programmed count, not pin continuity. A watchdog cutoff on
its own has no write timestamp. Reject incomplete or interrupted records.
The sensor task polls between commands. Stalls and normal ADC scans can
leave gaps. Use individual conversion start times.

Read the existing Telemetrix DEBUG_PRINT records as ID plus 16-bit value.
IDs 240–243 give sequence and count (one byte each), high then low words
of the Uno micros() origin, then rising flag and tap number. In a sample
triple the top 14 bits are elapsed 4 µs ticks and the bottom 10 are the
ADC code. ID 244 carries the sample count and XOR of the sample bytes.
Check sequence, count, checksum and time ordering before analysis. See the
[installed measurement](../../docs/station-traction.md#unloaded-bursts).
