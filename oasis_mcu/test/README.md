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

### Uno resource reports

Both Uno profiles append a CPU estimate to the six big-endian 24-bit
fields in Telemetrix memory report 21. The last byte is 0–100 percent
or 255 while the first timing block fills. The scheduler continuously
polls. The estimate measures lost polling capacity relative to the fastest
block of 16 passes since reporting was configured. Serial waits and
interrupts count as load. A steady workload present during calibration
can be underestimated.

Check the SRAM total against static data, heap span, stack and free gap.
The stack pointer is an address in the AVR data space. The free gap
includes the byte at SP. The HUD shows total minus the gap.
Check both `/oasis/conductor/system_telemetry` and
`/oasis/engineer/system_telemetry` at the display. Legacy packets
still provide RAM. Temperature and missing CPU readings are NaN.

### Conductor analog batches

The default test also enables A0 through A4, checks sustained paired
reports across watchdog expiry and rearm, and records the lowest observed
stack pointer. See [the Station measurement contract](../../docs/station-traction.md#paired-voltage-scans).
The diagnostic build gives the ADC to the raw observer and retains the
legacy single-read batch. It cannot be used to validate the paired averages.

### Unloaded voltage burst

For the isolated bench image only, add `-DOASIS_RAIL_BURST=ON` to the
conductor configure command. Reconfigure the host tests too. The option is
off by default. Restore the ordinary verified image after the measurement.
The host fixture checks intermediate PWM, digital HIGH, return to LOW,
expiry, rearming and changes between two energized counts in both directions.

The observer snapshots D5 after each protected write. It uses OCR0B only
when OC0B is connected. Otherwise PORTD5 determines LOW or HIGH. D4 selects
A4 forward or A3 reverse. A change supersedes any unfinished record.
Renewals leave the buffer intact. A rejected nonzero request can also
produce a diagnostic record. Watchdog interrupts have no separate timestamp.

The first 24 samples target 1,200 µs spacing. The next 32 target 704 µs,
11/16 of a nominal Timer0 period. Polls do at most one read or one
nonblocking debug write. Check the actual intervals, phase coverage and
ADC time before using a record. Stalls can leave gaps. No capture is
guaranteed if the next change arrives before the record drains.

Each Telemetrix DEBUG_PRINT triple has one ID and a big-endian word.

| ID | Word contents |
|---|---|
| 240 | Wrapping sequence byte and observed drive byte |
| 241, 242 | High and low words of micros() immediately after the write |
| 243 | Previous observed drive and ADC channel |
| 245 | TCCR0A and OCR0B, including stale compare at digital endpoints |
| 246 | Flags and parsed request byte |
| 247 | Time bracketing the protected write in µs, capped at 255 |
| 248 | Sum of conversion wall times in µs, including interruptions |
| 0–238 | Top 14 bits of the triple hold elapsed 4 µs ticks, low 10 bits hold the ADC code |
| 244 | Sample count and XOR of all sample bytes |

Flag bits 0–3 carry the low nibble of TCCR0B. Bits 4 and 5 carry PORTD4
and PORTD5. Bit 6 reports OCIE0B and bit 7 reports DDRD5. Check all
metadata, sequence continuity, count, XOR and ordering at the receiver.
The previous 52-sample format at revision 9e21e0a1 used ID 243 for
rise/tap, omitted IDs 245–248 and recorded enable transitions only.
See the [installed measurement](../../docs/station-traction.md#unloaded-bursts).
