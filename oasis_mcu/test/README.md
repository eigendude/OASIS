# Uno simulation

Start with a bootstrapped oasis_mcu checkout and the usual OASIS build
environment. Install simavr development headers and library on the host.
Check the ADC and interrupt timing below for Conductor. From the oasis_mcu
directory run these commands.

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

The Uno profiles append a CPU estimate to the six big-endian 24-bit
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

### Door Uno WiFi Rev2

Door and MegaPegasus select `-DOASIS_MCU_PROFILE=lab`. Use a fresh build
directory and check `megaavr.uno2018`, ATmega4809 and 6,144 bytes of SRAM.
The classic Uno simulator above targets a different chip. The lab profile
disables all optional features and keeps the standard Telemetrix thread,
task scheduler and LED heartbeat.

The [Door bridge](../../oasis_drivers_py/oasis_drivers/hardware/hosts.py)
prefers a paired TCP connection from the Uno. It keeps the mEDBG serial
number and 9,600 baud for fallback. Both links carry Telemetrix. Only the
link that completed RESET receives 1 Hz reports. The same ROS node owns
both links and replays configuration on each switch.

Opening the mEDBG serial port resets this Uno. Wait two seconds after
opening before probing the board. Repeated immediate attempts can keep
resetting the MCU before it joins Wi-Fi. Door retries a missing Wi-Fi
uptime reply once within the 1.5 s deadline. A brief TCP break may
reconnect directly over Wi-Fi. A longer outage brings up USB while
the board rejoins the network.

#### Provision Wi-Fi on Door

Bootstrap the Arduino libraries, build and flash the lab Telemetrix image.
Unprovisioned boards work over USB. To pair the installed board, stop
`oasis_drivers.service` on Door, then run the following from the OASIS
checkout on Door. Restore the previously running service afterward.

```sh
python3 oasis_mcu/scripts/provision_lab_wifi.py OASIS OASIS-faster
```

The first argument is the Uno's 2.4 GHz SSID. The second names Door's
NetworkManager profile with the same passphrase. The script provisions
EEPROM bytes 64–200 with the WLAN settings, Door's WLAN IPv4 address
and a separate board key. The passphrase is readable in EEPROM. Keep
EEPROM dumps private and erase the record before retiring the board.
Reprovision after a credential or Door IP change, or after an EEPROM erase.

Door binds TCP port 31335 on that address. It checks a fresh 32-byte
challenge using HMAC-SHA256 and the pairing key in the owner-only file
`~/.config/oasis/telemetrix-31335.key`. The board initiates the connection.
Use this on the trusted LAN only. Telemetrix frames use plain TCP after
the board identity check.

#### Check both transports

With exclusive serial ownership, check board ID 1, firmware 5.0.0 and
feature mask zero. Compare complete memory packets at idle and during
loopback traffic. Check increasing uptime, exact echoed bytes and the
SRAM sum, then confirm idle CPU returns to baseline. The USB programmer
can verify flash even when the UART drops bytes at 115,200 baud.

With the service stopped, USB command 69 returns report 27 with NINA
connection status, four IPv4 octets and a pairing flag. With the service
running, leave the serial port to the bridge. Check the bridge journal for
the Wi-Fi peer and verify its TCP connection with `ss -tn`. A link loss can
cause a brief reporting gap during the USB handshake and a second gap
when Wi-Fi returns. For a reconnect test, close TCP with reports enabled.
Check that the next connection stays quiet after pairing until RESET,
apart from direct command replies. Verify that only `lab_bridge_door`
publishes telemetry.
Match `/oasis/lab/mcu_memory` and `/oasis/lab/system_telemetry` by header
stamp. Check CPU, used bytes and blank temperature on the LEGO Air Quality
Lab row beneath Door. Air quality measurements come from `airlab`.

### Conductor analog batches

For simavr 1.7, check that a normal ADC conversion takes 13 ADC clocks
and that simultaneous interrupts both run. In `avr_adc.c`, save the
prescaler before scaling the initial sampling delay. Otherwise the
following 11 clocks also get multiplied by two. In `sim_interrupts.c`,
compute the destination slot before popping the interrupt FIFO, since
the pop advances the read index. Run the original image first. Missing
paired reports invalidate the load comparison.

The default test also enables A0 through A4, checks sustained paired
reports across watchdog expiry and rearm, and records the lowest observed
stack pointer. With a simulated 5 V reference, A3 stays at code 255 and
A4 alternates between 511 and 767. Check both sums of squares after
discarding the mux transition. The population SDs should be 0 and 128
codes respectively. See [the Station measurement contract](../../docs/station-traction.md#paired-voltage-scans).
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
