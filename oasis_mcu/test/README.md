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
