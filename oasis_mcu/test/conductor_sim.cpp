/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 */

// Run the actual upload image on a virtual Uno. No physical serial interface.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <string_view>
#include <vector>

#include <avr_adc.h>
#include <avr_ioport.h>
#include <avr_uart.h>
#include <sim_avr.h>
#include <sim_hex.h>

namespace
{
// Uno clock in cycles per millisecond
constexpr uint64_t CYCLES_MS = 16000;
avr_t* chip;
avr_irq_t* rx;
uint64_t rises = 0;
uint64_t lastRise = 0;
uint16_t lowWater = 0x900;
bool high = false;
bool reverse = false;
std::vector<uint8_t> bytes;

void Require(bool valid, const char* test)
{
  if (!valid)
  {
    std::fprintf(stderr, "FAIL %s at cycle %llu\n", test,
                 static_cast<unsigned long long>(chip ? chip->cycle : 0));
    std::exit(EXIT_FAILURE);
  }
}

void Pin(avr_irq_t* irq, uint32_t value, void*)
{
  if (irq->irq == IOPORT_IRQ_PIN4)
  {
    reverse = value & 1;
    return;
  }
  if ((value & 1) && !high)
  {
    ++rises;
    lastRise = chip->cycle;
  }
  high = value & 1;
}

void Tx(avr_irq_t*, uint32_t value, void*)
{
  bytes.push_back(static_cast<uint8_t>(value));
}

void Run(uint32_t us)
{
  const uint64_t end = chip->cycle + us * (CYCLES_MS / 1000);
  while (chip->cycle < end)
  {
    const int state = avr_run(chip);
    const uint16_t sp = chip->data[0x5d] | (chip->data[0x5e] << 8);
    if (sp >= 0x100 && sp < lowWater)
      lowWater = sp;
    Require(state != cpu_Crashed && state != cpu_Done, "MCU running");
  }
}

void Send(std::initializer_list<uint8_t> frame)
{
  for (const auto b : frame)
  {
    avr_raise_irq(rx, b);
    // 115200 baud, 8N1. Leave room for inter-byte jitter.
    Run(125);
  }
  Run(4000);
}

// Sample full 100 ms reports after the first, possibly partial window
int PulseLoad()
{
  Run(150000);
  bytes.clear();
  // The ATmega328P drives D3 with the Timer2 channel B compare register
  constexpr uint16_t OCR2B = 0xb4;
  int low = 255;
  int peak = 0;
  int rising = 0;
  int falling = 0;
  int previous = chip->data[OCR2B];
  // Count the crossings of the 55% midpoint over a complete 1.8 s pulse
  constexpr int midpoint = 140;
  for (int i = 0; i < 180; ++i)
  {
    Run(10000);
    const int duty = chip->data[OCR2B];
    if (previous < midpoint && duty >= midpoint)
      ++rising;
    if (previous >= midpoint && duty < midpoint)
      ++falling;
    previous = duty;
    if (duty < low)
      low = duty;
    if (duty > peak)
      peak = duty;
  }
  Require(rising == 1 && falling == 1, "one idle LED cycle in 1.8 seconds");
  Require(low <= 27 && low >= 24 && peak >= 253, "idle LED reaches both brightness limits");
  int total = 0;
  int reports = 0;
  for (size_t i = 0; i + 21 <= bytes.size(); ++i)
  {
    if (bytes[i] != 20 || bytes[i + 1] != 21)
      continue;
    Require(bytes[i + 20] <= 100, "valid CPU estimate");
    total += bytes[i + 20];
    ++reports;
    i += 20;
  }
  Require(reports >= 17, "sustained LED telemetry");
  return (total + reports / 2) / reports;
}

void CheckEngineer()
{
  Send({1, 17});
  Send({5, 55, 0, 0, 0, 100});
  Run(150000);
  Require(bytes.size() == 42 && bytes[20] == 255 && bytes[41] <= 100,
          "warm up before publishing the first CPU estimate");
  // Attach the D3 thruster and start its idle pulse
  Send({8, 67, 2, 0, 0, 0, 1, 0, 3});
  Send({5, 68, 2, 0, 11, 0});
  const int before = PulseLoad();
  // The bridge replays the reporting interval on a retained Uno
  Send({5, 55, 0, 0, 0, 100});
  const int after = PulseLoad();
  std::printf("Idle pulse CPU before and after replay: %d%% and %d%%\n", before, after);
  Require(std::abs(before - after) <= 2, "replay preserves load within two percentage points");
  Require(before > 0 && before < 20, "idle pulse uses less than one fifth of polling capacity");

  // At the endpoints analogWrite disconnects OC2B and drives PORTD directly
  constexpr uint16_t TCCR2A = 0xb0;
  constexpr uint16_t PORTD = 0x2b;
  constexpr uint8_t COM2B1 = 1 << 5;
  constexpr uint8_t D3 = 1 << 3;
  Send({5, 68, 2, 0, 12, 0});
  Require(!(chip->data[TCCR2A] & COM2B1) && (chip->data[PORTD] & D3), "moving LED full");
  Send({5, 68, 2, 0, 10, 0});
  Require(!(chip->data[TCCR2A] & COM2B1) && !(chip->data[PORTD] & D3), "disabled LED off");

  // Resume reporting only after the pulse is running
  Send({5, 55, 0, 0, 0, 0});
  Send({5, 68, 2, 0, 11, 0});
  bytes.clear();
  Run(250000);
  Require(bytes.empty(), "disabled reports stay silent");
  Send({5, 55, 0, 0, 0, 100});
  Require(std::abs(PulseLoad() - before) <= 2, "reporting pause retains the unloaded baseline");
}

void Quiet(const char* test)
{
  const auto initial = rises;
  const bool low = !high;
  Send({4, 3, 5, 0, 32});
  Run(12000);
  Require(low && !high && initial == rises, test);
  std::printf("PASS %s\n", test);
}

void Start()
{
  Send({4, 3, 5, 0, 0});
  const auto initial = rises;
  Send({4, 3, 5, 0, 32});
  Run(10000);
  Require(rises >= initial + 8, "fresh zero then nonzero drives PWM");
}
} // namespace

int main(int argc, char** argv)
{
  Require(argc == 2 || argc == 3, "expected Uno HEX path and optional profile");
  uint32_t size = 0, base = 0;
  auto* code = read_ihex_file(argv[1], &size, &base);
  Require(code && !base && size && size <= 32256, "Uno application image");
  chip = avr_make_mcu_by_name("atmega328p");
  Require(chip && avr_init(chip) == 0, "ATmega328P");
  chip->frequency = CYCLES_MS * 1000;
  avr_loadcode(chip, code, size, base);
  free(code);
  // Capture binary UART packets without echoing them to the test log
  uint32_t flags = 0;
  avr_ioctl(chip, AVR_IOCTL_UART_SET_FLAGS('0'), &flags);
  rx = avr_io_getirq(chip, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_INPUT);
  avr_irq_register_notify(avr_io_getirq(chip, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT), Tx,
                          nullptr);
  for (const auto pin : {IOPORT_IRQ_PIN4, IOPORT_IRQ_PIN5})
    avr_irq_register_notify(avr_io_getirq(chip, AVR_IOCTL_IOPORT_GETIRQ('D'), pin), Pin, nullptr);

  Run(100000);
  if (argc == 3 && std::string_view(argv[2]) == "engineer")
  {
    CheckEngineer();
    avr_terminate(chip);
    return 0;
  }
  Send({3, 1, 5, 1});
  Send({3, 1, 4, 1});
  Require(!rises && !high && !reverse, "startup pins");
  Quiet("startup inhibited");
  Send({2, 0, 42});
  Require(bytes.size() >= 3 && bytes.back() == 42, "Telemetrix loopback");
  Send({3, 2, 4, 1});
  Require(reverse && !high, "reverse at zero");
  Start();
  Send({3, 2, 4, 0});
  Require(!reverse, "forward");
  Quiet("direction change under load inhibits");
  Start();
  const auto beginning = chip->cycle;
  Send({4, 3, 5, 0, 32});
  // Hold a partial frame through timeout and then finish it
  Send({4, 3, 5, 0});
  Run(265000);
  const double delay = double(lastRise - beginning) / CYCLES_MS;
  std::printf("Last PWM rise %.4f ms from final frame start\n", delay);
  Require(delay > 245 && delay < 254 && !high, "250 ms Timer0 cutoff");
  const auto before = rises;
  Send({32});
  Require(before == rises, "late byte");
  Quiet("watchdog expiry and interrupted frame");
  for (const auto& bad : std::initializer_list<std::initializer_list<uint8_t>>{
           {3, 2, 5, 1}, {4, 3, 5, 1, 0}, {3, 3, 5, 0}, {3, 1, 5, 2}, {1, 18}})
  {
    Start();
    Send(bad);
    Quiet("invalid write or reset stays inhibited");
  }
  Start();
  Send({4, 3, 5, 0, 0});
  Require(!high, "final zero");
  for (uint8_t duty : {1, 254, 255})
  {
    Send({4, 3, 5, 0, 0});
    const auto initial = rises;
    Send({4, 3, 5, 0, duty});
    Require(rises > initial && (duty != 255 || high), "endpoint active");
    Run(230000);
    Require(duty != 255 || high, "constant HIGH active before timeout");
    Run(30000);
    Quiet("endpoint expiry and fresh-zero interlock");
  }
  Start();
  avr_reset(chip);
  Run(100000);
  Quiet("hardware reset requires fresh zero");
  Start();
  Send({4, 3, 5, 0, 0});
  Require(!high, "zero after reset");
  std::puts("PASS fresh zero required and non-traction loopback intact");
  avr_terminate(chip);
}
