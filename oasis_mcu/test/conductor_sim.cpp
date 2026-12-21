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

#ifdef ENABLE_RAIL_BURST
void CheckBurst(uint8_t before, uint8_t duty, uint8_t pin)
{
  constexpr size_t samples = 56;
  constexpr size_t size = (samples + 9) * 5;
  Run(147000);
  Require(bytes.size() == size, "one complete burst");
  Require(bytes[2] == 240 && bytes[4] == duty && bytes[7] == 241 && bytes[12] == 242 &&
              bytes[17] == 243 && bytes[18] == before && bytes[19] == pin,
          "burst metadata");
  const bool pwm = duty > 0 && duty < 255;
  Require(bytes[22] == 245 && (bytes[23] & 0x33) == (pwm ? 0x23 : 3) && (!pwm || bytes[24] == duty),
          "OC0B mode and compare");
  const uint8_t flags = bytes[28];
  Require(bytes[27] == 246 && bytes[29] == duty && (flags & 0x8f) == 0x83 &&
              bool(flags & 64) == bool(duty) && bool(flags & 16) == (pin == 3) &&
              (pwm || bool(flags & 32) == (duty == 255)),
          "direction, watchdog and PORTD");
  Require(bytes[32] == 247 && bytes[37] == 248, "timing metadata");
  uint8_t check = 0;
  int last = -1;
  for (size_t i = 40; i < size - 5; i += 5)
  {
    Require(bytes[i] == 4 && bytes[i + 1] == 99, "Telemetrix debug triple");
    const int us = bytes[i + 2] * 256 + (bytes[i + 3] & 252);
    Require(us > last && us < 61000, "increasing ADC clock");
    last = us;
    check ^= bytes[i + 2] ^ bytes[i + 3] ^ bytes[i + 4];
  }
  Require(bytes[size - 3] == 244 && bytes[size - 2] == samples && bytes.back() == check,
          "burst count and checksum");
  std::printf("PASS A%u %u to %u through %d us\n", pin, before, duty, last);
  bytes.clear();
}
#endif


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
#ifdef ENABLE_RAIL_BURST
  Send({1, 17});
  Run(200000);
  for (uint8_t dir : {0, 1})
  {
    Send({3, 2, 4, dir});
    bytes.clear();
    uint8_t prior = 0;
    for (uint8_t value : {1, 254, 255, 254, 0, 255, 0})
    {
      Send({4, 3, 5, 0, value});
      Send({4, 3, 5, 0, value});
      CheckBurst(prior, value, dir ? 3 : 4);
      if (value == 255 || value == 0)
        Require(high == bool(value), "digital endpoint");
      prior = value;
    }
    Require(!high, "burst ends low");
  }
#else
  Send({1, 17});
  // Exercise both 24-bit fields, including a sum beyond 16 bits
  chip->avcc = 5000;
  avr_raise_irq(avr_io_getirq(chip, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC3), 1250);
  // Toggle A4 at every conversion. Retaining ten codes must give five
  // of each level, independent of which level was discarded.
  avr_irq_register_notify(
      avr_io_getirq(chip, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_OUT_TRIGGER),
      [](avr_irq_t*, uint32_t, void*)
      {
        static bool upper = false;
        upper = !upper;
        avr_raise_irq(avr_io_getirq(chip, AVR_IOCTL_ADC_GETIRQ, ADC_IRQ_ADC4), upper ? 3750 : 2500);
      },
      nullptr);
  // Memory and CPU every 100 ms alongside 40 ms rail acquisitions
  Send({5, 55, 0, 0, 0, 100});
  Send({2, 16, 40});
  for (uint8_t i = 0; i < 5; ++i)
    Send({6, 1, i, 3, 0, 0, 1});
  Run(60000);
  bytes.clear();
  Start();
  Run(280000);
  Require(!high, "averaging preserves expiry");
  Send({4, 3, 5, 0, 128});
  Require(!high, "averaging preserves inhibit");
  unsigned reports = 0;
  for (size_t i = 0; i + 21 <= bytes.size(); ++i)
  {
    if (bytes[i] != 20 || bytes[i + 1] != 21)
      continue;
    const auto field = [i](size_t offset)
    { return (bytes[i + offset] << 16) | (bytes[i + offset + 1] << 8) | bytes[i + offset + 2]; };
    Require(field(2) == 2048 && field(5) + field(8) + field(11) + field(14) == field(2),
            "static, heap, stack and free account for 2 KiB SRAM");
    Require(bytes[i + 20] > 0 && bytes[i + 20] <= 100, "CPU load during acquisition");
    std::printf("CPU %u%%, SRAM free %u bytes\n", bytes[i + 20], field(14));
    ++reports;
  }
  Require(reports >= 2, "sustained resource reports");
  unsigned scans = 0;
  for (size_t i = 0; i + 57 <= bytes.size(); ++i)
  {
    if (bytes[i] == 56 && bytes[i + 1] == 26 && bytes[i + 2] == 5)
    {
      Require(bytes[i + 18] == 0xa2 && bytes[i + 19] == 10, "paired average format");
      Require(bytes[i + 50] == 2, "ADC typical accuracy in codes");
      for (unsigned tap = 0; tap < 2; ++tap)
      {
        const size_t offset = i + 51 + 3 * tap;
        const unsigned squares =
            (bytes[offset] << 16) | (bytes[offset + 1] << 8) | bytes[offset + 2];
        const size_t group = i + 32 + 8 * tap;
        const unsigned total = (bytes[group] << 8) | bytes[group + 1];
        // simavr truncates millivolts * 1023 / AVCC
        const unsigned low = tap ? 511 : 255;
        const unsigned highCode = tap ? 767 : 255;
        Require(total == 5 * (low + highCode) && squares == 5 * (low * low + highCode * highCode),
                "first and second moments of retained ADC codes");
      }
      ++scans;
    }
  }
  std::printf("Station scans %u in %zu bytes, max stack %u bytes\n", scans, bytes.size(),
              0x900 - lowWater);
  Require(scans >= 5, "sustained paired acquisition");
  Send({4, 3, 5, 0, 0});
  Start();
  Send({4, 3, 5, 0, 0});
  Require(!high, "zero while acquiring");
#endif
  avr_terminate(chip);
}
