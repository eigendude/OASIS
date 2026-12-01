/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "gpio/led_output.hpp"

#include <stdexcept>

#if defined(__linux__) && __has_include(<linux/gpio.h>)
#include <linux/gpio.h>
#endif

#ifdef GPIO_V2_GET_LINE_IOCTL
#include <cerrno>
#include <cstring>
#include <fstream>
#include <string>
#include <system_error>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace OASIS::Visualization
{
namespace
{
#ifdef GPIO_V2_GET_LINE_IOCTL
void Check(int result, const char* operation)
{
  if (result < 0)
    throw std::system_error(errno, std::generic_category(), operation);
}

// BCM2711's line-info ioctl can report "unused input" for active bus pins.
// Check the actual function and kernel mux owner before requesting outputs.
void RequireIdleInput(unsigned int offset)
{
  const std::string directory = "/sys/kernel/debug/pinctrl/fe200000.gpio-pinctrl-bcm2711/";
  const std::string pin = "pin " + std::to_string(offset) + " (gpio" + std::to_string(offset) + ")";
  const auto matches = [&](const char* file, const char* state)
  {
    std::ifstream input(directory + file);
    std::string line;
    while (std::getline(input, line))
      if (line.compare(0, pin.size(), pin) == 0)
        return line.find(state, pin.size()) != std::string::npos;
    return false;
  };
  if (!matches("pins", " function gpio_in ") ||
      !matches("pinmux-pins", "(MUX UNCLAIMED) (GPIO UNCLAIMED)"))
    throw std::runtime_error("cannot verify idle GPIO input on BCM " + std::to_string(offset));
}

class BcmGpioLines final : public GpioLines
{
public:
  ~BcmGpioLines() override { Release(); }

  void Claim(const std::vector<unsigned int>& offsets) override
  {
    if (fd_ >= 0 || offsets.empty() || offsets.size() > GPIO_V2_LINES_MAX)
      throw std::invalid_argument("invalid bulk GPIO request");
    const int chip = open("/dev/gpiochip0", O_RDONLY | O_CLOEXEC);
    Check(chip, "open gpiochip0");
    try
    {
      gpiochip_info chip_info{};
      Check(ioctl(chip, GPIO_GET_CHIPINFO_IOCTL, &chip_info), "read GPIO chip identity");
      if (std::string(chip_info.label) != "pinctrl-bcm2711")
        throw std::runtime_error("gpiochip0 is not the AirLab BCM2711 controller");
      gpio_v2_line_request request{};
      std::strcpy(request.consumer, "oasis-estop-leds");
      request.num_lines = offsets.size();
      request.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
      // Request active-high outputs with every initial value explicitly low
      request.config.num_attrs = 1;
      auto& initial = request.config.attrs[0];
      initial.attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
      for (std::size_t i = 0; i < offsets.size(); ++i)
      {
        const auto offset = offsets[i];
        RequireIdleInput(offset);
        gpio_v2_line_info info{};
        info.offset = offset;
        Check(ioctl(chip, GPIO_V2_GET_LINEINFO_IOCTL, &info), "read GPIO line info");
        if ((info.flags & GPIO_V2_LINE_FLAG_USED) || !(info.flags & GPIO_V2_LINE_FLAG_INPUT) ||
            info.name != "GPIO" + std::to_string(offset))
          throw std::runtime_error("unexpected or occupied BCM line " + std::to_string(offset));
        request.offsets[i] = offset;
        initial.mask |= std::uint64_t{1} << i;
      }
      Check(ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &request), "claim verified LED outputs");
      mask_ = initial.mask;
      fd_ = request.fd;
    }
    catch (...)
    {
      close(chip);
      throw;
    }
    close(chip);
  }

  void Write(std::uint64_t bits) override
  {
    gpio_v2_line_values values{};
    values.mask = mask_;
    values.bits = bits;
    Check(ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &values), "write LED outputs");
  }

  void Release() noexcept override
  {
    if (fd_ >= 0)
    {
      // BCM2711 can retain the output mux after close. Restore the original
      // input direction while the exclusive request is still ours.
      gpio_v2_line_config input{};
      input.flags = GPIO_V2_LINE_FLAG_INPUT;
      while (ioctl(fd_, GPIO_V2_LINE_SET_CONFIG_IOCTL, &input) < 0 && errno == EINTR)
      {
      }
      close(fd_);
      fd_ = -1;
    }
  }

private:
  int fd_{-1};
  std::uint64_t mask_{0};
};
#else
class BcmGpioLines final : public GpioLines
{
public:
  void Claim(const std::vector<unsigned int>&) override
  {
    throw std::runtime_error("LED GPIO output requires the Linux GPIO v2 interface");
  }
  void Write(std::uint64_t) override {}
  void Release() noexcept override {}
};
#endif
} // namespace

std::unique_ptr<GpioLines> MakeBcmGpioLines()
{
  return std::make_unique<BcmGpioLines>();
}
} // namespace OASIS::Visualization
