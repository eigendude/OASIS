/*
 *  Copyright (C) 2026 Garrett Brown
 *  This file is part of OASIS - https://github.com/eigendude/OASIS
 *
 *  SPDX-License-Identifier: Apache-2.0
 *  See the file LICENSE.txt for more information.
 */

#include "Acs37800PowerMeterNode.hpp"

#ifdef __linux__
#include "power_meter/LinuxI2cDeviceProbe.hpp"
#endif
#include "power_meter/RaspberryPiI2cConfig.hpp"
#include "power_meter/ScanSchedule.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp_components/register_node_macro.hpp>

using OASIS::PowerMeter::Sample;
using OASIS::ROS::Acs37800PowerMeterNode;

namespace
{
// ROS parameters
constexpr const char* DEFAULT_NODE_NAME = "acs37800_power_meter";

// Timing parameters
constexpr const char* PARAM_PUBLISH_RATE_HZ = "publish_rate_hz";
constexpr double DEFAULT_PUBLISH_RATE_HZ = 10.0;

// Hardware parameters
constexpr const char* PARAM_BOOT_CONFIG_PATH = "boot_config_path";
constexpr const char* PARAM_I2C_SYSFS_ROOT = "i2c_sysfs_root";
constexpr const char* PARAM_MUX_ADDRESS = "mux_address";
constexpr const char* PARAM_POWER_METER_ADDRESS = "power_meter_address";
constexpr const char* PARAM_POWER_METER_IDS = "power_meter_ids";
constexpr const char* DEFAULT_BOOT_CONFIG_PATH = "/boot/firmware/config.txt";
constexpr const char* DEFAULT_I2C_SYSFS_ROOT = "/sys/bus/i2c/devices";
constexpr int DEFAULT_MUX_ADDRESS = 0x70;
constexpr int DEFAULT_POWER_METER_ADDRESS = 0x60;

// ACS37800 conversion and runtime policy parameters
constexpr const char* PARAM_CURRENT_SENSE_RANGE_AMPS = "current_sense_range_amps";
constexpr const char* PARAM_VOLTAGE_DIVIDER_RESISTANCE_OHMS = "voltage_divider_resistance_ohms";
constexpr const char* PARAM_VOLTAGE_SENSE_RESISTANCE_OHMS = "voltage_sense_resistance_ohms";
constexpr const char* PARAM_EXPECTED_CRS_SNS = "expected_crs_sns";
constexpr const char* PARAM_DISCONNECT_AFTER_FAILURES = "disconnect_after_failures";
constexpr const char* PARAM_FILTER_LENGTH = "filter_length";
constexpr const char* PARAM_RMS_SAMPLE_COUNT = "rms_sample_count";
constexpr unsigned MAX_FILTER_LENGTH = 16;

std::string HexAddress(int address)
{
  std::ostringstream stream;
  stream << "0x" << std::hex << address;
  return stream.str();
}

#ifdef __linux__
std::unique_ptr<OASIS::PowerMeter::IAcs37800Device> MakeDevice(
    const std::string& path, int address, const OASIS::PowerMeter::Acs37800Config& config)
{
  return std::make_unique<OASIS::PowerMeter::Acs37800Device>(path, address, config);
}

#endif

std::uint8_t ToMessageStatus(OASIS::PowerMeter::Status status)
{
  switch (status)
  {
    case OASIS::PowerMeter::Status::Ok:
      return oasis_msgs::msg::PowerMeterV3::STATUS_OK;
    case OASIS::PowerMeter::Status::Stale:
      return oasis_msgs::msg::PowerMeterV3::STATUS_STALE;
    case OASIS::PowerMeter::Status::Disconnected:
      return oasis_msgs::msg::PowerMeterV3::STATUS_DISCONNECTED;
    case OASIS::PowerMeter::Status::Error:
      return oasis_msgs::msg::PowerMeterV3::STATUS_ERROR;
  }

  throw std::invalid_argument("Unknown power-meter status");
}
} // namespace

#ifdef __linux__
Acs37800PowerMeterNode::Acs37800PowerMeterNode(const rclcpp::NodeOptions& options)
  : Acs37800PowerMeterNode(
        options, std::make_unique<OASIS::PowerMeter::LinuxI2cDeviceProbe>(), MakeDevice)
{
}

Acs37800PowerMeterNode::Acs37800PowerMeterNode(
    const rclcpp::NodeOptions& options, std::unique_ptr<OASIS::PowerMeter::II2cDeviceProbe> probe)
  : Acs37800PowerMeterNode(options, std::move(probe), MakeDevice)
{
}

#endif
Acs37800PowerMeterNode::Acs37800PowerMeterNode(
    const rclcpp::NodeOptions& options,
    std::unique_ptr<OASIS::PowerMeter::II2cDeviceProbe> probe,
    DeviceFactory device_factory)
  : rclcpp::Node(DEFAULT_NODE_NAME, options),
    m_probe(std::move(probe)),
    m_deviceFactory(std::move(device_factory))
{
  if (!m_probe)
    throw std::invalid_argument("I2C device probe must not be null");
  if (!m_deviceFactory)
    throw std::invalid_argument("ACS37800 device factory must not be empty");

  ReadConfig();
  if (const char* path = std::getenv("OASIS_METER_SIGNED_SOCKET"))
  {
    m_signed.Configure(path);
  }
  DiscoverPowerMeters();
  m_epoch = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::system_clock::now().time_since_epoch())
                .count();

  const auto measurement_period = std::chrono::duration<double>(1.0 / m_publishRateHz);
  const auto measurement_period_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(measurement_period);
  if (measurement_period_ns.count() <= 0)
    throw std::invalid_argument("publish_rate_hz is too large to represent as a timer period");

  CreatePublishers();
  // Sharing the container executor can delay even the start of the scan.
  // Deliver both reports on a single ordered writer.
  m_acquisition = std::jthread(
      [this, measurement_period_ns](std::stop_token stop)
      {
        OASIS::PowerMeter::ScanSchedule::RunTimed(
            stop, measurement_period_ns,
            [this](auto next)
            {
              if (!rclcpp::ok(get_node_base_interface()->get_context()))
                return false;
              try
              {
                const auto stamp = PublishMeasurements();
                if (m_signed.Enabled())
                  ObserveSigned(stamp, next);
                return true;
              }
              catch (const std::exception& error)
              {
                // A failed ordered writer cannot safely resume mid-stream
                RCLCPP_FATAL(get_logger(), "Meter acquisition stopped: %s", error.what());
                return false;
              }
            });
      });
}

void Acs37800PowerMeterNode::ReadConfig()
{
  declare_parameter(PARAM_PUBLISH_RATE_HZ, DEFAULT_PUBLISH_RATE_HZ);
  declare_parameter(PARAM_BOOT_CONFIG_PATH, DEFAULT_BOOT_CONFIG_PATH);
  declare_parameter(PARAM_I2C_SYSFS_ROOT, DEFAULT_I2C_SYSFS_ROOT);
  declare_parameter(PARAM_MUX_ADDRESS, DEFAULT_MUX_ADDRESS);
  declare_parameter(PARAM_POWER_METER_ADDRESS, DEFAULT_POWER_METER_ADDRESS);
  declare_parameter<std::vector<std::string>>(PARAM_POWER_METER_IDS, std::vector<std::string>{});
  declare_parameter(PARAM_CURRENT_SENSE_RANGE_AMPS, 30.0);
  declare_parameter(PARAM_VOLTAGE_DIVIDER_RESISTANCE_OHMS, 2000000.0);
  declare_parameter(PARAM_VOLTAGE_SENSE_RESISTANCE_OHMS, 8200.0);
  declare_parameter(PARAM_EXPECTED_CRS_SNS, 4);
  declare_parameter(PARAM_DISCONNECT_AFTER_FAILURES, 3);
  declare_parameter(PARAM_FILTER_LENGTH, 3);
  declare_parameter(PARAM_RMS_SAMPLE_COUNT, 1023);

  m_publishRateHz = get_parameter(PARAM_PUBLISH_RATE_HZ).as_double();
  m_bootConfigPath = get_parameter(PARAM_BOOT_CONFIG_PATH).as_string();
  m_i2cSysfsRoot = get_parameter(PARAM_I2C_SYSFS_ROOT).as_string();
  m_muxAddress = static_cast<int>(get_parameter(PARAM_MUX_ADDRESS).as_int());
  m_powerMeterAddress = static_cast<int>(get_parameter(PARAM_POWER_METER_ADDRESS).as_int());
  m_powerMeterIds = get_parameter(PARAM_POWER_METER_IDS).as_string_array();
  m_deviceConfig.current_sense_range_amps =
      get_parameter(PARAM_CURRENT_SENSE_RANGE_AMPS).as_double();
  m_deviceConfig.voltage_divider_resistance_ohms =
      get_parameter(PARAM_VOLTAGE_DIVIDER_RESISTANCE_OHMS).as_double();
  m_deviceConfig.voltage_sense_resistance_ohms =
      get_parameter(PARAM_VOLTAGE_SENSE_RESISTANCE_OHMS).as_double();
  const auto expected_crs_sns = get_parameter(PARAM_EXPECTED_CRS_SNS).as_int();
  const auto disconnect_after_failures = get_parameter(PARAM_DISCONNECT_AFTER_FAILURES).as_int();
  const auto filter_length = get_parameter(PARAM_FILTER_LENGTH).as_int();
  const auto count = get_parameter(PARAM_RMS_SAMPLE_COUNT).as_int();
  // Check before narrowing ROS int64 to the ten-bit hardware field
  if (count < 4 || count > 1023)
    throw std::invalid_argument("rms_sample_count must be in [4, 1023]");
  m_deviceConfig.rms_sample_count = static_cast<unsigned>(count);
  if (expected_crs_sns < 0 || expected_crs_sns > 7)
    throw std::invalid_argument("expected_crs_sns must be in [0, 7]");
  if (disconnect_after_failures <= 0)
    throw std::invalid_argument("disconnect_after_failures must be positive");
  if (filter_length < 1 || filter_length > MAX_FILTER_LENGTH)
    throw std::invalid_argument("filter_length must be in [1, 16]");
  m_deviceConfig.expected_crs_sns = static_cast<unsigned>(expected_crs_sns);
  m_disconnectAfterFailures = static_cast<unsigned>(disconnect_after_failures);
  m_filterLength = static_cast<unsigned>(filter_length);

  OASIS::PowerMeter::ValidatePublishRate(m_publishRateHz);
  OASIS::PowerMeter::ValidateI2cAddress(m_muxAddress, PARAM_MUX_ADDRESS);
  OASIS::PowerMeter::ValidateI2cAddress(m_powerMeterAddress, PARAM_POWER_METER_ADDRESS);
  OASIS::PowerMeter::ValidateAcs37800Config(m_deviceConfig);
}

void Acs37800PowerMeterNode::DiscoverPowerMeters()
{
  const auto boot_config =
      OASIS::PowerMeter::ParseRaspberryPiI2cConfig(m_bootConfigPath, m_muxAddress);
  RCLCPP_INFO(get_logger(), "Parsed PCA9548 overlay from %s: mux address %s",
              m_bootConfigPath.c_str(), HexAddress(boot_config.mux_address).c_str());

  const auto mux = OASIS::PowerMeter::DiscoverMuxDevice(m_i2cSysfsRoot, m_muxAddress);
  RCLCPP_INFO(get_logger(), "Discovered PCA9548 mux: parent bus %d, address %s", mux.parent_bus,
              HexAddress(mux.address).c_str());
  const auto channels = OASIS::PowerMeter::DiscoverMuxChannels(mux);
  for (const auto& channel : channels)
  {
    RCLCPP_INFO(get_logger(), "Probing mux channel %d via %s at address %s", channel.channel,
                channel.device_path.c_str(), HexAddress(m_powerMeterAddress).c_str());
  }
  const auto adapters =
      OASIS::PowerMeter::ProbeDevicesOnMux(channels, m_powerMeterAddress, *m_probe);

  std::set<int> detected_channels;
  for (const auto& adapter : adapters)
    detected_channels.insert(adapter.channel);
  for (const auto& channel : channels)
  {
    if (detected_channels.contains(channel.channel))
    {
      RCLCPP_INFO(get_logger(), "Power meter detected on mux channel %d via %s", channel.channel,
                  channel.device_path.c_str());
    }
    else
    {
      RCLCPP_INFO(get_logger(), "No power meter detected on mux channel %d via %s", channel.channel,
                  channel.device_path.c_str());
    }
  }
  if (adapters.empty())
  {
    throw std::runtime_error("No power meters responded at address " +
                             HexAddress(m_powerMeterAddress) +
                             " on the discovered PCA9548 mux channels");
  }

  ValidatePowerMeterIds(adapters.size());

  // One installation row per ID, in increasing mux order. The physical
  // range cannot be inferred from crs_sns. Require it independently.
  const auto inventory = declare_parameter<std::vector<std::int64_t>>("expected_inventory",
                                                                      std::vector<std::int64_t>{});
  constexpr auto fields = 7U;
  if (inventory.size() != fields * adapters.size())
    throw std::invalid_argument("Require mux, IPR and five installation words per meter");

  m_powerMeters.reserve(adapters.size());
  for (std::size_t index = 0; index < adapters.size(); ++index)
  {
    const std::string& id = m_powerMeterIds[index];
    std::unique_ptr<OASIS::PowerMeter::IAcs37800Device> device;
    try
    {
      const auto* row = inventory.data() + fields * index;
      if (row[0] != adapters[index].channel || row[1] != m_deviceConfig.current_sense_range_amps)
        throw std::invalid_argument("observed mux " + std::to_string(adapters[index].channel) +
                                    ", configured IPR " +
                                    std::to_string(m_deviceConfig.current_sense_range_amps) +
                                    " A, inventory expected mux " + std::to_string(row[0]) +
                                    " and " + std::to_string(row[1]) + " A");
      auto config = m_deviceConfig;
      auto& words = config.expected_bank.emplace();
      for (unsigned i = 0; i < words.size(); ++i)
      {
        if (row[i + 2] < 0 || row[i + 2] > UINT32_MAX)
          throw std::invalid_argument("invalid installation word " + std::to_string(i));
        words[i] = row[i + 2];
      }
      device = m_deviceFactory(adapters[index].device_path, m_powerMeterAddress, config);
      if (!device)
        throw std::runtime_error("device factory returned null");
      const auto& verified = device->GetInfo();
      if (!verified.valid || verified.bank != words)
        throw std::runtime_error("missing or inconsistent locked installation readback on mux " +
                                 std::to_string(row[0]));
    }
    catch (const std::exception& error)
    {
      throw std::invalid_argument("Power meter '" + id + "': " + error.what());
    }

    const auto& info = device->GetInfo();
    RCLCPP_INFO(get_logger(),
                "Power meter '%s': parent bus %d, mux channel %d, adapter %s, "
                "address %s, current range %.0f A, crs_sns %u, bypass_n_en=%d, n=%u, "
                "RMS window=%.6g ms, divider=%.9g ohm, sense=%.9g ohm, "
                "voltage multiplier=%.9g, filter length=%u, current config=0x%08x, locked RMS "
                "readback=0x%08x, rate=%.6g Hz, PACTIVE scale=1.42",
                id.c_str(), mux.parent_bus, adapters[index].channel,
                adapters[index].device_path.c_str(), HexAddress(m_powerMeterAddress).c_str(),
                m_deviceConfig.current_sense_range_amps, info.crs_sns, info.bypass_n_en,
                info.rms_sample_count, info.rms_window_milliseconds,
                m_deviceConfig.voltage_divider_resistance_ohms,
                m_deviceConfig.voltage_sense_resistance_ohms, info.voltage_multiplier,
                m_filterLength, info.bank[0], info.bank[4], m_publishRateHz);
    m_powerMeters.push_back({id,
                             mux.parent_bus,
                             adapters[index].channel,
                             m_powerMeterAddress,
                             adapters[index],
                             std::move(device),
                             nullptr,
                             nullptr,
                             0,
                             false,
                             OASIS::PowerMeter::SampleMovingAverage(m_filterLength),
                             {}});
  }
}

void Acs37800PowerMeterNode::ValidatePowerMeterIds(std::size_t discovered_meter_count) const
{
  if (m_powerMeterIds.size() != discovered_meter_count)
  {
    throw std::invalid_argument(
        "power_meter_ids contains " + std::to_string(m_powerMeterIds.size()) + " IDs, but " +
        std::to_string(discovered_meter_count) + " power meters were discovered");
  }

  std::set<std::string> seen_ids;
  for (std::size_t index = 0; index < m_powerMeterIds.size(); ++index)
  {
    const std::string& id = m_powerMeterIds[index];
    if (id.empty())
    {
      throw std::invalid_argument("power_meter_ids contains an empty ID at index " +
                                  std::to_string(index));
    }
    if (!seen_ids.insert(id).second)
      throw std::invalid_argument("power_meter_ids contains duplicate ID '" + id + "'");
  }
}

void Acs37800PowerMeterNode::CreatePublishers()
{
  for (PowerMeterInstance& meter : m_powerMeters)
  {
    meter.publisher =
        create_publisher<oasis_msgs::msg::PowerMeterV3>(meter.id + "/v3", rclcpp::SensorDataQoS());
    meter.unfiltered = create_publisher<oasis_msgs::msg::PowerMeterV3>(meter.id + "/v3/unfiltered",
                                                                       rclcpp::SensorDataQoS());
  }
}

std::int64_t Acs37800PowerMeterNode::PublishMeasurements()
{
  using Message = oasis_msgs::msg::PowerMeterV3;
  std::vector<std::pair<Message, Message>> scan;
  scan.reserve(m_powerMeters.size());
  ++m_sequence;
  // Read both feeders before any DDS call. Preserve the actual scan start
  // even when publication of the previous scan is still in progress.
  const rclcpp::Time timestamp = now();
  for (PowerMeterInstance& meter : m_powerMeters)
  {
    Sample sample;
    Sample raw_sample;
    bool words_present = false;
    try
    {
      sample = meter.device->ReadSample();
      raw_sample = sample;
      words_present = true;
      const double raw_apparent_power = raw_sample.voltage * raw_sample.current;
      if (meter.invariant_monitor.Evaluate(raw_sample, 0.1))
      {
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "Power meter '%s' raw sample violates |pactive| <= vrms*irms: "
            "raw pactive=%.9g W, raw apparent=%.9g VA, reg 0x20=0x%08x, "
            "reg 0x21=0x%08x (count=%llu)",
            meter.id.c_str(), raw_sample.power, raw_apparent_power,
            raw_sample.raw_voltage_current_register, raw_sample.raw_power_register,
            static_cast<unsigned long long>(meter.invariant_monitor.GetViolationCount()));
      }
      sample = meter.filter.Update(raw_sample);
      const auto& diagnostics = meter.device->GetDiagnostics();
      if (meter.consecutive_failures > 0)
      {
        RCLCPP_INFO(get_logger(), "Power meter '%s' recovered after %u failed reads%s",
                    meter.id.c_str(), meter.consecutive_failures,
                    meter.was_disconnected ? " from disconnected state" : "");
      }
      meter.consecutive_failures = 0;
      meter.was_disconnected = false;
      RCLCPP_DEBUG(get_logger(),
                   "Power meter '%s' adapter %s mux channel %d: "
                   "reg 0x20=0x%08x vrms=%.9g V irms=%.9g A, "
                   "reg 0x21=0x%08x pactive=%.9g W apparent=%.9g VA, "
                   "reg 0x2D=0x%08x fault=%d, attempts=%llu first=%llu retries=%llu "
                   "exhaustions=%llu",
                   meter.id.c_str(), meter.adapter.device_path.c_str(), meter.mux_channel,
                   raw_sample.raw_voltage_current_register, raw_sample.voltage, raw_sample.current,
                   raw_sample.raw_power_register, raw_sample.power, raw_apparent_power,
                   raw_sample.raw_fault_register, raw_sample.overcurrent,
                   static_cast<unsigned long long>(diagnostics.coherent_read_attempts),
                   static_cast<unsigned long long>(diagnostics.successful_first_attempt_reads),
                   static_cast<unsigned long long>(diagnostics.coherence_retries),
                   static_cast<unsigned long long>(diagnostics.coherence_retry_exhaustions));
    }
    catch (const std::exception& error)
    {
      if (const auto* rejected = dynamic_cast<const OASIS::PowerMeter::AmbiguousIrms*>(&error))
      {
        raw_sample = rejected->original;
        words_present = true;
      }
      ++meter.consecutive_failures;
      meter.filter.Reset();
      const bool disconnected = meter.consecutive_failures >= m_disconnectAfterFailures;
      if (disconnected && !meter.was_disconnected)
      {
        RCLCPP_ERROR(get_logger(),
                     "Power meter '%s' disconnected after %u consecutive failed reads",
                     meter.id.c_str(), meter.consecutive_failures);
      }
      meter.was_disconnected = disconnected;
      sample.voltage = std::numeric_limits<double>::quiet_NaN();
      sample.current = std::numeric_limits<double>::quiet_NaN();
      sample.power = std::numeric_limits<double>::quiet_NaN();
      sample.voltage_variance = 0.0;
      sample.current_variance = 0.0;
      sample.power_variance = 0.0;
      sample.overcurrent = raw_sample.overcurrent;
      sample.status =
          disconnected ? OASIS::PowerMeter::Status::Disconnected : OASIS::PowerMeter::Status::Error;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Power meter '%s' read failed (%u consecutive): %s", meter.id.c_str(),
                            meter.consecutive_failures, error.what());
    }

    oasis_msgs::msg::PowerMeterV3 message;
    const auto& info = meter.device->GetInfo();
    message.contract = Message::IRMS_Q16;
    message.epoch_ns = info.valid ? m_epoch : 0;
    message.sequence = m_sequence;
    message.verified_scan = info.verified_scan;
    message.mux_channel = meter.mux_channel;
    message.range_amperes = m_deviceConfig.current_sense_range_amps;
    message.filter_length = m_filterLength;
    message.filter_count = meter.filter.Count();
    message.filtered = true;
    message.words_present = words_present;
    message.voltage_current_word = raw_sample.raw_voltage_current_register;
    message.active_power_word = raw_sample.raw_power_register;
    message.fault_word = raw_sample.raw_fault_register;
    message.bank = info.bank;
    message.header.stamp = timestamp;
    message.header.frame_id = meter.id;
    message.voltage = sample.voltage;
    message.voltage_variance = sample.voltage_variance;
    message.current = sample.current;
    message.current_variance = sample.current_variance;
    message.power = sample.power;
    message.power_variance = sample.power_variance;
    message.overcurrent = sample.overcurrent;
    message.status = ToMessageStatus(sample.status);
    if (m_signed.Enabled())
    {
      meter.diagnostic_raw = raw_sample;
      meter.diagnostic_filtered = sample;
    }
    auto& raw = scan.emplace_back(message, message).second;
    raw.filtered = false;
    if (sample.status == OASIS::PowerMeter::Status::Ok)
    {
      raw.filter_count = 1;
      raw.voltage_variance = raw_sample.voltage_variance;
      raw.power_variance = raw_sample.power_variance;
      raw.voltage = raw_sample.voltage;
      raw.current = raw_sample.current;
      raw.power = raw_sample.power;
      raw.overcurrent = raw_sample.overcurrent;
      raw.current_variance = raw_sample.current_variance;
    }
  }

  // Publish the safety channels first. Raw copies use the same status
  // and stamp without graph queries, further bus reads or filter updates.
  m_writer.Submit(
      [this, scan = std::move(scan)]()
      {
        for (std::size_t i = 0; i < scan.size(); ++i)
          m_powerMeters[i].publisher->publish(scan[i].first);
        for (std::size_t i = 0; i < scan.size(); ++i)
        {
          try
          {
            m_powerMeters[i].unfiltered->publish(scan[i].second);
          }
          catch (const std::exception& error)
          {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Unfiltered meter: %s",
                                 error.what());
          }
        }
      });
  return timestamp.nanoseconds();
}

void Acs37800PowerMeterNode::ObserveSigned(std::int64_t stamp,
                                           std::chrono::steady_clock::time_point next)
{
  using Clock = std::chrono::steady_clock;
  using namespace std::chrono_literals;
  const unsigned slots = m_signed.Slots();
  if (!slots)
    return;
  // Reserve the tail for scheduling jitter and an in-flight transaction.
  // Never catch up missed reads or issue after the cutoff.
  const auto cutoff = next - 5ms;
  const auto start = Clock::now();
  const auto spacing = std::max(Clock::duration::zero(), cutoff - start) / slots;
  for (unsigned slot = 0; slot < slots; ++slot)
  {
    const auto due = start + slot * spacing;
    if (Clock::now() < due)
      std::this_thread::sleep_until(due);
    const auto end = std::min(cutoff, due + spacing);
    for (auto& m : m_powerMeters)
      m_signed.Capture(*m.device, m_deviceConfig, m.mux_channel, stamp, slot, slots, end,
                       m.diagnostic_raw, m.diagnostic_filtered,
                       {m_epoch, m_sequence, m.filter.Count(), m.parent_i2c_bus,
                        m.adapter.adapter_number, m_muxAddress, m.i2c_address});
  }
}

#ifdef __linux__
RCLCPP_COMPONENTS_REGISTER_NODE(OASIS::ROS::Acs37800PowerMeterNode)
#endif
