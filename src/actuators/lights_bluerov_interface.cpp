// Copyright 2026 Universitat Jaume I - IRSLab / CIRTESU
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "sura_hardware_interface/actuators/lights_bluerov_interface.hpp"

#ifdef TARGET_RASPBERRY
#include "bindings.h"
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "sura_hardware_interface/navigator_access.hpp"

namespace sura_hardware_interface
{

namespace
{

constexpr double kMinLightsPwmUs = 1100.0;
constexpr double kMaxLightsPwmUs = 1900.0;

bool has_single_interface(
  const std::vector<hardware_interface::InterfaceInfo> & interfaces,
  const std::string & name)
{
  return interfaces.size() == 1 && interfaces[0].name == name;
}

int required_channel(const hardware_interface::ComponentInfo & actuator_info)
{
  const auto it = actuator_info.parameters.find("channel");

  if (it == actuator_info.parameters.end()) {
    throw std::runtime_error(
      "Actuator joint '" + actuator_info.name + "' is missing required parameter 'channel'");
  }

  return std::stoi(it->second);
}

#ifdef TARGET_RASPBERRY
uint16_t pulse_us_to_counts(double pulse_us, double freq_hz)
{
  const double period_us = 1e6 / freq_hz;
  const double counts = pulse_us * 4096.0 / period_us;

  const long rounded = std::lround(counts);
  return static_cast<uint16_t>(std::clamp(rounded, 0L, 4095L));
}
#endif

double clamp_lights_pwm(double pwm_us)
{
  if (!std::isfinite(pwm_us)) {
    return kMinLightsPwmUs;
  }
  return std::clamp(pwm_us, kMinLightsPwmUs, kMaxLightsPwmUs);
}

}  // namespace

bool LightsBluerovInterface::initialize(
  const hardware_interface::ComponentInfo & actuator_info,
  const hardware_interface::HardwareInfo &,
  const std::string & environment)
{
  if (initialized_) {
    return true;
  }

  if (
    !has_single_interface(actuator_info.command_interfaces, "pwm_us") ||
    !has_single_interface(actuator_info.state_interfaces, "pwm_us"))
  {
    return false;
  }

  environment_ = environment;

  try {
    lights_channel_ = required_channel(actuator_info);
  } catch (const std::exception &) {
    return false;
  }

  if (environment_ == "real") {
#ifdef TARGET_RASPBERRY
    navigator_access::initialize_once();
    navigator_initialized_ = true;

    navigator_access::call(
      [&]()
      {
        set_pwm_freq_hz(pwm_frequency_hz_);
        set_pwm_enable(true);
      });
    pwm_enabled_ = true;
    write_pwm_us(kMinLightsPwmUs);
#else
    return false;
#endif
  } else if (environment_ != "sim") {
    return false;
  }

  initialized_ = true;
  active_ = false;
  return true;
}

bool LightsBluerovInterface::activate()
{
  if (!initialized_) {
    return false;
  }

  active_ = true;
  return write_command(kMinLightsPwmUs);
}

bool LightsBluerovInterface::deactivate()
{
  if (initialized_ && active_) {
    (void)write_command(kMinLightsPwmUs);
  }

  active_ = false;
  return true;
}

bool LightsBluerovInterface::cleanup()
{
  if (initialized_) {
    const bool was_active = active_;
    active_ = true;
    if (was_active || environment_ == "real") {
      (void)write_command(kMinLightsPwmUs);
    }
  }

  active_ = false;
  initialized_ = false;
  navigator_initialized_ = false;
  pwm_enabled_ = false;
  return true;
}

bool LightsBluerovInterface::read(
  const std::unordered_map<std::string, double> & commands,
  std::unordered_map<std::string, double> & states)
{
  const auto command_it = commands.find("pwm_us");
  const double command = command_it == commands.end() ? kMinLightsPwmUs : command_it->second;

  const auto state_it = states.find("pwm_us");

  if (state_it != states.end()) {
    state_it->second = clamp_lights_pwm(command);
  }

  return true;
}

bool LightsBluerovInterface::write(
  const std::unordered_map<std::string, double> & commands,
  std::unordered_map<std::string, double> & states)
{
  const auto command_it = commands.find("pwm_us");
  const double command = command_it == commands.end() ? kMinLightsPwmUs : command_it->second;
  const double clamped_pwm_us = clamp_lights_pwm(command);

  const auto state_it = states.find("pwm_us");

  if (state_it != states.end()) {
    state_it->second = clamped_pwm_us;
  }

  return write_command(clamped_pwm_us);
}

bool LightsBluerovInterface::write_command(double pwm_us)
{
  if (!initialized_ || !active_) {
    return false;
  }

  if (environment_ == "sim") {
    return true;
  }

  return write_pwm_us(pwm_us);
}

bool LightsBluerovInterface::write_pwm_us(double pwm_us)
{
#ifdef TARGET_RASPBERRY
  if (!navigator_initialized_ || !pwm_enabled_) {
    return false;
  }

  const uint16_t counts = pulse_us_to_counts(clamp_lights_pwm(pwm_us), pwm_frequency_hz_);
  navigator_access::call(
    [&]()
    {
      set_pwm_channel_value(static_cast<uintptr_t>(lights_channel_), counts);
    });
  return true;
#else
  (void)pwm_us;
  return environment_ == "sim";
#endif
}

}  // namespace sura_hardware_interface

PLUGINLIB_EXPORT_CLASS(
  sura_hardware_interface::LightsBluerovInterface,
  sura_hardware_interface::ActuatorInterfaceBase)
