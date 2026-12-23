#pragma once

#include <string>
#include <unordered_map>

#include "hardware_interface/hardware_info.hpp"

// Helpers shared by all the sensor interfaces.
namespace sura_hardware_interface
{

/// Parameter of the sensor, or the default value if the URDF does not define it.
inline std::string get_param_or(
  const hardware_interface::ComponentInfo & sensor_info,
  const std::string & name,
  const std::string & default_value)
{
  const auto it = sensor_info.parameters.find(name);
  return it == sensor_info.parameters.end() ? default_value : it->second;
}

/// Same as above, but it also looks for `hardware_name` in the parameters of the whole hardware.
inline std::string get_param_or(
  const hardware_interface::ComponentInfo & sensor_info,
  const hardware_interface::HardwareInfo & hardware_info,
  const std::string & name,
  const std::string & hardware_name,
  const std::string & default_value)
{
  const auto it = hardware_info.hardware_parameters.find(hardware_name);
  return get_param_or(
    sensor_info,
    name,
    it == hardware_info.hardware_parameters.end() ? default_value : it->second);
}

inline int get_int_param_or(
  const hardware_interface::ComponentInfo & sensor_info,
  const std::string & name,
  const int default_value)
{
  const auto it = sensor_info.parameters.find(name);
  return it == sensor_info.parameters.end() ? default_value : std::stoi(it->second);
}

inline double get_double_param_or(
  const hardware_interface::ComponentInfo & sensor_info,
  const std::string & name,
  const double default_value)
{
  const auto it = sensor_info.parameters.find(name);
  return it == sensor_info.parameters.end() ? default_value : std::stod(it->second);
}

/// Write a state only if the URDF exports it.
inline void set_state_if_exists(
  std::unordered_map<std::string, double> & states,
  const std::string & name,
  const double value)
{
  const auto it = states.find(name);
  if (it != states.end()) {
    it->second = value;
  }
}

}  // namespace sura_hardware_interface
