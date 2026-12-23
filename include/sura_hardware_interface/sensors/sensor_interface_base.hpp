#pragma once

#include <mutex>
#include <string>
#include <unordered_map>

#include "hardware_interface/hardware_info.hpp"
#include "rclcpp/rclcpp.hpp"

namespace sura_hardware_interface
{

class SensorInterfaceBase
{
public:
  virtual ~SensorInterfaceBase() = default;

  virtual bool initialize(
    const hardware_interface::ComponentInfo & sensor_info,
    const hardware_interface::HardwareInfo & hardware_info,
    const std::string & environment,
    const rclcpp::Node::SharedPtr & sim_node) = 0;

  virtual bool activate() = 0;

  virtual bool deactivate() = 0;

  virtual bool cleanup() = 0;

  /// Return false if there are no new valid data: the sensor stops being published and, if it
  /// goes on failing, it is started again.
  virtual bool read(std::unordered_map<std::string, double> & states) = 0;

  /// True if the interface reconnects by itself and reports its connection in its own states.
  /// Then its states are kept when read() fails, and it is not started again.
  virtual bool manages_connection() const {return false;}

protected:
  // In simulation, the values arrive in a subscription and are read from another thread.
  std::mutex sim_mutex_;
};

}  // namespace sura_hardware_interface
