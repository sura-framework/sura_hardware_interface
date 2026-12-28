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

#include "sura_hardware_interface/sensors/leak_interface.hpp"

#include <exception>
#include <iostream>
#include <mutex>
#include <string>
#include <unordered_map>

#include "pluginlib/class_list_macros.hpp"
#include "sura_hardware_interface/navigator_access.hpp"
#include "sura_hardware_interface/sensors/sensor_utils.hpp"

#ifdef TARGET_RASPBERRY
#include "bindings.h"
#endif

namespace sura_hardware_interface
{

bool LeakInterface::initialize(
  const hardware_interface::ComponentInfo & sensor_info,
  const hardware_interface::HardwareInfo &,
  const std::string & environment,
  const rclcpp::Node::SharedPtr & sim_node)
{
  if (initialized_) {
    return true;
  }

  sensor_name_ = sensor_info.name;
  environment_ = environment;
  sim_node_ = sim_node;

  if (environment_ != "real" && environment_ != "sim") {
    std::cerr << "[Leak] Unsupported environment: " << environment_ << std::endl;
    return false;
  }

  try {
    read_rate_hz_ = get_double_param_or(
      sensor_info,
      "read_rate_hz",
      read_rate_hz_);
    stonefish_topic_ = get_param_or(
      sensor_info,
      "stonefish_topic",
      stonefish_topic_);
  } catch (const std::exception & e) {
    std::cerr << "[Leak] Error parsing parameters for sensor '"
              << sensor_name_ << "': " << e.what() << std::endl;
    return false;
  }

  if (environment_ == "real") {
#ifdef TARGET_RASPBERRY
    navigator_access::initialize_once();
#endif
  }

  if (environment_ == "sim") {
    if (!sim_node_) {
      std::cerr << "[Leak] sim_node is null in simulation mode" << std::endl;
      return false;
    }

    if (stonefish_topic_.empty()) {
      std::cerr << "[Leak] Missing parameter 'stonefish_topic' in sim mode"
                << std::endl;
      return false;
    }

    leak_sub_ =
      sim_node_->create_subscription<std_msgs::msg::Bool>(
      stonefish_topic_,
      rclcpp::SensorDataQoS(),
      [this](const std_msgs::msg::Bool::SharedPtr msg)
      {
        std::lock_guard<std::mutex> lock(sim_mutex_);
        last_leak_ = msg->data ? 1.0 : 0.0;
      });
  }

  initialized_ = true;
  active_ = false;

  return true;
}

bool LeakInterface::activate()
{
  if (!initialized_) {
    return false;
  }

  active_ = true;
  return true;
}

bool LeakInterface::deactivate()
{
  active_ = false;
  return true;
}

bool LeakInterface::cleanup()
{
  active_ = false;
  initialized_ = false;

  leak_sub_.reset();
  sim_node_.reset();
  last_leak_ = 0.0;

  return true;
}

bool LeakInterface::read(std::unordered_map<std::string, double> & states)
{
  if (!initialized_ || !active_) {
    return false;
  }

  std::lock_guard<std::mutex> lock(sim_mutex_);

  double leak = 0.0;

  if (environment_ == "real") {
#ifdef TARGET_RASPBERRY
    leak = navigator_access::call(
      []()
      {
        return read_leak();
      }) ? 1.0 : 0.0;
#else
    leak = 0.0;
#endif
  } else {
    leak = last_leak_;
  }

  set_state_if_exists(states, "leak", leak);

  return true;
}

}  // namespace sura_hardware_interface

PLUGINLIB_EXPORT_CLASS(
  sura_hardware_interface::LeakInterface,
  sura_hardware_interface::SensorInterfaceBase)
