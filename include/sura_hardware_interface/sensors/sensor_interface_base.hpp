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

  virtual bool read(std::unordered_map<std::string, double> & states) = 0;

protected:
  // In simulation, the values arrive in a subscription and are read from another thread.
  std::mutex sim_mutex_;
};

}  // namespace sura_hardware_interface
