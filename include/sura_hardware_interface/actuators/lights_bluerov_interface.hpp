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

#include <memory>
#include <string>
#include <unordered_map>

#include <hardware_interface/hardware_info.hpp>

#include "sura_hardware_interface/actuators/actuator_interface_base.hpp"
#include "sura_hardware_interface/pwm_writer.hpp"

namespace sura_hardware_interface
{

class LightsBluerovInterface : public ActuatorInterfaceBase
{
public:
  bool initialize(
    const hardware_interface::ComponentInfo & actuator_info,
    const hardware_interface::HardwareInfo & hardware_info,
    const std::string & environment) override;
  bool activate() override;
  bool deactivate() override;
  bool cleanup() override;

  bool read(
    const std::unordered_map<std::string, double> & commands,
    std::unordered_map<std::string, double> & states) override;

  bool write(
    const std::unordered_map<std::string, double> & commands,
    std::unordered_map<std::string, double> & states) override;

private:
  bool write_command(double pwm_us);

  bool write_pwm_us(double pwm_us);

  std::string environment_{"real"};
  int lights_channel_{11};
  bool initialized_{false};
  bool active_{false};
  // Only in the real robot.
  std::shared_ptr<PwmWriter> pwm_writer_;
};

}  // namespace sura_hardware_interface
