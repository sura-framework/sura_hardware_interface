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

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include "sura_hardware_interface/pwm_writer.hpp"
#include "sura_hardware_interface/thrusters/thruster_mapper.hpp"

namespace sura_hardware_interface
{

class ThrustersSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(ThrustersSystem)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  // Real-time safe.
  void publish_zero_command();
  // Waits until the thrusters have received the neutral command. Not real-time safe.
  void stop_thrusters();
  void reset_thruster_filter();
  void reset_thruster_pwm_ramp();
  double neutral_pwm_us(std::size_t index) const;

  std::string environment_;
  std::string lookup_csv_path_;
  std::string stonefish_topic_;

  rclcpp::Clock clock_{RCL_STEADY_TIME};

  bool is_active_{false};

  std::vector<double> force_commands_;
  std::vector<double> force_states_;
  std::vector<double> filtered_force_commands_;
  std::vector<double> last_pwm_commands_us_;

  // Reused in every cycle, so that write() does not allocate memory.
  std::vector<double> stonefish_outputs_;

  double thruster_lpf_alpha_{1.0};
  double thruster_pwm_ramp_rate_us_per_s_{0.0};
  double thruster_pwm_min_us_{1100.0};
  double thruster_pwm_max_us_{1900.0};

  // Per-joint flag: if true, mirror PWM around 1500 us in real hardware mode.
  std::vector<bool> inverted_flags_;
  std::vector<double> pwm_offsets_us_;

  ThrusterMapper mapper_;

  rclcpp::Node::SharedPtr internal_node_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr thruster_stonefish_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>
  realtime_stonefish_pub_;

  bool navigator_initialized_{false};
  bool pwm_enabled_{false};
  double pwm_frequency_hz_{PwmWriter::kDefaultFrequencyHz};
  // Only in the real robot.
  std::shared_ptr<PwmWriter> pwm_writer_;

  std::vector<int> pwm_channel_indices_;
};

}  // namespace sura_hardware_interface
