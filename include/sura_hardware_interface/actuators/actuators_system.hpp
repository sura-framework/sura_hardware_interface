#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "sura_hardware_interface/actuators/actuator_interface_base.hpp"
#include "sura_hardware_interface/component_health.hpp"

namespace sura_hardware_interface
{

/// Lights and other actuators that are not thrusters. Each one is independent: if one fails, at
/// startup or later, it is marked as down and started again in the background. It never stops
/// the control node, and with it the thrusters.
class ActuatorsSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(ActuatorsSystem)

  ActuatorsSystem();
  ~ActuatorsSystem() override;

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
  struct ActuatorInstance
  {
    hardware_interface::ComponentInfo info;
    pluginlib::UniquePtr<ActuatorInterfaceBase> interface;

    std::unordered_map<std::string, double> command_states;
    std::unordered_map<std::string, double> read_states;

    std::atomic<DeviceHealth> health{DeviceHealth::Starting};

    // The supervisor starts the actuator and the control loop uses it. The control loop never
    // waits for this mutex.
    std::mutex interface_mutex;
    bool initialized{false};
    bool started{false};
    RetryBackoff backoff;
    std::chrono::steady_clock::time_point started_at{};
  };

  bool initialize_actuator(ActuatorInstance & actuator);
  bool start_actuator(ActuatorInstance & actuator);
  void stop_actuator(ActuatorInstance & actuator);
  void stop_all_actuators();
  void mark_down(ActuatorInstance & actuator, const char * action);

  void start_supervisor();
  void stop_supervisor();
  void supervisor_loop();

  void reset_states();

  static std::string parameter_or(
    const std::unordered_map<std::string, std::string> & parameters,
    const std::string & name,
    const std::string & default_value);

  std::string environment_{"real"};
  bool is_configured_{false};
  bool is_active_{false};

  std::vector<std::unique_ptr<ActuatorInstance>> actuators_;

  pluginlib::ClassLoader<ActuatorInterfaceBase> actuator_interface_loader_;

  std::unique_ptr<DeviceDiagnostics> diagnostics_;
  std::thread supervisor_thread_;
  std::mutex supervisor_mutex_;
  std::condition_variable supervisor_wakeup_;
  bool supervisor_running_{false};
};

}  // namespace sura_hardware_interface
