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
#include "rclcpp_lifecycle/state.hpp"

#include "sura_hardware_interface/component_health.hpp"
#include "sura_hardware_interface/sensors/sensor_interface_base.hpp"

namespace sura_hardware_interface
{

/// Reads all the sensors of the robot. Each sensor is independent: if one fails, at startup or
/// later, it is marked as down, its states become NaN (so its broadcaster stops publishing) and
/// it is started again in the background. The other sensors go on working.
class SensorsSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SensorsSystem)

  SensorsSystem();
  ~SensorsSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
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
  struct SensorInstance
  {
    hardware_interface::ComponentInfo info;
    pluginlib::UniquePtr<SensorInterfaceBase> interface;

    std::unordered_map<std::string, double> control_states;
    std::unordered_map<std::string, double> read_states;

    // Pairs of values of the two maps above, so that the control loop does not look for names.
    // The keys of the maps are fixed in on_init and must not change afterwards.
    struct StateLink
    {
      double * control;
      const double * read;
    };
    std::vector<StateLink> state_links;

    void update_control_states()
    {
      for (const auto & link : state_links) {
        *link.control = *link.read;
      }
    }

    std::mutex states_mutex;

    double read_rate_hz{0.0};
    bool use_thread{false};

    std::atomic_bool read_thread_running{false};
    std::thread read_thread;

    std::atomic<DeviceHealth> health{DeviceHealth::Starting};

    // Used by the thread that starts the sensor again: its read thread or, for the sensors
    // that are read in the control loop, the supervisor.
    bool initialized{false};
    std::atomic_bool started{false};
    RetryBackoff backoff;
    std::chrono::steady_clock::time_point last_good_read{};

    // Only for the sensors read in the control loop, which never waits for it.
    std::mutex interface_mutex;
  };

  void start_sensor_threads();
  void stop_sensor_threads();

  void start_sim_spin_thread();
  void stop_sim_spin_thread();

  void start_supervisor();
  void stop_supervisor();
  void supervisor_loop();

  void sensor_read_loop(SensorInstance * sensor);

  bool initialize_sensor(SensorInstance & sensor);
  bool start_sensor(SensorInstance & sensor);
  void stop_sensor(SensorInstance & sensor);

  // Start the sensor, if it is time to do it, or stop it if it has been failing for too long.
  void supervise_sensor(SensorInstance & sensor);

  // Read the sensor and update its health. It writes NaN in the states if the read fails.
  void read_sensor(SensorInstance & sensor, std::unordered_map<std::string, double> & states);

  void reset_states();

  static std::string parameter_or(
    const std::unordered_map<std::string, std::string> & parameters,
    const std::string & name,
    const std::string & default_value);

  static double component_double_parameter_or(
    const hardware_interface::ComponentInfo & component,
    const std::string & name,
    double default_value);

  std::string environment_{"real"};

  bool is_configured_{false};
  bool is_active_{false};

  std::vector<std::unique_ptr<SensorInstance>> sensors_;

  pluginlib::ClassLoader<SensorInterfaceBase> sensor_interface_loader_;

  rclcpp::Node::SharedPtr sim_node_;

  std::atomic_bool sim_spin_running_{false};
  std::thread sim_spin_thread_;

  std::unique_ptr<DeviceDiagnostics> diagnostics_;
  std::thread supervisor_thread_;
  std::mutex supervisor_mutex_;
  std::condition_variable supervisor_wakeup_;
  bool supervisor_running_{false};
};

}  // namespace sura_hardware_interface
