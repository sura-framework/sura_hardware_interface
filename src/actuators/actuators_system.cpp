#include "sura_hardware_interface/actuators/actuators_system.hpp"

#include <chrono>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace sura_hardware_interface
{

namespace
{

const rclcpp::Logger kLogger = rclcpp::get_logger("ActuatorsSystem");

constexpr std::chrono::milliseconds kSupervisorPeriod{500};
constexpr int kDiagnosticsEveryPeriods = 4;  // 2 s
constexpr std::chrono::seconds kStableTime{60};

void set_all(std::unordered_map<std::string, double> & states, const double value)
{
  for (auto & state : states) {
    state.second = value;
  }
}

}  // namespace

ActuatorsSystem::ActuatorsSystem()
: actuator_interface_loader_(
    "sura_hardware_interface",
    "sura_hardware_interface::ActuatorInterfaceBase")
{
}

ActuatorsSystem::~ActuatorsSystem()
{
  stop_supervisor();
}

std::string ActuatorsSystem::parameter_or(
  const std::unordered_map<std::string, std::string> & parameters,
  const std::string & name,
  const std::string & default_value)
{
  const auto it = parameters.find(name);
  return it == parameters.end() ? default_value : it->second;
}

hardware_interface::CallbackReturn ActuatorsSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
      hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  environment_ = parameter_or(info_.hardware_parameters, "environment", "real");

  if (environment_ != "real" && environment_ != "sim") {
    RCLCPP_ERROR(
      kLogger,
      "Unsupported environment '%s'. Use 'real' or 'sim'.",
      environment_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  actuators_.clear();
  actuators_.reserve(info_.joints.size());

  for (const auto & joint_info : info_.joints) {
    auto actuator = std::make_unique<ActuatorInstance>();
    actuator->info = joint_info;

    // A wrong actuator is left out, but its interfaces are still exported so that the
    // controller manager starts as usual.
    try {
      actuator->interface =
        actuator_interface_loader_.createUniqueInstance(joint_info.parameters.at("interface"));
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        kLogger,
        "Actuator joint '%s' is disabled. Check its parameter 'interface': %s",
        joint_info.name.c_str(),
        e.what());
      actuator->health.store(DeviceHealth::BadConfig);
    }

    for (const auto & command_interface : joint_info.command_interfaces) {
      actuator->command_states[command_interface.name] = 0.0;
    }

    for (const auto & state_interface : joint_info.state_interfaces) {
      actuator->read_states[state_interface.name] = 0.0;
    }

    actuators_.push_back(std::move(actuator));
  }

  is_configured_ = false;
  is_active_ = false;

  RCLCPP_INFO(
    kLogger,
    "ActuatorsSystem initialized for environment='%s' with %zu actuator(s)",
    environment_.c_str(),
    actuators_.size());

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
ActuatorsSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  for (auto & actuator : actuators_) {
    for (const auto & state_interface : actuator->info.state_interfaces) {
      state_interfaces.emplace_back(
        actuator->info.name,
        state_interface.name,
        &actuator->read_states[state_interface.name]);
    }
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
ActuatorsSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  for (auto & actuator : actuators_) {
    for (const auto & command_interface : actuator->info.command_interfaces) {
      command_interfaces.emplace_back(
        actuator->info.name,
        command_interface.name,
        &actuator->command_states[command_interface.name]);
    }
  }

  return command_interfaces;
}

hardware_interface::CallbackReturn ActuatorsSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  stop_supervisor();
  reset_states();

  for (auto & actuator : actuators_) {
    actuator->backoff.reset();
    if (actuator->interface && !initialize_actuator(*actuator)) {
      actuator->health.store(DeviceHealth::Down);
      actuator->backoff.failed();
      RCLCPP_ERROR(
        kLogger,
        "Actuator joint '%s' could not be initialized. The rest go on; it will be retried.",
        actuator->info.name.c_str());
    }
  }

  is_configured_ = true;
  is_active_ = false;

  RCLCPP_INFO(kLogger, "ActuatorsSystem configured");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ActuatorsSystem::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!is_configured_) {
    RCLCPP_ERROR(kLogger, "Cannot activate ActuatorsSystem before configure");
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (auto & actuator : actuators_) {
    if (actuator->interface && actuator->initialized && !start_actuator(*actuator)) {
      RCLCPP_ERROR(
        kLogger,
        "Actuator joint '%s' could not be activated. The rest go on; it will be retried.",
        actuator->info.name.c_str());
    }
  }

  is_active_ = true;
  start_supervisor();

  RCLCPP_INFO(kLogger, "ActuatorsSystem activated");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ActuatorsSystem::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  is_active_ = false;

  stop_supervisor();

  for (auto & actuator : actuators_) {
    if (!actuator->interface || !actuator->initialized) {
      continue;
    }
    actuator->started = false;
    if (!call_device(
        kLogger, actuator->info.name, "deactivate",
        [&]() {return actuator->interface->deactivate();}))
    {
      RCLCPP_WARN(
        kLogger,
        "Failed to deactivate actuator joint '%s'",
        actuator->info.name.c_str());
    }
  }

  RCLCPP_INFO(kLogger, "ActuatorsSystem deactivated");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ActuatorsSystem::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  is_active_ = false;

  stop_all_actuators();

  reset_states();
  is_configured_ = false;

  RCLCPP_INFO(kLogger, "ActuatorsSystem cleaned up");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ActuatorsSystem::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  is_active_ = false;

  stop_all_actuators();

  reset_states();
  is_configured_ = false;

  RCLCPP_INFO(kLogger, "ActuatorsSystem shutdown completed");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ActuatorsSystem::on_error(
  const rclcpp_lifecycle::State &)
{
  is_active_ = false;

  stop_all_actuators();

  reset_states();
  is_configured_ = false;

  RCLCPP_ERROR(kLogger, "ActuatorsSystem entered error state");

  return hardware_interface::CallbackReturn::SUCCESS;
}

bool ActuatorsSystem::initialize_actuator(ActuatorInstance & actuator)
{
  actuator.initialized = call_device(
    kLogger, actuator.info.name, "initialize",
    [&]() {return actuator.interface->initialize(actuator.info, info_, environment_);});
  return actuator.initialized;
}

bool ActuatorsSystem::start_actuator(ActuatorInstance & actuator)
{
  actuator.started =
    (actuator.initialized || initialize_actuator(actuator)) &&
    call_device(
    kLogger, actuator.info.name, "activate", [&]() {return actuator.interface->activate();});

  if (!actuator.started) {
    stop_actuator(actuator);
    actuator.health.store(DeviceHealth::Down);
    actuator.backoff.failed();
    return false;
  }

  if (actuator.health.load() == DeviceHealth::Down) {
    RCLCPP_INFO(kLogger, "Actuator joint '%s' has been started again", actuator.info.name.c_str());
  }
  actuator.started_at = std::chrono::steady_clock::now();
  actuator.health.store(DeviceHealth::Working);
  return true;
}

void ActuatorsSystem::stop_actuator(ActuatorInstance & actuator)
{
  actuator.started = false;
  if (!actuator.interface || !actuator.initialized) {
    return;
  }

  if (!call_device(
      kLogger, actuator.info.name, "cleanup", [&]() {return actuator.interface->cleanup();}))
  {
    RCLCPP_WARN(
      kLogger, "Failed to cleanup actuator joint '%s'", actuator.info.name.c_str());
  }
  actuator.initialized = false;
}

void ActuatorsSystem::stop_all_actuators()
{
  stop_supervisor();
  for (auto & actuator : actuators_) {
    stop_actuator(*actuator);
  }
}

void ActuatorsSystem::mark_down(ActuatorInstance & actuator, const char * action)
{
  RCLCPP_WARN(
    kLogger,
    "Failed to %s actuator joint '%s'. It is disabled until it can be started again.",
    action,
    actuator.info.name.c_str());
  actuator.started = false;
  actuator.health.store(DeviceHealth::Down);
  if (std::chrono::steady_clock::now() - actuator.started_at > kStableTime) {
    actuator.backoff.reset();  // it was working well: this is a new failure
  }
  actuator.backoff.failed();
  set_all(actuator.read_states, std::numeric_limits<double>::quiet_NaN());
}

void ActuatorsSystem::start_supervisor()
{
  if (actuators_.empty() || supervisor_thread_.joinable()) {
    return;
  }

  if (!diagnostics_) {
    diagnostics_ =
      std::make_unique<DeviceDiagnostics>("actuators_system_diagnostics", "Actuators");
  }
  supervisor_running_ = true;
  supervisor_thread_ = std::thread([this]() {supervisor_loop();});
}

void ActuatorsSystem::stop_supervisor()
{
  {
    std::lock_guard<std::mutex> lock(supervisor_mutex_);
    supervisor_running_ = false;
  }
  supervisor_wakeup_.notify_all();

  if (supervisor_thread_.joinable()) {
    supervisor_thread_.join();
  }
}

void ActuatorsSystem::supervisor_loop()
{
  int periods = 0;
  std::unique_lock<std::mutex> lock(supervisor_mutex_);

  while (supervisor_running_) {
    for (auto & actuator : actuators_) {
      if (actuator->interface && actuator->health.load() == DeviceHealth::Down) {
        std::lock_guard<std::mutex> interface_lock(actuator->interface_mutex);
        if (actuator->backoff.due()) {
          stop_actuator(*actuator);
          (void)start_actuator(*actuator);
        }
      }
    }

    if (periods++ % kDiagnosticsEveryPeriods == 0) {
      std::vector<DeviceDiagnostics::Entry> devices;
      devices.reserve(actuators_.size());
      for (const auto & actuator : actuators_) {
        devices.emplace_back(actuator->info.name, actuator->health.load());
      }
      diagnostics_->publish(devices);
    }

    supervisor_wakeup_.wait_for(lock, kSupervisorPeriod);
  }
}

hardware_interface::return_type ActuatorsSystem::read(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  for (auto & actuator : actuators_) {
    const std::unique_lock<std::mutex> lock(actuator->interface_mutex, std::try_to_lock);
    if (!lock.owns_lock() || !actuator->started) {
      continue;
    }
    if (!call_device(
        kLogger, actuator->info.name, "read",
        [&]() {
          return actuator->interface->read(actuator->command_states, actuator->read_states);
        }))
    {
      mark_down(*actuator, "read");
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ActuatorsSystem::write(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (!is_active_) {
    return hardware_interface::return_type::OK;
  }

  for (auto & actuator : actuators_) {
    const std::unique_lock<std::mutex> lock(actuator->interface_mutex, std::try_to_lock);
    if (!lock.owns_lock() || !actuator->started) {
      continue;
    }
    if (!call_device(
        kLogger, actuator->info.name, "write",
        [&]() {
          return actuator->interface->write(actuator->command_states, actuator->read_states);
        }))
    {
      mark_down(*actuator, "write");
    }
  }

  return hardware_interface::return_type::OK;
}

void ActuatorsSystem::reset_states()
{
  for (auto & actuator : actuators_) {
    set_all(actuator->command_states, 0.0);
    set_all(actuator->read_states, 0.0);

    if (actuator->health.load() != DeviceHealth::BadConfig) {
      actuator->health.store(DeviceHealth::Starting);
    }
  }
}

}  // namespace sura_hardware_interface

PLUGINLIB_EXPORT_CLASS(
  sura_hardware_interface::ActuatorsSystem,
  hardware_interface::SystemInterface)
