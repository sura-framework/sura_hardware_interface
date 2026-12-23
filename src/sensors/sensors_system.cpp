#include "sura_hardware_interface/sensors/sensors_system.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>

#include "pluginlib/class_list_macros.hpp"

namespace sura_hardware_interface
{

namespace
{

const rclcpp::Logger kLogger = rclcpp::get_logger("SensorsSystem");

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

// A sensor that has not given valid data for this time is started again.
constexpr std::chrono::seconds kRestartAfter{3};

constexpr std::chrono::milliseconds kSupervisorPeriod{500};
constexpr int kDiagnosticsEveryPeriods = 4;  // 2 s

void set_all(std::unordered_map<std::string, double> & states, const double value)
{
  for (auto & state : states) {
    state.second = value;
  }
}

}  // namespace

SensorsSystem::SensorsSystem()
: sensor_interface_loader_(
    "sura_hardware_interface",
    "sura_hardware_interface::SensorInterfaceBase")
{
}

SensorsSystem::~SensorsSystem()
{
  stop_supervisor();
  stop_sensor_threads();
  stop_sim_spin_thread();
}

std::string SensorsSystem::parameter_or(
  const std::unordered_map<std::string, std::string> & parameters,
  const std::string & name,
  const std::string & default_value)
{
  const auto it = parameters.find(name);
  return it == parameters.end() ? default_value : it->second;
}

double SensorsSystem::component_double_parameter_or(
  const hardware_interface::ComponentInfo & component,
  const std::string & name,
  const double default_value)
{
  const auto it = component.parameters.find(name);

  if (it == component.parameters.end()) {
    return default_value;
  }

  return std::stod(it->second);
}

hardware_interface::CallbackReturn SensorsSystem::on_init(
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

  sensors_.clear();
  sensors_.reserve(info_.sensors.size());

  for (const auto & sensor_info : info_.sensors) {
    auto sensor = std::make_unique<SensorInstance>();
    sensor->info = sensor_info;

    // A wrong sensor is left out, but its state interfaces are still exported so that the
    // controller manager and the other sensors start as usual.
    try {
      sensor->interface =
        sensor_interface_loader_.createUniqueInstance(sensor_info.parameters.at("interface"));
      sensor->read_rate_hz = component_double_parameter_or(sensor_info, "read_rate_hz", 0.0);
      sensor->use_thread = sensor->read_rate_hz > 0.0;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        kLogger,
        "Sensor '%s' is disabled. Check its parameters 'interface' and 'read_rate_hz': %s",
        sensor_info.name.c_str(),
        e.what());
      sensor->interface.reset();
      sensor->health.store(DeviceHealth::BadConfig);
    }

    for (const auto & state_interface : sensor_info.state_interfaces) {
      sensor->control_states[state_interface.name] = kNaN;
      sensor->read_states[state_interface.name] = kNaN;
    }

    for (auto & state : sensor->control_states) {
      sensor->state_links.push_back({&state.second, &sensor->read_states.at(state.first)});
    }

    sensors_.push_back(std::move(sensor));
  }

  is_configured_ = false;
  is_active_ = false;

  RCLCPP_INFO(
    kLogger,
    "SensorsSystem initialized for environment='%s' with %zu sensor(s)",
    environment_.c_str(),
    sensors_.size());

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
SensorsSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  for (auto & sensor : sensors_) {
    for (const auto & state_interface : sensor->info.state_interfaces) {
      state_interfaces.emplace_back(
        sensor->info.name,
        state_interface.name,
        &sensor->control_states[state_interface.name]);
    }
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
SensorsSystem::export_command_interfaces()
{
  return {};
}

hardware_interface::CallbackReturn SensorsSystem::on_configure(
  const rclcpp_lifecycle::State &)
{
  stop_supervisor();
  stop_sensor_threads();
  stop_sim_spin_thread();

  reset_states();

  if (environment_ == "sim") {
    sim_node_ = std::make_shared<rclcpp::Node>("sura_sensors_system_sim");
  }

  for (auto & sensor : sensors_) {
    sensor->backoff.reset();
    if (sensor->interface && !initialize_sensor(*sensor)) {
      sensor->health.store(DeviceHealth::Down);
      sensor->backoff.failed();
      RCLCPP_ERROR(
        kLogger,
        "Sensor '%s' could not be initialized. The rest go on; it will be retried.",
        sensor->info.name.c_str());
    }
  }

  is_configured_ = true;
  is_active_ = false;

  RCLCPP_INFO(kLogger, "SensorsSystem configured");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SensorsSystem::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (!is_configured_) {
    RCLCPP_ERROR(kLogger, "Cannot activate SensorsSystem before configure");
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (auto & sensor : sensors_) {
    if (sensor->interface && sensor->initialized && !start_sensor(*sensor)) {
      RCLCPP_ERROR(
        kLogger,
        "Sensor '%s' could not be activated. The rest go on; it will be retried.",
        sensor->info.name.c_str());
    }
  }

  is_active_ = true;

  if (environment_ == "sim") {
    start_sim_spin_thread();
  }

  start_sensor_threads();
  start_supervisor();

  RCLCPP_INFO(kLogger, "SensorsSystem activated");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SensorsSystem::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  is_active_ = false;

  stop_supervisor();
  stop_sensor_threads();
  stop_sim_spin_thread();

  for (auto & sensor : sensors_) {
    if (!sensor->interface || !sensor->initialized) {
      continue;
    }
    sensor->started.store(false);
    if (!call_device(
        kLogger, sensor->info.name, "deactivate", [&]() {return sensor->interface->deactivate();}))
    {
      RCLCPP_WARN(kLogger, "Failed to deactivate sensor '%s'", sensor->info.name.c_str());
    }
  }

  RCLCPP_INFO(kLogger, "SensorsSystem deactivated");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SensorsSystem::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  is_active_ = false;

  stop_supervisor();
  stop_sensor_threads();
  stop_sim_spin_thread();

  for (auto & sensor : sensors_) {
    stop_sensor(*sensor);
  }

  reset_states();

  sim_node_.reset();

  is_configured_ = false;

  RCLCPP_INFO(kLogger, "SensorsSystem cleaned up");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SensorsSystem::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  is_active_ = false;

  stop_supervisor();
  stop_sensor_threads();
  stop_sim_spin_thread();

  for (auto & sensor : sensors_) {
    stop_sensor(*sensor);
  }

  reset_states();

  sim_node_.reset();

  is_configured_ = false;

  RCLCPP_INFO(kLogger, "SensorsSystem shutdown");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SensorsSystem::on_error(
  const rclcpp_lifecycle::State & previous_state)
{
  return on_shutdown(previous_state);
}

void SensorsSystem::start_sensor_threads()
{
  for (auto & sensor : sensors_) {
    if (!sensor->interface || !sensor->use_thread) {
      continue;
    }

    if (sensor->read_thread_running.load()) {
      continue;
    }

    sensor->read_thread_running.store(true);

    sensor->read_thread = std::thread(
      [this, sensor_ptr = sensor.get()]()
      {
        sensor_read_loop(sensor_ptr);
      });

    RCLCPP_INFO(
      kLogger,
      "Started read thread for sensor '%s' at %.3f Hz",
      sensor->info.name.c_str(),
      sensor->read_rate_hz);
  }
}

void SensorsSystem::stop_sensor_threads()
{
  for (auto & sensor : sensors_) {
    sensor->read_thread_running.store(false);
  }

  for (auto & sensor : sensors_) {
    if (sensor->read_thread.joinable()) {
      sensor->read_thread.join();
    }
  }
}

bool SensorsSystem::initialize_sensor(SensorInstance & sensor)
{
  sensor.initialized = call_device(
    kLogger, sensor.info.name, "initialize",
    [&]() {return sensor.interface->initialize(sensor.info, info_, environment_, sim_node_);});
  if (!sensor.initialized) {
    // Release whatever it had opened before failing.
    (void)call_device(
      kLogger, sensor.info.name, "cleanup", [&]() {return sensor.interface->cleanup();});
  }
  return sensor.initialized;
}

bool SensorsSystem::start_sensor(SensorInstance & sensor)
{
  const bool ok =
    (sensor.initialized || initialize_sensor(sensor)) &&
    call_device(
    kLogger, sensor.info.name, "activate", [&]() {return sensor.interface->activate();});

  if (!ok) {
    stop_sensor(sensor);
    sensor.health.store(DeviceHealth::Down);
    sensor.backoff.failed();
    return false;
  }

  sensor.last_good_read = std::chrono::steady_clock::now();
  sensor.started.store(true);
  return true;
}

void SensorsSystem::stop_sensor(SensorInstance & sensor)
{
  sensor.started.store(false);
  if (!sensor.interface || !sensor.initialized) {
    return;
  }

  (void)call_device(
    kLogger, sensor.info.name, "deactivate", [&]() {return sensor.interface->deactivate();});
  (void)call_device(
    kLogger, sensor.info.name, "cleanup", [&]() {return sensor.interface->cleanup();});
  sensor.initialized = false;
}

void SensorsSystem::supervise_sensor(SensorInstance & sensor)
{
  if (!sensor.started.load()) {
    if (sensor.backoff.due()) {
      (void)start_sensor(sensor);
    }
    return;
  }

  // In simulation there is nothing to open again: the subscriptions recover by themselves.
  if (
    sensor.health.load() == DeviceHealth::Working ||
    sensor.interface->manages_connection() ||
    environment_ == "sim")
  {
    return;
  }

  if (std::chrono::steady_clock::now() - sensor.last_good_read > kRestartAfter) {
    stop_sensor(sensor);
    sensor.backoff.failed();
  }
}

void SensorsSystem::read_sensor(
  SensorInstance & sensor,
  std::unordered_map<std::string, double> & states)
{
  const bool ok = call_device(
    kLogger, sensor.info.name, "read", [&]() {return sensor.interface->read(states);});
  const auto previous = sensor.health.load();

  if (ok) {
    sensor.last_good_read = std::chrono::steady_clock::now();
    if (previous != DeviceHealth::Working) {
      sensor.backoff.reset();
      sensor.health.store(DeviceHealth::Working);
      if (previous == DeviceHealth::Down) {
        RCLCPP_INFO(kLogger, "Sensor '%s' is working again", sensor.info.name.c_str());
      }
    }
    return;
  }

  if (!sensor.interface->manages_connection()) {
    set_all(states, kNaN);
  }

  if (previous == DeviceHealth::Working) {
    sensor.health.store(DeviceHealth::Down);
    RCLCPP_WARN(
      kLogger,
      "Sensor '%s' gives no valid data. It stops being published until it recovers.",
      sensor.info.name.c_str());
  } else if (
    previous == DeviceHealth::Starting &&
    std::chrono::steady_clock::now() - sensor.last_good_read > kRestartAfter)
  {
    sensor.health.store(DeviceHealth::Down);
    RCLCPP_WARN(
      kLogger,
      "Sensor '%s' has started but gives no valid data. It will be retried.",
      sensor.info.name.c_str());
  }
}

void SensorsSystem::sensor_read_loop(SensorInstance * sensor)
{
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / sensor->read_rate_hz));
  // A sensor that is down does not need to be checked at its full rate.
  const auto down_period = std::max<std::chrono::steady_clock::duration>(
    period, std::chrono::milliseconds(100));
  auto next_time = std::chrono::steady_clock::now();

  std::unordered_map<std::string, double> local_states;

  {
    std::lock_guard<std::mutex> lock(sensor->states_mutex);
    local_states = sensor->read_states;
  }

  while (sensor->read_thread_running.load()) {
    supervise_sensor(*sensor);

    const bool started = sensor->started.load();
    if (started) {
      read_sensor(*sensor, local_states);
    } else {
      set_all(local_states, kNaN);
    }

    {
      std::lock_guard<std::mutex> lock(sensor->states_mutex);
      for (const auto & state : local_states) {
        sensor->read_states.at(state.first) = state.second;
      }
    }

    next_time += started ? period : down_period;
    const auto now = std::chrono::steady_clock::now();
    if (now - next_time > std::chrono::seconds(1)) {
      next_time = now;  // starting a sensor can take seconds: do not read in a burst to catch up
    }

    std::this_thread::sleep_until(next_time);
  }
}

void SensorsSystem::start_supervisor()
{
  if (sensors_.empty() || supervisor_thread_.joinable()) {
    return;
  }

  if (!diagnostics_) {
    diagnostics_ = std::make_unique<DeviceDiagnostics>("sensors_system_diagnostics", "Sensors");
  }
  supervisor_running_ = true;
  supervisor_thread_ = std::thread([this]() {supervisor_loop();});
}

void SensorsSystem::stop_supervisor()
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

void SensorsSystem::supervisor_loop()
{
  int periods = 0;
  std::unique_lock<std::mutex> lock(supervisor_mutex_);

  while (supervisor_running_) {
    for (auto & sensor : sensors_) {
      if (sensor->interface && !sensor->use_thread) {
        std::lock_guard<std::mutex> interface_lock(sensor->interface_mutex);
        supervise_sensor(*sensor);
      }
    }

    if (periods++ % kDiagnosticsEveryPeriods == 0) {
      std::vector<DeviceDiagnostics::Entry> devices;
      devices.reserve(sensors_.size());
      for (const auto & sensor : sensors_) {
        devices.emplace_back(sensor->info.name, sensor->health.load());
      }
      diagnostics_->publish(devices);
    }

    supervisor_wakeup_.wait_for(lock, kSupervisorPeriod);
  }
}

void SensorsSystem::start_sim_spin_thread()
{
  if (!sim_node_) {
    return;
  }

  if (sim_spin_running_.load()) {
    return;
  }

  sim_spin_running_.store(true);

  sim_spin_thread_ = std::thread(
    [this]()
    {
      // Wait for the data instead of polling: each message is handled as soon as it arrives.
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(sim_node_);

      while (sim_spin_running_.load()) {
        executor.spin_once(std::chrono::milliseconds(100));
      }
    });

  RCLCPP_INFO(kLogger, "Started simulation spin thread");
}

void SensorsSystem::stop_sim_spin_thread()
{
  sim_spin_running_.store(false);

  if (sim_spin_thread_.joinable()) {
    sim_spin_thread_.join();
  }
}

hardware_interface::return_type SensorsSystem::read(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (!is_active_) {
    return hardware_interface::return_type::OK;
  }

  for (auto & sensor : sensors_) {
    if (sensor->use_thread) {
      // If the thread is writing right now, keep the previous values and do not wait for it.
      const std::unique_lock<std::mutex> lock(sensor->states_mutex, std::try_to_lock);
      if (lock.owns_lock()) {
        sensor->update_control_states();
      }
      continue;
    }

    // If the supervisor is starting it right now, it is still down: do not wait for it.
    const std::unique_lock<std::mutex> lock(sensor->interface_mutex, std::try_to_lock);
    if (lock.owns_lock() && sensor->started.load()) {
      read_sensor(*sensor, sensor->read_states);
    } else {
      set_all(sensor->read_states, kNaN);
    }
    sensor->update_control_states();
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type SensorsSystem::write(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  return hardware_interface::return_type::OK;
}

void SensorsSystem::reset_states()
{
  for (auto & sensor : sensors_) {
    std::lock_guard<std::mutex> lock(sensor->states_mutex);

    set_all(sensor->control_states, kNaN);
    set_all(sensor->read_states, kNaN);

    if (sensor->health.load() != DeviceHealth::BadConfig) {
      sensor->health.store(DeviceHealth::Starting);
    }
  }
}

}  // namespace sura_hardware_interface

PLUGINLIB_EXPORT_CLASS(
  sura_hardware_interface::SensorsSystem,
  hardware_interface::SystemInterface)
