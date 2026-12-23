#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"

// What SensorsSystem and ActuatorsSystem share to keep working when one of their devices fails.
namespace sura_hardware_interface
{

/// Time between attempts to start a failed device: 1, 2, 4... up to 30 seconds.
class RetryBackoff
{
public:
  using Clock = std::chrono::steady_clock;

  bool due() const {return Clock::now() >= next_attempt_;}

  void failed()
  {
    next_attempt_ = Clock::now() + delay_;
    delay_ = std::min(delay_ * 2, kMaxDelay);
  }

  void reset()
  {
    delay_ = kMinDelay;
    next_attempt_ = Clock::time_point{};
  }

private:
  static constexpr std::chrono::seconds kMinDelay{1};
  static constexpr std::chrono::seconds kMaxDelay{30};

  std::chrono::seconds delay_{kMinDelay};
  Clock::time_point next_attempt_{};
};

/// State of a device, as it is reported in the diagnostics.
enum class DeviceHealth
{
  Starting,     // no attempt has finished yet
  Working,
  Down,         // failed; it is being retried
  BadConfig     // the URDF is wrong, so there is nothing to retry
};

/// Call a function of a device. An exception counts as a failure.
template<typename Callable>
bool call_device(
  const rclcpp::Logger & logger, const std::string & name, const char * step, Callable && callable)
{
  try {
    return std::forward<Callable>(callable)();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "'%s' threw an exception in %s: %s", name.c_str(), step, e.what());
  } catch (...) {
    RCLCPP_ERROR(logger, "'%s' threw an unknown exception in %s", name.c_str(), step);
  }
  return false;
}

/// Publishes one diagnostic per device: `/<robot>/Hardware/<group>/<device>`.
class DeviceDiagnostics
{
public:
  using Entry = std::pair<std::string, DeviceHealth>;

  DeviceDiagnostics(const std::string & node_name, const std::string & group)
  : node_(std::make_shared<rclcpp::Node>(node_name)),
    publisher_(node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10))
  {
    // The node lives in the namespace of the controller manager: /<robot>/controller.
    std::string robot = node_->get_namespace();
    const std::string suffix = "/controller";
    if (
      robot.size() >= suffix.size() &&
      robot.compare(robot.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
      robot.erase(robot.size() - suffix.size());
    }
    prefix_ = (robot == "/" ? "" : robot) + "/Hardware/" + group + "/";
  }

  void publish(const std::vector<Entry> & devices)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;

    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = node_->now();
    for (const auto & [name, health] : devices) {
      DiagnosticStatus status;
      status.name = prefix_ + name;
      status.hardware_id = name;
      switch (health) {
        case DeviceHealth::Working:
          status.level = DiagnosticStatus::OK;
          status.message = "Working";
          break;
        case DeviceHealth::Starting:
          status.level = DiagnosticStatus::WARN;
          status.message = "Starting";
          break;
        case DeviceHealth::Down:
          status.level = DiagnosticStatus::ERROR;
          status.message = "Down, retrying";
          break;
        case DeviceHealth::BadConfig:
          status.level = DiagnosticStatus::ERROR;
          status.message = "Down: wrong configuration in the URDF";
          break;
      }
      array.status.push_back(std::move(status));
    }
    publisher_->publish(array);
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr publisher_;
  std::string prefix_;
};

}  // namespace sura_hardware_interface
