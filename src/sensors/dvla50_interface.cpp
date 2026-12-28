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

#include "sura_hardware_interface/sensors/dvla50_interface.hpp"

#include <array>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <exception>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_map>

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include "pluginlib/class_list_macros.hpp"
#include "sura_hardware_interface/sensors/sensor_utils.hpp"

namespace sura_hardware_interface
{

namespace
{

constexpr std::string_view kJsonBlanks = " \t\r\n";

// The reports are one-line JSON objects with a known set of keys. Looking for each key directly
// is much cheaper than building regular expressions for every report.

/// Move `pos` to the value of the next `"key":` and return true, or return false.
bool next_value(const std::string_view text, const std::string_view key, std::size_t & pos)
{
  while ((pos = text.find(key, pos)) != std::string_view::npos) {
    const std::size_t begin = pos;
    pos += key.size();

    if (begin == 0 || text[begin - 1] != '"' || pos >= text.size() || text[pos] != '"') {
      continue;
    }

    std::size_t value = text.find_first_not_of(kJsonBlanks, pos + 1);
    if (value == std::string_view::npos || text[value] != ':') {
      continue;
    }

    value = text.find_first_not_of(kJsonBlanks, value + 1);
    if (value == std::string_view::npos) {
      return false;
    }

    pos = value;
    return true;
  }

  return false;
}

bool json_double(const std::string_view text, const std::string_view key, double & value)
{
  for (std::size_t pos = 0; next_value(text, key, pos); ) {
    // from_chars also accepts "inf" and "nan", which are not JSON numbers.
    const std::size_t digit = text[pos] == '-' ? pos + 1 : pos;
    if (digit < text.size() && (std::isdigit(static_cast<unsigned char>(text[digit])) ||
      text[digit] == '.'))
    {
      const auto result = std::from_chars(text.data() + pos, text.data() + text.size(), value);
      if (result.ec == std::errc()) {
        return true;
      }
    }
  }

  return false;
}

bool json_bool(const std::string_view text, const std::string_view key, bool & value)
{
  for (std::size_t pos = 0; next_value(text, key, pos); ) {
    if (text.compare(pos, 4, "true") == 0) {
      value = true;
      return true;
    }
    if (text.compare(pos, 5, "false") == 0) {
      value = false;
      return true;
    }
  }

  return false;
}

bool is_velocity_report(const std::string_view json)
{
  std::size_t pos = 0;
  return next_value(json, "type", pos) && json.compare(pos, 10, "\"velocity\"") == 0;
}

}  // namespace

bool DvlA50Interface::initialize(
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
    return false;
  }

  try {
    read_rate_hz_ = get_double_param_or(sensor_info, "read_rate_hz", read_rate_hz_);
    timeout_s_ = get_double_param_or(sensor_info, "dvl_timeout_s", timeout_s_);
    sim_fom_ = get_double_param_or(sensor_info, "sim_fom", sim_fom_);
    dvl_ip_ = get_param_or(sensor_info, "dvl_ip", dvl_ip_);
    dvl_port_ = get_int_param_or(sensor_info, "dvl_port", dvl_port_);
    stonefish_topic_ = get_param_or(sensor_info, "stonefish_topic", stonefish_topic_);
    stonefish_altitude_topic_ =
      get_param_or(sensor_info, "stonefish_altitude_topic", stonefish_altitude_topic_);
  } catch (const std::exception &) {
    return false;
  }

  if (environment_ == "sim") {
    if (!sim_node_) {
      return false;
    }

    if (!stonefish_topic_.empty()) {
      twist_sub_ =
        sim_node_->create_subscription<geometry_msgs::msg::TwistStamped>(
        stonefish_topic_,
        rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg)
        {
          std::lock_guard<std::mutex> lock(data_mutex_);
          last_rx_time_ = std::chrono::steady_clock::now();
          last_time_ =
            static_cast<double>(msg->header.stamp.sec) +
            static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
          last_vx_ = msg->twist.linear.x;
          last_vy_ = msg->twist.linear.y;
          last_vz_ = msg->twist.linear.z;
          last_fom_ = sim_fom_;
          last_velocity_valid_ = 1.0;
          last_status_ = 0.0;
          last_format_code_ = 0.0;
        });
    }

    if (!stonefish_altitude_topic_.empty()) {
      altitude_sub_ =
        sim_node_->create_subscription<sensor_msgs::msg::Range>(
        stonefish_altitude_topic_,
        rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Range::SharedPtr msg)
        {
          std::lock_guard<std::mutex> lock(data_mutex_);
          last_rx_time_ = std::chrono::steady_clock::now();
          last_altitude_ = msg->range;
          for (auto & beam : last_beams_) {
            beam.distance = msg->range;
            beam.valid = 1.0;
          }
        });
    }
  }

  initialized_ = true;
  active_ = false;
  return true;
}

bool DvlA50Interface::activate()
{
  if (!initialized_) {
    return false;
  }

  if (environment_ == "real" && !setupConnection()) {
    return false;
  }

  active_ = true;
  return true;
}

bool DvlA50Interface::deactivate()
{
  active_ = false;
  closeConnection();
  return true;
}

bool DvlA50Interface::cleanup()
{
  active_ = false;
  closeConnection();
  twist_sub_.reset();
  altitude_sub_.reset();
  rx_buffer_.clear();
  initialized_ = false;
  return true;
}

bool DvlA50Interface::read(std::unordered_map<std::string, double> & states)
{
  if (!initialized_ || !active_) {
    return false;
  }

  if (environment_ == "real") {
    if (socket_fd_ < 0) {
      static auto last_reconnect_attempt = std::chrono::steady_clock::time_point{};
      const auto reconnect_now = std::chrono::steady_clock::now();

      if (reconnect_now - last_reconnect_attempt > std::chrono::seconds(1)) {
        last_reconnect_attempt = reconnect_now;

        if (!setupConnection()) {
          return false;
        }
      } else {
        return false;
      }
    }

    receiveAndParseAvailable();
  }

  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(data_mutex_);

  const double age_s =
    std::chrono::duration<double>(now - last_rx_time_).count();

  if (age_s > timeout_s_) {
    resetTimedOutStates(states);
    return false;
  }

  setStates(states);
  return true;
}

bool DvlA50Interface::setupConnection()
{
  closeConnection();

  socket_fd_ = socket(AF_INET, SOCK_STREAM, 0);
  if (socket_fd_ < 0) {
    return false;
  }

  sockaddr_in dvl_addr{};
  dvl_addr.sin_family = AF_INET;
  dvl_addr.sin_port = htons(static_cast<uint16_t>(dvl_port_));

  if (inet_pton(AF_INET, dvl_ip_.c_str(), &dvl_addr.sin_addr) <= 0) {
    closeConnection();
    return false;
  }

  const int flags = fcntl(socket_fd_, F_GETFL, 0);
  if (flags < 0 || fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
    closeConnection();
    return false;
  }

  const int result = connect(
    socket_fd_,
    reinterpret_cast<sockaddr *>(&dvl_addr),
    sizeof(dvl_addr));

  if (result < 0 && errno != EINPROGRESS) {
    closeConnection();
    return false;
  }

  fd_set write_fds;
  FD_ZERO(&write_fds);
  FD_SET(socket_fd_, &write_fds);

  timeval timeout{};
  timeout.tv_sec = static_cast<int>(timeout_s_);
  timeout.tv_usec = static_cast<int>((timeout_s_ - timeout.tv_sec) * 1000000.0);

  const int ready = select(socket_fd_ + 1, nullptr, &write_fds, nullptr, &timeout);
  if (ready <= 0) {
    closeConnection();
    return false;
  }

  int socket_error = 0;
  socklen_t socket_error_len = sizeof(socket_error);
  if (getsockopt(socket_fd_, SOL_SOCKET, SO_ERROR, &socket_error, &socket_error_len) < 0 ||
      socket_error != 0)
  {
    closeConnection();
    return false;
  }

  return true;
}

void DvlA50Interface::closeConnection()
{
  if (socket_fd_ >= 0) {
    close(socket_fd_);
    socket_fd_ = -1;
  }
}

bool DvlA50Interface::receiveAndParseAvailable()
{
  if (socket_fd_ < 0) {
    return false;
  }

  std::array<char, 4096> buffer{};
  std::string latest_velocity_report;
  bool has_latest_velocity_report = false;

  while (true) {
    const ssize_t n = recv(socket_fd_, buffer.data(), buffer.size(), 0);
    if (n < 0) {
      if (errno == EWOULDBLOCK || errno == EAGAIN) {
        break;
      }

      closeConnection();
      break;
    }

    if (n == 0) {
      closeConnection();
      break;
    }

    rx_buffer_.append(buffer.data(), static_cast<size_t>(n));

    size_t line_start = 0;
    size_t newline = rx_buffer_.find('\n', line_start);
    while (newline != std::string::npos) {
      std::string line = rx_buffer_.substr(line_start, newline - line_start);

      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }

      if (!line.empty() && is_velocity_report(line)) {
        latest_velocity_report = line;
        has_latest_velocity_report = true;
      }

      line_start = newline + 1;
      newline = rx_buffer_.find('\n', line_start);
    }

    if (line_start > 0) {
      rx_buffer_.erase(0, line_start);
    }

    if (rx_buffer_.size() > 65536) {
      rx_buffer_.clear();
    }
  }

  if (has_latest_velocity_report) {
    return parseVelocityReport(latest_velocity_report);
  }

  return false;
}

bool DvlA50Interface::parseVelocityReport(const std::string & json)
{
  if (!is_velocity_report(json)) {
    return false;
  }

  double vx = 0.0;
  double vy = 0.0;
  double vz = 0.0;
  double fom = 0.0;
  double altitude = 0.0;
  double report_time = 0.0;
  double status = 0.0;
  bool velocity_valid = false;

  if (!json_double(json, "vx", vx)) {
    return false;
  }
  if (!json_double(json, "vy", vy)) {
    return false;
  }
  if (!json_double(json, "vz", vz)) {
    return false;
  }
  if (!json_double(json, "fom", fom)) {
    return false;
  }
  if (!json_double(json, "altitude", altitude)) {
    return false;
  }
  if (!json_bool(json, "velocity_valid", velocity_valid)) {
    return false;
  }

  (void)json_double(json, "time", report_time);
  (void)json_double(json, "status", status);

  std::array<BeamData, 4> beams{};
  std::size_t pos = 0;
  if (next_value(json, "transducers", pos) && json[pos] == '[') {
    const std::string_view transducers = std::string_view(json).substr(pos);

    std::size_t object_begin = 0;
    for (auto & beam : beams) {
      object_begin = transducers.find('{', object_begin);
      const std::size_t object_end = transducers.find('}', object_begin);
      if (object_begin == std::string_view::npos || object_end == std::string_view::npos) {
        break;
      }

      const auto object = transducers.substr(object_begin, object_end - object_begin);
      bool beam_valid = false;
      (void)json_double(object, "id", beam.id);
      (void)json_double(object, "velocity", beam.velocity);
      (void)json_double(object, "distance", beam.distance);
      (void)json_double(object, "rssi", beam.rssi);
      (void)json_double(object, "nsd", beam.nsd);
      (void)json_bool(object, "beam_valid", beam_valid);
      beam.valid = beam_valid ? 1.0 : 0.0;

      object_begin = object_end;
    }
  }

  std::lock_guard<std::mutex> lock(data_mutex_);
  last_rx_time_ = std::chrono::steady_clock::now();
  last_time_ = report_time;
  last_vx_ = vx;
  last_vy_ = vy;
  last_vz_ = vz;
  last_fom_ = fom;
  last_altitude_ = altitude;
  last_velocity_valid_ = velocity_valid ? 1.0 : 0.0;
  last_status_ = status;
  last_format_code_ = 0.0;
  last_beams_ = beams;

  return true;
}

void DvlA50Interface::resetTimedOutStates(std::unordered_map<std::string, double> & states)
{
  set_state_if_exists(states, "linear_velocity.x", 0.0);
  set_state_if_exists(states, "linear_velocity.y", 0.0);
  set_state_if_exists(states, "linear_velocity.z", 0.0);
  set_state_if_exists(states, "fom", 0.0);
  set_state_if_exists(states, "altitude", 0.0);
  set_state_if_exists(states, "velocity_valid", 0.0);
  set_state_if_exists(states, "status", 0.0);
  set_state_if_exists(states, "time", 0.0);
  set_state_if_exists(states, "format_code", 0.0);
}

void DvlA50Interface::setStates(std::unordered_map<std::string, double> & states)
{
  set_state_if_exists(states, "linear_velocity.x", last_vx_);
  set_state_if_exists(states, "linear_velocity.y", last_vy_);
  set_state_if_exists(states, "linear_velocity.z", last_vz_);
  set_state_if_exists(states, "fom", last_fom_);
  set_state_if_exists(states, "altitude", last_altitude_);
  set_state_if_exists(states, "velocity_valid", last_velocity_valid_);
  set_state_if_exists(states, "status", last_status_);
  set_state_if_exists(states, "time", last_time_);
  set_state_if_exists(states, "format_code", last_format_code_);

  for (size_t i = 0; i < last_beams_.size(); ++i) {
    const std::string prefix = "beam" + std::to_string(i) + ".";
    set_state_if_exists(states, prefix + "id", last_beams_[i].id);
    set_state_if_exists(states, prefix + "velocity", last_beams_[i].velocity);
    set_state_if_exists(states, prefix + "distance", last_beams_[i].distance);
    set_state_if_exists(states, prefix + "rssi", last_beams_[i].rssi);
    set_state_if_exists(states, prefix + "nsd", last_beams_[i].nsd);
    set_state_if_exists(states, prefix + "valid", last_beams_[i].valid);
  }
}

}  // namespace sura_hardware_interface

PLUGINLIB_EXPORT_CLASS(
  sura_hardware_interface::DvlA50Interface,
  sura_hardware_interface::SensorInterfaceBase)
