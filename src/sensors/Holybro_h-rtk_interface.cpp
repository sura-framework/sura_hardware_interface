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

#include "sura_hardware_interface/sensors/Holybro_h-rtk_interface.hpp"

#include <array>
#include <cerrno>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include "pluginlib/class_list_macros.hpp"
#include "sura_hardware_interface/sensors/sensor_utils.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

namespace sura_hardware_interface
{

namespace
{

// Lectores little-endian byte a byte: no dependen del orden de bytes del PC
// ni de la alineación del buffer.
uint16_t read_u16(const uint8_t * b, const std::size_t off)
{
  return static_cast<uint16_t>(
    static_cast<uint16_t>(b[off]) |
    (static_cast<uint16_t>(b[off + 1]) << 8));
}

uint32_t read_u32(const uint8_t * b, const std::size_t off)
{
  return static_cast<uint32_t>(b[off]) |
         (static_cast<uint32_t>(b[off + 1]) << 8) |
         (static_cast<uint32_t>(b[off + 2]) << 16) |
         (static_cast<uint32_t>(b[off + 3]) << 24);
}

uint64_t read_u64(const uint8_t * b, const std::size_t off)
{
  return static_cast<uint64_t>(read_u32(b, off)) |
         (static_cast<uint64_t>(read_u32(b, off + 4)) << 32);
}

int16_t read_i16(const uint8_t * b, const std::size_t off)
{
  return static_cast<int16_t>(read_u16(b, off));
}

int32_t read_i32(const uint8_t * b, const std::size_t off)
{
  return static_cast<int32_t>(read_u32(b, off));
}

int64_t read_i64(const uint8_t * b, const std::size_t off)
{
  return static_cast<int64_t>(read_u64(b, off));
}

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, sin reflejar, sin XOR final.
uint16_t crc16_ccitt_false(const uint8_t * data, const std::size_t len)
{
  uint16_t crc = 0xFFFF;

  for (std::size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;

    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ?
        static_cast<uint16_t>((crc << 1) ^ 0x1021) :
        static_cast<uint16_t>(crc << 1);
    }
  }

  return crc;
}

// Formato del paquete F9 (ver comentario del firmware).
constexpr std::size_t kPacketSize = 68;
constexpr uint8_t kPacketVersion = 1;

}  // namespace

bool HolybroInterface::initialize(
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
    std::cerr << "[GPS] Unsupported environment: " << environment_ << std::endl;
    return false;
  }

  try {
    read_rate_hz_ = get_double_param_or(
      sensor_info,
      "read_rate_hz",
      read_rate_hz_);

    holybro_gps_ip_ = get_param_or(
      sensor_info,
      "holybro_gps_ip",
      holybro_gps_ip_);

    listen_port_ = get_int_param_or(
      sensor_info,
      "holybro_gps_listen_port",
      listen_port_);

    command_port_ = get_int_param_or(
      sensor_info,
      "holybro_gps_command_port",
      command_port_);

    min_confidence_ = get_double_param_or(
      sensor_info,
      "holybro_gps_min_confidence",
      min_confidence_);

    timeout_s_ = get_double_param_or(
      sensor_info,
      "holybro_gps_timeout_s",
      timeout_s_);

    // GpsInterface calls it stonefish_topic, so both names are valid.
    stonefish_gps_topic_ = get_param_or(
      sensor_info,
      "stonefish_gps_topic",
      get_param_or(sensor_info, "stonefish_topic", ""));
  } catch (const std::exception & e) {
    std::cerr << "[GPS] Error parsing parameters for sensor '"
              << sensor_name_ << "': " << e.what() << std::endl;
    return false;
  }

  if (environment_ == "real") {
    if (!setupSocket()) {
      return false;
    }
  }

  if (environment_ == "sim") {
    if (!sim_node_) {
      std::cerr << "[GPS] sim_node is null in simulation mode" << std::endl;
      return false;
    }

    if (stonefish_gps_topic_.empty()) {
      std::cerr << "[GPS] Missing parameter 'stonefish_gps_topic' or 'stonefish_topic' in sim mode"
                << std::endl;
      return false;
    }
    holybro_gps_sub_ =
      sim_node_->create_subscription<sensor_msgs::msg::NavSatFix>(
      stonefish_gps_topic_,
      rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg)
      {
        std::lock_guard<std::mutex> lock(data_mutex_);

        last_rx_time_ = std::chrono::steady_clock::now();

        last_gps_latitude_ = msg->latitude;
        last_gps_longitude_ = msg->longitude;
        last_gps_altitude_ = msg->altitude;

        if (msg->status.status >= sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
          last_gps_valid_ = 1.0;
        } else {
          last_gps_valid_ = 0.0;
        }
      });
  }

  initialized_ = true;
  active_ = false;

  return true;
}

bool HolybroInterface::activate()
{
  if (!initialized_) {
    return false;
  }

  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    last_rx_time_ = std::chrono::steady_clock::now();

    last_gps_latitude_ = 0.0;
    last_gps_longitude_ = 0.0;
    last_gps_altitude_ = 0.0;
    last_gps_valid_ = 0.0;
  }

  active_ = true;
  return true;
}

bool HolybroInterface::deactivate()
{
  active_ = false;
  return true;
}

bool HolybroInterface::cleanup()
{
  active_ = false;
  initialized_ = false;

  if (environment_ == "real") {
    closeSocket();
  }

  holybro_gps_sub_.reset();
  sim_node_.reset();

  return true;
}

bool HolybroInterface::read(std::unordered_map<std::string, double> & states)
{
  if (!initialized_ || !active_) {
    return false;
  }

  if (environment_ == "real") {
    while (receiveAndParseOnce()) {
    }
  }

  const auto now = std::chrono::steady_clock::now();

  std::lock_guard<std::mutex> lock(data_mutex_);

  const double age_s =
    std::chrono::duration<double>(now - last_rx_time_).count();

  if (age_s > timeout_s_) {
    set_state_if_exists(states, "gps.latitude", 0.0);
    set_state_if_exists(states, "gps.longitude", 0.0);
    set_state_if_exists(states, "gps.altitude", 0.0);
    set_state_if_exists(states, "gps.valid", 0.0);
    set_state_if_exists(states, "gps.h_acc", 0.0);
    set_state_if_exists(states, "gps.v_acc", 0.0);
    set_state_if_exists(states, "gps.carr_soln", 0.0);

    return false;
  }

  set_state_if_exists(states, "gps.latitude", last_gps_latitude_);
  set_state_if_exists(states, "gps.longitude", last_gps_longitude_);
  set_state_if_exists(states, "gps.altitude", last_gps_altitude_);
  set_state_if_exists(states, "gps.valid", last_gps_valid_);
  set_state_if_exists(states, "gps.h_acc", last_h_acc_);
  set_state_if_exists(states, "gps.v_acc", last_v_acc_);
  set_state_if_exists(states, "gps.carr_soln", last_carr_soln_);

  return true;
}

bool HolybroInterface::setupSocket()
{
  socket_fd_ = socket(AF_INET, SOCK_DGRAM, 0);

  if (socket_fd_ < 0) {
    std::cerr << "[GPS] Error creating UDP socket: "
              << std::strerror(errno) << std::endl;
    return false;
  }

  int reuse = 1;

  if (setsockopt(socket_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0) {
    std::cerr << "[GPS] Error setting SO_REUSEADDR: "
              << std::strerror(errno) << std::endl;
    closeSocket();
    return false;
  }

  sockaddr_in local_addr{};
  local_addr.sin_family = AF_INET;
  local_addr.sin_addr.s_addr = INADDR_ANY;
  local_addr.sin_port = htons(static_cast<uint16_t>(listen_port_));

  if (bind(socket_fd_, reinterpret_cast<sockaddr *>(&local_addr), sizeof(local_addr)) < 0) {
    std::cerr << "[GPS] Error binding UDP socket on port "
              << listen_port_ << ": " << std::strerror(errno) << std::endl;
    closeSocket();
    return false;
  }

  const int flags = fcntl(socket_fd_, F_GETFL, 0);

  if (flags < 0) {
    std::cerr << "[GPS] Error getting socket flags: "
              << std::strerror(errno) << std::endl;
    closeSocket();
    return false;
  }

  if (fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK) < 0) {
    std::cerr << "[GPS] Error setting non-blocking socket: "
              << std::strerror(errno) << std::endl;
    closeSocket();
    return false;
  }

  std::cout << "[GPS] Listening UDP on port " << listen_port_ << std::endl;
  return true;
}

void HolybroInterface::closeSocket()
{
  if (socket_fd_ >= 0) {
    close(socket_fd_);
    socket_fd_ = -1;
  }
}

// Lee un datagrama UDP y, si es un paquete F9 válido, actualiza los last_*.
// Devuelve false solo cuando no queda nada en el socket (o hay error de socket),
// para que el while de read() vacíe la cola aunque haya paquetes corruptos.
bool HolybroInterface::receiveAndParseOnce()
{
  if (socket_fd_ < 0) {
    return false;
  }

  // Más grande que el paquete para detectar datagramas de tamaño incorrecto
  std::array<uint8_t, 256> buffer{};

  const ssize_t n = recvfrom(
    socket_fd_,
    buffer.data(),
    buffer.size(),
    0,
    nullptr,
    nullptr);

  if (n < 0) {
    if (errno != EWOULDBLOCK && errno != EAGAIN) {
      std::cerr << "[GPS] recvfrom error: "
                << std::strerror(errno) << std::endl;
    }
    return false;
  }

  const uint8_t * b = buffer.data();

  if (static_cast<std::size_t>(n) != kPacketSize) {
    ++bad_packets_;
    return true;
  }

  if (b[0] != 'F' || b[1] != '9' || b[2] != kPacketVersion) {
    ++bad_packets_;
    return true;
  }

  if (crc16_ccitt_false(b, 66) != read_u16(b, 66)) {
    ++bad_packets_;
    return true;
  }

  const uint8_t flags = b[3];
  const uint32_t seq = read_u32(b, 4);
  const uint32_t itow_ms = read_u32(b, 8);

  // Paquetes perdidos (aritmética u32: funciona también al dar la vuelta)
  if (have_seq_) {
    const uint32_t gap = seq - (last_seq_ + 1u);

    if (gap != 0u) {
      if (gap < 100000u) {
        lost_packets_ += gap;
      } else {
        // seq hacia atrás o salto enorme: el micro se ha reiniciado
        std::cerr << "[GPS] Sequence restarted (" << last_seq_
                  << " -> " << seq << ")" << std::endl;
      }
    }
  }

  last_seq_ = seq;
  have_seq_ = true;

  // Medida repetida: mismo iTOW que la anterior
  if (have_itow_ && itow_ms == last_itow_ms_) {
    return true;
  }

  last_itow_ms_ = itow_ms;
  have_itow_ = true;

  const bool gnss_fix_ok = (flags & 0x01) != 0;
  const bool mag_valid = (flags & 0x02) != 0;

  const uint8_t fix_type = b[56];
  const uint8_t carr_soln = b[57];
  const uint8_t num_sv = b[58];

  const double latitude = static_cast<double>(read_i64(b, 12)) * 1e-9;
  const double longitude = static_cast<double>(read_i64(b, 20)) * 1e-9;
  const double altitude = static_cast<double>(read_i32(b, 28)) * 1e-4;

  const double h_acc = static_cast<double>(read_u32(b, 32)) * 1e-4;
  const double v_acc = static_cast<double>(read_u32(b, 36)) * 1e-4;

  const double vel_n = static_cast<double>(read_i32(b, 40)) * 1e-3;
  const double vel_e = static_cast<double>(read_i32(b, 44)) * 1e-3;
  const double vel_d = static_cast<double>(read_i32(b, 48)) * 1e-3;
  const double s_acc = static_cast<double>(read_u32(b, 52)) * 1e-3;

  const double mag_x = static_cast<double>(read_i16(b, 60));
  const double mag_y = static_cast<double>(read_i16(b, 62));
  const double mag_z = static_cast<double>(read_i16(b, 64));

  {
    std::lock_guard<std::mutex> lock(data_mutex_);

    last_rx_time_ = std::chrono::steady_clock::now();

    last_gps_latitude_ = latitude;
    last_gps_longitude_ = longitude;
    last_gps_altitude_ = altitude;
    last_gps_valid_ = (gnss_fix_ok && fix_type >= 2) ? 1.0 : 0.0;

    last_h_acc_ = h_acc;
    last_v_acc_ = v_acc;

    // ENU: x = Este, y = Norte, z = Arriba
    last_vel_e_ = vel_e;
    last_vel_n_ = vel_n;
    last_vel_u_ = -vel_d;
    last_s_acc_ = s_acc;

    last_fix_type_ = static_cast<double>(fix_type);
    last_carr_soln_ = static_cast<double>(carr_soln);
    last_num_sv_ = static_cast<double>(num_sv);

    last_mag_valid_ = mag_valid ? 1.0 : 0.0;
    last_mag_x_ = mag_x;
    last_mag_y_ = mag_y;
    last_mag_z_ = mag_z;
  }

  return true;
}

}  // namespace sura_hardware_interface

PLUGINLIB_EXPORT_CLASS(
  sura_hardware_interface::HolybroInterface,
  sura_hardware_interface::SensorInterfaceBase)
