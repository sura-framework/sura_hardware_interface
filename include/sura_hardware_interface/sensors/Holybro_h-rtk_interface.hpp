#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/range.hpp"

#include "sura_hardware_interface/sensors/sensor_interface_base.hpp"

namespace sura_hardware_interface
{

class HolybroInterface : public SensorInterfaceBase
{
public:
  bool initialize(
    const hardware_interface::ComponentInfo & sensor_info,
    const hardware_interface::HardwareInfo & hardware_info,
    const std::string & environment,
    const rclcpp::Node::SharedPtr & sim_node) override;

  bool activate() override;

  bool deactivate() override;

  bool cleanup() override;

  bool read(std::unordered_map<std::string, double> & states) override;

private:
  bool setupSocket();

  void closeSocket();

/*
  void sendCommand(const std::string & command);
*/
  bool receiveAndParseOnce();

  bool initialized_{false};
  bool active_{false};

  std::string sensor_name_;
  std::string environment_{"real"};

  double read_rate_hz_{20.0};
  double sim_holybro_gps_confidence_{100.0};

  rclcpp::Node::SharedPtr sim_node_;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr dvl_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr altitude_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr holybro_gps_sub_;

  std::string stonefish_topic_;
  std::string stonefish_altitude_topic_;
  std::string stonefish_gps_topic_;

  std::string holybro_gps_ip_{"192.168.1.99"};
  int listen_port_{10110};
  int command_port_{50000};

  double min_confidence_{50.0};
  double timeout_s_{1.0};

  int socket_fd_{-1};

  std::mutex data_mutex_;

  std::chrono::steady_clock::time_point last_rx_time_{
    std::chrono::steady_clock::now()};

  
  bool have_seq_{false};
  uint32_t last_seq_{0};
  bool have_itow_{false};
  uint32_t last_itow_ms_{0};
  uint64_t lost_packets_{0};
  uint64_t bad_packets_{0};

  double last_h_acc_{0.0};
  double last_v_acc_{0.0};
  double last_vel_e_{0.0};
  double last_vel_n_{0.0};
  double last_vel_u_{0.0};
  double last_s_acc_{0.0};
  double last_fix_type_{0.0};
  double last_carr_soln_{0.0};
  double last_num_sv_{0.0};
  double last_mag_valid_{0.0};
  double last_mag_x_{0.0};
  double last_mag_y_{0.0};
  double last_mag_z_{0.0};

  double last_confidence_{0.0};

  double last_distance_z_{0.0};
  bool last_distance_z_valid_{false};

  double last_gps_latitude_{0.0};
  double last_gps_longitude_{0.0};
  double last_gps_altitude_{0.0};
  double last_gps_valid_{0.0};
};

}  // namespace sura_hardware_interface
