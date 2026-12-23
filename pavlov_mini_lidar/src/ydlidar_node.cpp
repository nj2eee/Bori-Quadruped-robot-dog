/* ROS 2 driver node for the bundled YDLIDAR C++ SDK. */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "CYdLidar.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace {
std::vector<float> split(const std::string &value, char delim) {
  std::vector<float> result;
  std::stringstream stream(value);
  std::string token;
  while (std::getline(stream, token, delim)) {
    if (!token.empty()) result.push_back(std::stof(token));
  }
  return result;
}
}

class YDLidarNode : public rclcpp::Node {
 public:
  YDLidarNode() : Node("ydlidar_node") {
    const auto port = declare_parameter<std::string>("port", "/dev/ydlidar");
    const auto baudrate = declare_parameter<int>("baudrate", 230400);
    frame_id_ = declare_parameter<std::string>("frame_id", "laser_frame");
    const auto resolution_fixed = declare_parameter<bool>("resolution_fixed", true);
    const auto auto_reconnect = declare_parameter<bool>("auto_reconnect", true);
    const auto reversion = declare_parameter<bool>("reversion", true);
    auto angle_min = declare_parameter<double>("angle_min", -180.0);
    auto angle_max = declare_parameter<double>("angle_max", 180.0);
    const auto max_range = declare_parameter<double>("range_max", 64.0);
    const auto min_range = declare_parameter<double>("range_min", 0.01);
    auto frequency = declare_parameter<double>("frequency", 10.0);
    const auto ignore_string = declare_parameter<std::string>("ignore_array", "");
    const auto sample_rate = declare_parameter<int>("samp_rate", 5);
    const auto single_channel = declare_parameter<bool>("isSingleChannel", false);
    const auto tof_lidar = declare_parameter<bool>("isTOFLidar", false);
    const auto inverted = declare_parameter<bool>("inverted", true);

    auto ignore_array = split(ignore_string, ',');
    if (ignore_array.size() % 2 != 0) {
      RCLCPP_ERROR(get_logger(), "ignore_array must contain start/end pairs");
      ignore_array.pop_back();
    }
    for (float angle : ignore_array) {
      if (angle < -180.0F || angle > 180.0F) {
        RCLCPP_ERROR(get_logger(), "ignore_array angles must be within -180..180 degrees");
      }
    }
    if (frequency < 3.0) frequency = 7.0;
    if (frequency > 15.7) frequency = 15.7;
    if (angle_max < angle_min) std::swap(angle_max, angle_min);

    publisher_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    laser_.setSerialPort(port);
    laser_.setSerialBaudrate(baudrate);
    laser_.setMaxRange(max_range);
    laser_.setMinRange(min_range);
    laser_.setMaxAngle(angle_max);
    laser_.setMinAngle(angle_min);
    laser_.setReversion(reversion);
    laser_.setFixedResolution(resolution_fixed);
    laser_.setAutoReconnect(auto_reconnect);
    laser_.setScanFrequency(frequency);
    laser_.setIgnoreArray(ignore_array);
    laser_.setSampleRate(sample_rate);
    laser_.setInverted(inverted);
    laser_.setSingleChannel(single_channel);
    laser_.setLidarType(tof_lidar ? TYPE_TOF : TYPE_TRIANGLE);
    RCLCPP_INFO(get_logger(), "Starting YDLIDAR SDK %s on %s", "1.4.6", port.c_str());
    ready_ = laser_.initialize();
    if (ready_) {
      ready_ = laser_.turnOn();
    }
    if (!ready_) {
      RCLCPP_ERROR(get_logger(), "Could not initialize/start the lidar; check the port, permissions, and device");
    }
  }

  ~YDLidarNode() override {
    if (ready_) laser_.turnOff();
    laser_.disconnecting();
  }

  void poll() {
    if (!ready_) return;
    bool hard_error = false;
    LaserScan raw_scan;
    if (!laser_.doProcessSimple(raw_scan, hard_error)) {
      if (hard_error) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "YDLIDAR read reported a hard error");
      return;
    }
    const auto increment = raw_scan.config.angle_increment;
    if (increment <= 0.0) return;
    const auto count = static_cast<std::size_t>(std::max(1.0, std::round(
        (raw_scan.config.max_angle - raw_scan.config.min_angle) / increment) + 1.0));
    sensor_msgs::msg::LaserScan message;
    message.header.stamp.sec = static_cast<int32_t>(raw_scan.stamp / 1000000000ULL);
    message.header.stamp.nanosec = static_cast<uint32_t>(raw_scan.stamp % 1000000000ULL);
    message.header.frame_id = frame_id_;
    message.angle_min = raw_scan.config.min_angle;
    message.angle_max = raw_scan.config.max_angle;
    message.angle_increment = increment;
    message.scan_time = raw_scan.config.scan_time;
    message.time_increment = raw_scan.config.time_increment;
    message.range_min = raw_scan.config.min_range;
    message.range_max = raw_scan.config.max_range;
    message.ranges.assign(count, std::numeric_limits<float>::infinity());
    message.intensities.assign(count, 0.0F);
    for (const auto &point : raw_scan.points) {
      const auto index = static_cast<long>(std::lround((point.angle - raw_scan.config.min_angle) / increment));
      if (index >= 0 && static_cast<std::size_t>(index) < count) {
        message.ranges[static_cast<std::size_t>(index)] = point.range;
        message.intensities[static_cast<std::size_t>(index)] = point.intensity;
      }
    }
    publisher_->publish(message);
  }

 private:
  std::string frame_id_;
  bool ready_{false};
  CYdLidar laser_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<YDLidarNode>();
  rclcpp::Rate rate(20.0);
  while (rclcpp::ok()) {
    node->poll();
    rclcpp::spin_some(node);
    rate.sleep();
  }
  rclcpp::shutdown();
  return 0;
}
