#include <cmath>
#include <cstdio>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class YDLidarClient : public rclcpp::Node {
 public:
  YDLidarClient() : Node("ydlidar_client") {
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr scan) { on_scan(scan); });
  }
 private:
  void on_scan(const sensor_msgs::msg::LaserScan::ConstSharedPtr &scan) {
    const auto count = scan->ranges.size();
    RCLCPP_INFO(get_logger(), "Received scan in frame '%s' with %zu ranges",
                scan->header.frame_id.c_str(), count);
    RCLCPP_INFO(get_logger(), "Angle range: [%.1f, %.1f] degrees",
                scan->angle_min * 180.0 / M_PI, scan->angle_max * 180.0 / M_PI);
    for (std::size_t i = 0; i < count; ++i) {
      const double degree = (scan->angle_min + scan->angle_increment * i) * 180.0 / M_PI;
      if (degree > -5.0 && degree < 5.0) {
        RCLCPP_INFO(get_logger(), "angle-distance [%.1f deg] = %.3f m", degree, scan->ranges[i]);
      }
    }
  }
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<YDLidarClient>());
  rclcpp::shutdown();
  return 0;
}
