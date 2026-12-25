// The same node as my_robot/safety_gate.py, without the hold service and the parameter rules.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using geometry_msgs::msg::Twist;
using sensor_msgs::msg::LaserScan;
using Clock = std::chrono::steady_clock;

// --8<-- [start:node]
class SafetyGate : public rclcpp::Node
{
public:
  SafetyGate()
  : Node("safety_gate")
  {
    half_width_ = declare_parameter("half_width", 0.16);
    margin_ = declare_parameter("margin", 0.20);
    reaction_ = declare_parameter("reaction", 0.35);
    decel_ = declare_parameter("decel", 0.5);
    timeout_ = std::chrono::duration<double>(declare_parameter("timeout", 0.5));

    using std::placeholders::_1;
    // Keep every handle in a member: a subscription or timer dies with its last shared pointer.
    cmd_sub_ = create_subscription<Twist>(
      "cmd_vel_in", rclcpp::QoS(1).best_effort(), std::bind(&SafetyGate::on_cmd, this, _1));
    scan_sub_ = create_subscription<LaserScan>(
      "scan", rclcpp::SensorDataQoS(), std::bind(&SafetyGate::on_scan, this, _1));
    pub_ = create_publisher<Twist>("cmd_vel", 1);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&SafetyGate::on_timer, this));
  }

private:
  void on_cmd(const Twist & msg)
  {
    if (std::isfinite(msg.linear.x) && std::isfinite(msg.angular.z)) {
      cmd_ = msg;
      cmd_time_ = Clock::now();
    }
  }

  void on_scan(const LaserScan & msg)
  {
    distance_ = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < msg.ranges.size(); ++i) {
      const double r = msg.ranges[i], angle = msg.angle_min + i * msg.angle_increment;
      if (std::isnan(r) || r > msg.range_max || std::cos(angle) <= 0) {continue;}
      if (r < msg.range_min) {distance_ = 0.0; break;}      // too close to measure: contact
      const double x = r * std::cos(angle), y = r * std::sin(angle);
      if (std::abs(y) <= half_width_) {distance_ = std::min(distance_, x);}
    }
    scan_time_ = Clock::now();
  }

  void on_timer()
  {
    Twist out;                                              // zero: a stop until proven otherwise
    const auto now = Clock::now();
    if (now - cmd_time_ < timeout_ && now - scan_time_ < timeout_) {
      const double age = std::chrono::duration<double>(now - scan_time_).count();
      const double free = std::max(distance_ - margin_, 0.0), b = decel_ * (reaction_ + age);
      const double v_max = std::sqrt(b * b + 2 * decel_ * free) - b;
      const double v = cmd_.linear.x, scale = v > v_max ? v_max / v : 1.0;
      out.linear.x = v * scale;
      out.angular.z = cmd_.angular.z * scale;
    }
    pub_->publish(out);
  }

  double half_width_, margin_, reaction_, decel_, distance_ = 0.0;
  std::chrono::duration<double> timeout_;
  Twist cmd_;
  Clock::time_point cmd_time_{}, scan_time_{};              // the epoch: long ago, so not fresh
  rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<Twist>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyGate>());
  rclcpp::shutdown();
}
// --8<-- [end:node]
