// Two wheels behind a serial port, seen by ros2_control as two joints.
//   to the board   "V <left> <right>\n"    rad/s, on every cycle
//   from the board "E <left> <right>\n"    encoder ticks since power-up, about 50 times a second
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace my_robot_hardware
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

class WheelSystem : public hardware_interface::SystemInterface
{
public:
  // --8<-- [start:init]
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {return CallbackReturn::ERROR;}
    if (info_.joints.size() != 2) {
      RCLCPP_ERROR(log_, "two joints expected, %zu found", info_.joints.size());
      return CallbackReturn::ERROR;
    }
    port_ = info_.hardware_parameters.at("port");
    rad_per_tick_ = 2 * M_PI / std::stod(info_.hardware_parameters.at("ticks_per_turn"));
    timeout_ = std::stod(info_.hardware_parameters.at("timeout"));
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> out;
    for (size_t i = 0; i < 2; ++i) {
      out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_[i]);
      out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_[i]);
    }
    return out;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> out;
    for (size_t i = 0; i < 2; ++i) {
      out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &command_[i]);
    }
    return out;
  }
  // --8<-- [end:init]

  // --8<-- [start:activate]
  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);        // never wait inside the control loop
    if (fd_ < 0) {
      RCLCPP_ERROR(log_, "cannot open %s", port_.c_str());
      return CallbackReturn::ERROR;
    }
    termios tty{};
    tcgetattr(fd_, &tty);
    cfmakeraw(&tty);                                                    // bytes as they come, no echo
    cfsetspeed(&tty, B115200);
    tcsetattr(fd_, TCSANOW, &tty);
    tcflush(fd_, TCIOFLUSH);                                            // old bytes tell nothing about now
    command_ = {0.0, 0.0};
    first_ = true;
    silent_ = 0.0;
    line_.clear();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    command_ = {0.0, 0.0};
    send();
    ::close(fd_);
    fd_ = -1;
    return CallbackReturn::SUCCESS;
  }
  // --8<-- [end:activate]

  // --8<-- [start:read]
  return_type read(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    silent_ += period.seconds();
    char buffer[256];
    bool fresh = false;
    std::array<long, 2> ticks{};
    for (ssize_t n; (n = ::read(fd_, buffer, sizeof buffer)) > 0; ) {
      for (ssize_t i = 0; i < n; ++i) {
        if (buffer[i] != '\n') {
          if (line_.size() < 64) {line_ += buffer[i];}                  // a broken line cannot grow for ever
          continue;
        }
        long left, right;
        if (std::sscanf(line_.c_str(), "E %ld %ld", &left, &right) == 2) {
          ticks = {left, right};
          fresh = true;
        }
        line_.clear();
      }
    }
    if (fresh) {take(ticks);}                                           // two lines in one cycle: the newer one counts
    if (silent_ > timeout_) {
      RCLCPP_ERROR(log_, "nothing from %s for %.2f s", port_.c_str(), silent_);
      return return_type::ERROR;                                        // ros2_control stops the controllers
    }
    return return_type::OK;
  }

  void take(const std::array<long, 2> & ticks)
  {
    for (size_t i = 0; i < 2; ++i) {
      if (first_) {zero_[i] = ticks[i];}                                // the board may have counted before us
      const double now = (ticks[i] - zero_[i]) * rad_per_tick_;
      velocity_[i] = first_ ? 0.0 : (now - position_[i]) / silent_;
      position_[i] = now;
    }
    first_ = false;
    silent_ = 0.0;
  }
  // --8<-- [end:read]

  // --8<-- [start:write]
  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    return send() ? return_type::OK : return_type::ERROR;
  }

  bool send()
  {
    char text[64];
    const double left = std::isfinite(command_[0]) ? command_[0] : 0.0;  // a controller that is not ready writes NaN
    const double right = std::isfinite(command_[1]) ? command_[1] : 0.0;
    const int n = std::snprintf(text, sizeof text, "V %.3f %.3f\n", left, right);
    return ::write(fd_, text, n) == n;
  }
  // --8<-- [end:write]

private:
  rclcpp::Logger log_ = rclcpp::get_logger("WheelSystem");
  std::string port_, line_;
  int fd_ = -1;
  bool first_ = true;
  double rad_per_tick_ = 0.0, timeout_ = 0.2, silent_ = 0.0;            // silent_: s since the last good line
  std::array<double, 2> position_{}, velocity_{}, command_{};
  std::array<long, 2> zero_{};
};
}  // namespace my_robot_hardware

PLUGINLIB_EXPORT_CLASS(my_robot_hardware::WheelSystem, hardware_interface::SystemInterface)
