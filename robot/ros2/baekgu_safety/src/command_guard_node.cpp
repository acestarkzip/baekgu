// ROS 2 node around CommandGuard, one per robot. Every name is relative, so a namespace is all a second robot needs.
//   listens   cmd_vel_in (TwistStamped, stamp = when it was SENT), imu/data (Imu)
//   sends     cmd_vel (Twist, 50 Hz), guard/state (String "STATE reason", on change, latched)
//   services  guard/stop (sit down), guard/cut (stop at once), guard/reset (person only)
//   calls     stop (Trigger, on the robot) once the guard has latched, until the robot answers
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "baekgu_safety/command_guard.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace baekgu_safety
{
using std_srvs::srv::Trigger;

class CommandGuardNode : public rclcpp::Node
{
public:
  CommandGuardNode()
  : Node("command_guard"), limits_(read_limits()), guard_(limits_)
  {
    // Only the newest command matters, and a repeated old one is worse than none: no retransmission, no queue.
    const auto newest = rclcpp::QoS(1).best_effort();
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "cmd_vel_in", newest, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {on_command(*m);});
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu/data", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(*m);});
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", rclcpp::QoS(1));
    state_pub_ = create_publisher<std_msgs::msg::String>("guard/state", rclcpp::QoS(10).transient_local());
    services_ = {
      service("guard/stop", [this] {input_.stop = true; return std::string("sitting down");}),
      service("guard/cut", [this] {input_.cut = true; return std::string("stopped");}),
      service("guard/reset", [this] {return reset();})};
    robot_stop_ = create_client<Trigger>("stop");
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(limits_.dt), [this] {step();});
  }

private:
  Limits read_limits()
  {
    Limits l;
    const auto three = [this](const std::string & key, Command & value) {
        const auto v = declare_parameter(key, std::vector<double>(value.begin(), value.end()));
        if (v.size() != 3) {
          throw std::invalid_argument(key + " needs 3 numbers: vx, vy, wz");
        }
        std::copy(v.begin(), v.end(), value.begin());
      };
    three("low", l.low);
    three("high", l.high);
    three("accel", l.accel);
    l.cmd_timeout_s = declare_parameter("cmd_timeout_s", l.cmd_timeout_s);
    l.sensor_timeout_s = declare_parameter("sensor_timeout_s", l.sensor_timeout_s);
    l.max_tilt_rad = declare_parameter("max_tilt_rad", l.max_tilt_rad);
    l.link_gone_s = declare_parameter("link_gone_s", l.link_gone_s);
    return l;
  }

  rclcpp::Service<Trigger>::SharedPtr service(const std::string & name, std::function<std::string()> act)
  {
    return create_service<Trigger>(
      name, [act](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr answer) {
        answer->message = act();
        answer->success = true;
      });
  }

  std::string reset()
  {
    guard_.reset();
    input_ = Input{};              // an old command must not move the robot: it needs a new one
    have_imu_ = false;
    robot_told_ = false;
    last_step_.reset();
    not_before_ = now().seconds();
    return "ready";
  }

  void on_command(const geometry_msgs::msg::TwistStamped & m)
  {
    const double sent = rclcpp::Time(m.header.stamp).seconds(), t = now().seconds();
    if (sent < not_before_ || (input_.cmd_time && sent < *input_.cmd_time) || sent > t + limits_.cmd_timeout_s) {
      return;                      // older than a reset, overtaken by a newer one, or from a wrong clock
    }
    input_.cmd = {m.twist.linear.x, m.twist.linear.y, m.twist.angular.z};
    input_.cmd_time = sent;
  }

  void on_imu(const sensor_msgs::msg::Imu & m)
  {
    const auto & q = m.orientation;
    const double n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    input_.sensor_time = rclcpp::Time(m.header.stamp).seconds();
    if (m.orientation_covariance[0] == -1.0 || !(std::abs(n - 1.0) < 0.1)) {
      input_.roll = input_.pitch = std::numeric_limits<double>::quiet_NaN();   // no orientation in this message
    } else {
      input_.roll = std::atan2(2 * (q.w * q.x + q.y * q.z), n - 2 * (q.x * q.x + q.y * q.y));
      input_.pitch = std::asin(std::max(-1.0, std::min(1.0, 2 * (q.w * q.y - q.z * q.x) / n)));
    }
    have_imu_ = true;
  }

  void step()
  {
    const double t = now().seconds();
    if (!have_imu_ && !input_.cut && !input_.stop) {
      cmd_pub_->publish(geometry_msgs::msg::Twist{});    // nothing measured yet: stand still, nothing latched
      say("WAIT no_imu");
      return;
    }
    input_.now = t;
    input_.loop_dt = last_step_ ? std::optional<double>(t - *last_step_) : std::nullopt;
    last_step_ = t;
    const Output out = guard_.step(input_);
    geometry_msgs::msg::Twist m;
    m.linear.x = out.cmd[0];
    m.linear.y = out.cmd[1];
    m.angular.z = out.cmd[2];
    cmd_pub_->publish(m);
    say(std::string(name(out.state)) + " " + name(out.reason));
    if (out.state == State::Sit || out.state == State::Stop) {
      tell_robot();
    }
  }

  void tell_robot()
  {
    const auto t = std::chrono::steady_clock::now();
    if (robot_told_ || t < ask_again_ || !robot_stop_->service_is_ready()) {
      return;
    }
    ask_again_ = t + std::chrono::milliseconds(500);
    robot_stop_->async_send_request(
      std::make_shared<Trigger::Request>(),
      [this](rclcpp::Client<Trigger>::SharedFuture f) {robot_told_ = robot_told_ || f.get()->success;});
  }

  void say(const std::string & text)
  {
    if (text == said_) {
      return;
    }
    said_ = text;
    std_msgs::msg::String m;
    m.data = text;
    state_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  Limits limits_;
  CommandGuard guard_;
  Input input_;
  bool have_imu_ = false, robot_told_ = false;
  double not_before_ = 0.0;
  std::optional<double> last_step_;
  std::chrono::steady_clock::time_point ask_again_{};
  std::string said_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  rclcpp::Client<Trigger>::SharedPtr robot_stop_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace baekgu_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<baekgu_safety::CommandGuardNode>());
  rclcpp::shutdown();
}
