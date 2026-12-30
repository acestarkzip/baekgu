// Kinematic point models only. This node does not connect to real hardware.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <rclcpp/rclcpp.hpp>
#include "baekgu_swarm_ros2/controller.hpp"

namespace {
using namespace std::chrono_literals;
const std::string kTopicPrefix = "/baekgu_swarm_sim/";
bool valid_name(const std::string & name) {
  if (name.empty()) return false;
  for (char c : name) {
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
          (c >= '0' && c <= '9') || c == '_')) return false;
  }
  return true;
}
struct Robot {
  std::string name;
  double x{0}, y{0}, yaw{0};
  geometry_msgs::msg::Twist command{};
  std::chrono::steady_clock::time_point command_at{};
  bool valid_command{false};
  bool odom_enabled{true};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscriber;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr odom_service;
};
class SimpleSim : public rclcpp::Node {
 public:
  SimpleSim() : Node("simple_swarm_sim") {
    const auto names = declare_parameter<std::vector<std::string>>(
        "robots", {"baekgu", "hwanggu", "heukgu"});
    const auto xs = declare_parameter<std::vector<double>>("initial_x", {-1.0, -1.0, -1.0});
    const auto ys = declare_parameter<std::vector<double>>("initial_y", {-0.9, 0.0, 0.9});
    if (names.empty() || names.size() != xs.size() || names.size() != ys.size())
      throw std::invalid_argument("robots, initial_x and initial_y must have equal nonzero length");
    std::unordered_set<std::string> seen;
    robots_.resize(names.size());
    for (std::size_t i = 0; i < names.size(); ++i) {
      if (!valid_name(names[i]) || !seen.insert(names[i]).second || !std::isfinite(xs[i]) || !std::isfinite(ys[i]))
        throw std::invalid_argument("invalid robot name or initial position");
      auto & robot = robots_[i];
      robot.name = names[i]; robot.x = xs[i]; robot.y = ys[i];
      robot.publisher = create_publisher<nav_msgs::msg::Odometry>(kTopicPrefix + robot.name + "/odom", 10);
      // Synthetic, planar orientation for integration testing only.
      robot.imu_publisher = create_publisher<sensor_msgs::msg::Imu>(
          kTopicPrefix + robot.name + "/imu/data", rclcpp::SensorDataQoS());
      // Fault injection in this point simulator only; IMU publication
      // continues so the guard and neighbour-data watchdog are distinguishable.
      robot.odom_service = create_service<std_srvs::srv::SetBool>(
          kTopicPrefix + robot.name + "/test/odom_enabled",
          [this, i](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                    std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
            robots_[i].odom_enabled = req->data;
            res->success = true;
            res->message = req->data ? "simulated odometry enabled" : "simulated odometry withheld";
          });
      robot.subscriber = create_subscription<geometry_msgs::msg::Twist>(
          kTopicPrefix + robot.name + "/cmd_vel", rclcpp::QoS(10),
          [this, i](const geometry_msgs::msg::Twist::SharedPtr msg) {
            auto & r = robots_[i];
            const bool valid = std::isfinite(msg->linear.x) && std::isfinite(msg->linear.y) &&
                               std::isfinite(msg->linear.z) && std::isfinite(msg->angular.x) &&
                               std::isfinite(msg->angular.y) && std::isfinite(msg->angular.z);
            if (!valid) { r.valid_command = false; return; }
            r.command = *msg;
            r.command.linear.x = std::clamp(r.command.linear.x, baekgu_swarm::kMinVx, baekgu_swarm::kMaxVx);
            r.command.linear.y = std::clamp(r.command.linear.y, baekgu_swarm::kMinVy, baekgu_swarm::kMaxVy);
            r.command.angular.z = std::clamp(r.command.angular.z, baekgu_swarm::kMinWz, baekgu_swarm::kMaxWz);
            r.command_at = std::chrono::steady_clock::now();
            r.valid_command = true;
          });
    }
    last_ = std::chrono::steady_clock::now();
    timer_ = create_wall_timer(20ms, [this] { tick(); });
  }
 private:
  void tick() {
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::clamp(std::chrono::duration<double>(now - last_).count(), 0.0, 0.1);
    last_ = now;
    const auto stamp = get_clock()->now();
    for (auto & r : robots_) {
      const auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(now - r.command_at).count();
      const bool fresh = r.valid_command && age >= 0 && age < baekgu_swarm::kTimeoutNs;
      const double vx = fresh ? r.command.linear.x : 0.0;
      const double vy = fresh ? r.command.linear.y : 0.0;
      const double wz = fresh ? r.command.angular.z : 0.0;
      const double c = std::cos(r.yaw), s = std::sin(r.yaw);
      r.x += dt * (c * vx - s * vy);
      r.y += dt * (s * vx + c * vy);
      r.yaw = std::remainder(r.yaw + dt * wz, 2 * 3.14159265358979323846);
      nav_msgs::msg::Odometry odom;
      odom.header.stamp = stamp;
      odom.header.frame_id = "map";
      odom.child_frame_id = r.name + "/base_link";
      odom.pose.pose.position.x = r.x;
      odom.pose.pose.position.y = r.y;
      odom.pose.pose.orientation.z = std::sin(r.yaw / 2);
      odom.pose.pose.orientation.w = std::cos(r.yaw / 2);
      odom.twist.twist.linear.x = vx;
      odom.twist.twist.linear.y = vy;
      odom.twist.twist.angular.z = wz;
      if (r.odom_enabled) r.publisher->publish(odom);
      sensor_msgs::msg::Imu imu;
      imu.header.stamp = stamp;
      imu.header.frame_id = r.name + "/base_link";
      imu.orientation.z = odom.pose.pose.orientation.z;
      imu.orientation.w = odom.pose.pose.orientation.w;
      r.imu_publisher->publish(imu);
    }
  }
  std::vector<Robot> robots_;
  std::chrono::steady_clock::time_point last_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SimpleSim>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("simple_swarm_sim"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
