#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "baekgu_swarm_ros2/brake_aware.hpp"
#include "baekgu_swarm_ros2/controller.hpp"

namespace {
using baekgu_swarm::FreshState;
using baekgu_swarm::State;
using namespace std::chrono_literals;
const std::string kTopicPrefix = "/baekgu_swarm_sim/";

std::int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
bool valid_name(const std::string & name) {
  if (name.empty()) return false;
  for (char c : name) {
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
          (c >= '0' && c <= '9') || c == '_')) return false;
  }
  return true;
}
bool parse_odometry(const nav_msgs::msg::Odometry & msg, const std::string & robot, State & out) {
  if (msg.header.frame_id != "map" || msg.child_frame_id != robot + "/base_link" ||
      msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000U) return false;
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  const auto & v = msg.twist.twist.linear;
  const auto & w = msg.twist.twist.angular;
  for (double n : {p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z}) {
    if (!std::isfinite(n)) return false;
  }
  const double norm = std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z));
  if (!std::isfinite(norm) || norm < 1e-9) return false;
  const double qw = q.w / norm, qx = q.x / norm, qy = q.y / norm, qz = q.z / norm;
  const double yaw = std::atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
  // nav_msgs/Odometry specifies twist in child_frame_id, not map.
  const double c = std::cos(yaw), s = std::sin(yaw);
  out = {p.x, p.y, c * v.x - s * v.y, s * v.x + c * v.y, yaw};
  return baekgu_swarm::finite_state(out);
}

class SwarmNode : public rclcpp::Node {
 public:
  SwarmNode() : Node("swarm_controller") {
    robot_ = declare_parameter<std::string>("robot_name", "baekgu");
    neighbors_ = declare_parameter<std::vector<std::string>>("neighbors", std::vector<std::string>{});
    goal_.x = declare_parameter<double>("goal_x", 1.0);
    goal_.y = declare_parameter<double>("goal_y", 0.0);
    distance_ = declare_parameter<double>("minimum_distance", 0.6);
    alpha_ = declare_parameter<double>("cbf_alpha", 1.0);
    // "brake_aware" knows the guard's acceleration limit; "cbf" is the first version, kept for comparison.
    const auto avoidance = declare_parameter<std::string>("avoidance", "brake_aware");
    if (avoidance != "brake_aware" && avoidance != "cbf") throw std::invalid_argument("avoidance must be brake_aware or cbf");
    use_cbf_ = avoidance == "cbf";
    brake_.minimum_distance = distance_;
    brake_.margin = declare_parameter<double>("distance_margin", brake_.margin);
    brake_.accel = declare_parameter<double>("guard_accel", brake_.accel);
    brake_.dt = declare_parameter<double>("guard_dt", brake_.dt);
    if (!use_cbf_ && !baekgu_swarm::valid_config(brake_)) throw std::invalid_argument("invalid brake_aware parameters");
    if (!valid_name(robot_) || neighbors_.empty()) throw std::invalid_argument("valid robot_name and at least one neighbor required");
    std::unordered_set<std::string> seen{robot_};
    for (const auto & name : neighbors_) {
      if (!valid_name(name) || !seen.insert(name).second) throw std::invalid_argument("invalid or duplicate neighbor");
    }
    if (!std::isfinite(goal_.x) || !std::isfinite(goal_.y) || !std::isfinite(distance_) ||
        distance_ <= 0 || !std::isfinite(alpha_) || alpha_ <= 0) throw std::invalid_argument("invalid controller parameters");
    names_.push_back(robot_);
    names_.insert(names_.end(), neighbors_.begin(), neighbors_.end());
    buffers_.resize(names_.size());
    // The guard is the sole writer of cmd_vel. Stamp the command at its
    // source; a forwarding bridge must never make an old command look new.
    command_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        kTopicPrefix + robot_ + "/cmd_vel_in", rclcpp::QoS(1).best_effort());
    status_pub_ = create_publisher<std_msgs::msg::String>(kTopicPrefix + robot_ + "/swarm_status", 10);
    cut_client_ = create_client<std_srvs::srv::Trigger>(kTopicPrefix + robot_ + "/guard/cut");
    guard_state_sub_ = create_subscription<std_msgs::msg::String>(
        kTopicPrefix + robot_ + "/guard/state", rclcpp::QoS(10).transient_local(),
        [this](const std_msgs::msg::String::SharedPtr msg) {
          // If somebody clears the guard while observations are still stale,
          // the next watchdog tick must request the stop again.
          if (msg->data != "STOP cut") cut_requested_ = false;
        });
    // The guard limits the change of its own last output, not of the measured speed. A walking robot is slower than its
    // command, so planning from the measured speed would never let the command grow.
    guard_output_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        kTopicPrefix + robot_ + "/cmd_vel", rclcpp::QoS(10), [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          guard_output_ = {msg->linear.x, msg->linear.y, msg->angular.z};
          guard_output_ns_ = std::isfinite(msg->linear.x) && std::isfinite(msg->linear.y) ? steady_ns() : -1;
        });
    for (std::size_t i = 0; i < names_.size(); ++i) {
      subscribers_.push_back(create_subscription<nav_msgs::msg::Odometry>(
          kTopicPrefix + names_[i] + "/odom", rclcpp::QoS(10),
          [this, i](const nav_msgs::msg::Odometry::SharedPtr msg) { receive(i, *msg); }));
    }
    // Wall time keeps the watchdog running even if ROS simulation time freezes.
    timer_ = create_wall_timer(10ms, [this] { tick(); });
  }
 private:
  void receive(std::size_t i, const nav_msgs::msg::Odometry & msg) {
    State state;
    if (!parse_odometry(msg, names_[i], state)) { buffers_[i].invalidate(); return; }
    const auto stamp = static_cast<std::int64_t>(msg.header.stamp.sec) * 1000000000LL + msg.header.stamp.nanosec;
    buffers_[i].ingest(state, stamp, get_clock()->now().nanoseconds(), steady_ns());
  }
  void tick() {
    geometry_msgs::msg::TwistStamped cmd;
    std_msgs::msg::String status;
    const auto now = get_clock()->now().nanoseconds();
    const auto wall = steady_ns();
    cmd.header.stamp = rclcpp::Time(now, get_clock()->get_clock_type());
    cmd.header.frame_id = robot_ + "/base_link";
    if (last_ros_ns_ >= 0 && now < last_ros_ns_) clock_fault_ = true;
    last_ros_ns_ = now;
    if (clock_fault_) {
      status.data = "stop_clock_reversed";
      request_guard_cut();
    } else {
      bool all_fresh = true;
      for (const auto & buffer : buffers_) all_fresh = all_fresh && buffer.fresh(now, wall);
      if (!all_fresh) {
        status.data = "stop_missing_stale_or_invalid";
        request_guard_cut();
      } else {
        was_fresh_ = true;
        cut_requested_ = false;
        std::vector<State> states;
        for (std::size_t i = 1; i < buffers_.size(); ++i) states.push_back(buffers_[i].state());
        const auto output = use_cbf_
            ? baekgu_swarm::calculate(buffers_[0].state(), goal_, states, distance_, alpha_)
            : plan(wall, states);
        if (output.result == baekgu_swarm::Result::ok) {
          cmd.twist.linear.x = output.command.vx;
          cmd.twist.linear.y = output.command.vy;
          cmd.twist.angular.z = output.command.wz;
          status.data = "running";
        } else {
          status.data = output.result == baekgu_swarm::Result::infeasible ? "stop_infeasible" : "stop_invalid";
        }
      }
    }
    command_pub_->publish(cmd);
    status_pub_->publish(status);
  }
  baekgu_swarm::ControlOutput plan(std::int64_t wall, const std::vector<State> & others) {
    const State measured = buffers_[0].state(), me = planning_state(measured, wall);
    brake_.speed_ratio = ratio_.update(me.vx, me.vy, measured.vx, measured.vy, 0.01);  // one timer tick
    return baekgu_swarm::calculate_brake_aware(me, goal_, others, brake_);
  }
  State planning_state(State me, std::int64_t wall) const {
    if (guard_output_ns_ < 0 || wall - guard_output_ns_ >= baekgu_swarm::kTimeoutNs) return me;  // nothing heard: measured speed
    const double c = std::cos(me.yaw), s = std::sin(me.yaw);
    me.vx = c * guard_output_.vx - s * guard_output_.vy;
    me.vy = s * guard_output_.vx + c * guard_output_.vy;
    return me;
  }
  void request_guard_cut() {
    // Do not latch at startup before any complete observation. Once the
    // controller has been operational, observation loss asks the existing
    // guard for its hard stop. It can only be cleared by explicit reset.
    if (!was_fresh_ || cut_requested_ || !cut_client_->service_is_ready()) return;
    cut_requested_ = true;
    cut_client_->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>(),
        [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
          try {
            if (!f.get()->success) cut_requested_ = false;
          } catch (const std::exception &) {
            cut_requested_ = false;
          }
        });
  }
  std::string robot_;
  std::vector<std::string> neighbors_, names_;
  std::vector<FreshState> buffers_;
  baekgu_swarm::Goal goal_{};
  double distance_{0.6}, alpha_{1.0};
  bool use_cbf_{false};
  baekgu_swarm::BrakeAwareConfig brake_{};
  baekgu_swarm::SpeedRatio ratio_;
  baekgu_swarm::Command guard_output_{};
  std::int64_t guard_output_ns_{-1};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr guard_output_sub_;
  std::int64_t last_ros_ns_{-1};
  bool clock_fault_{false};
  bool was_fresh_{false}, cut_requested_{false};
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cut_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr guard_state_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> subscribers_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SwarmNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("swarm_controller"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
