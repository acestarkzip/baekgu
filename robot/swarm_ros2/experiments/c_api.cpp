// Plain C functions around the swarm controller and the command guard, so that a simulator with its own Python (Isaac Lab)
// runs the same C++ as the ROS 2 nodes. No ROS: messages, clocks and the 0.3 s timeout of swarm_node.cpp are NOT in here.
//   g++ -std=c++17 -O2 -shared -fPIC ... -o libbaekgu_swarm.so   (command in isaac_lab/swarm/crossing.py)
#include <cmath>
#include <vector>

#include "baekgu_safety/command_guard.hpp"
#include "baekgu_swarm_ros2/brake_aware.hpp"

namespace {
struct Robot { baekgu_safety::CommandGuard guard{baekgu_safety::Limits{}}; baekgu_swarm::SpeedRatio ratio; double vx{0}, vy{0}; };  // last guard output, body frame
}

extern "C" {
void * baekgu_robots_new(int count) { return count > 0 && count <= 100000 ? new std::vector<Robot>(static_cast<std::size_t>(count)) : nullptr; }
void baekgu_robots_delete(void * robots) { delete static_cast<std::vector<Robot> *>(robots); }
void baekgu_robot_reset(void * robots, int i) { static_cast<std::vector<Robot> *>(robots)->at(static_cast<std::size_t>(i)) = Robot{}; }

// One step of one world. states: n x (x, y, yaw, vx, vy), world frame; goals: n x (x, y); tilt: n x (roll, pitch).
// Robot k uses guard first+k. out: n x (vx, vy, wz), body frame. mode 0 = brake-aware, 1 = CBF. now and dt in s.
// Returns the number of robots whose guard has latched a stop.
int baekgu_swarm_step(void * robots, int first, int n, const double * states, const double * goals, const double * tilt,
                      double now, double dt, double margin, int mode, double * out) {
  auto & all = *static_cast<std::vector<Robot> *>(robots);
  std::vector<baekgu_swarm::State> s;
  for (int i = 0; i < n; ++i) s.push_back({states[5 * i], states[5 * i + 1], states[5 * i + 3], states[5 * i + 4], states[5 * i + 2]});
  int stopped = 0;
  for (int i = 0; i < n; ++i) {
    Robot & r = all.at(static_cast<std::size_t>(first + i));
    std::vector<baekgu_swarm::State> others;
    for (int j = 0; j < n; ++j) if (j != i) others.push_back(s[static_cast<std::size_t>(j)]);
    baekgu_swarm::State me = s[static_cast<std::size_t>(i)];
    const baekgu_swarm::Goal goal{goals[2 * i], goals[2 * i + 1]};
    baekgu_swarm::ControlOutput want;
    if (mode == 1) {
      want = baekgu_swarm::calculate(me, goal, others, 0.6 + margin);
    } else {
      baekgu_swarm::BrakeAwareConfig config;
      config.margin = margin;
      config.dt = dt;
      const double c = std::cos(me.yaw), sn = std::sin(me.yaw), vx = me.vx, vy = me.vy;
      me.vx = c * r.vx - sn * r.vy;  // as swarm_node.cpp: plan from what the guard sent, not from the slower body
      me.vy = sn * r.vx + c * r.vy;
      config.speed_ratio = r.ratio.update(me.vx, me.vy, vx, vy, dt);
      want = baekgu_swarm::calculate_brake_aware(me, goal, others, config);
    }
    baekgu_safety::Input in;
    in.now = in.sensor_time = now;
    in.cmd_time = now;
    in.loop_dt = dt;
    in.roll = tilt[2 * i];
    in.pitch = tilt[2 * i + 1];
    in.cmd = {want.command.vx, want.command.vy, want.command.wz};
    const auto sent = r.guard.step(in);
    r.vx = sent.cmd[0];
    r.vy = sent.cmd[1];
    for (int k = 0; k < 3; ++k) out[3 * i + k] = sent.cmd[static_cast<std::size_t>(k)];
    stopped += sent.state == baekgu_safety::State::Stop;
  }
  return stopped;
}
}
