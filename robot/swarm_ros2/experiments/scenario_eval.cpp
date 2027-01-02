// Planar benchmark over several layouts, with late and lost neighbour states. Command guard included.
// Numerical disk model: NOT ROS, MuJoCo, Isaac or hardware.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "baekgu_safety/command_guard.hpp"
#include "baekgu_swarm_ros2/brake_aware.hpp"
#ifdef BAEKGU_WITH_RVO2
#include <RVO.h>  // https://github.com/snape/RVO2, Apache-2.0; not part of this repository
#endif

namespace {
using baekgu_swarm::Goal;
using baekgu_swarm::State;
constexpr double kDt = 0.02, kMinimum = 0.6, kTolerance = 0.12, kPi = 3.14159265358979323846;

struct Layout { std::vector<State> start; std::vector<Goal> goal; double limit_s; };

Layout make(const std::string & name, unsigned seed) {
  std::mt19937 gen(seed);
  std::uniform_real_distribution<double> jitter(-0.04, 0.04), wide(-2.2, 2.2);
  Layout out;
  auto add = [&](double x, double y, double gx, double gy) {
    out.start.push_back({x + jitter(gen), y + jitter(gen), 0, 0, 0});
    out.goal.push_back({gx, gy});
  };
  out.limit_s = 60;
  if (name == "crossing3") {  // the layout and random draws of crossing_eval.cpp
    out.limit_s = 30;
    const double a = jitter(gen), b = jitter(gen), c = jitter(gen);
    out.start = {{-1.4, -0.15 + a, 0, 0, 0}, {b, -1.4, 0, 0, 0}, {1.4, 0.15 + c, 0, 0, 0}};
    out.goal = {{1.4, -0.15}, {0.0, 1.4}, {-1.4, 0.15}};
  } else if (name == "headon2") {
    add(-1.4, 0, 1.4, 0); add(1.4, 0, -1.4, 0);
  } else if (name == "wrongside3") {  // crossing3 mirrored: passing on the right costs a detour
    add(-1.4, 0.15, 1.4, 0.15); add(0, 1.4, 0, -1.4); add(1.4, -0.15, -1.4, -0.15);
  } else if (name == "fourway4") {
    add(-1.4, 0, 1.4, 0); add(1.4, 0, -1.4, 0); add(0, -1.4, 0, 1.4); add(0, 1.4, 0, -1.4);
  } else if (name == "circle6") {
    for (int k = 0; k < 6; ++k) {
      const double a = k * kPi / 3, x = 1.8 * std::cos(a), y = 1.8 * std::sin(a);
      add(x, y, -x, -y);
    }
  } else if (name == "random5" || name == "random10") {
    const std::size_t n = name == "random5" ? 5 : 10;
    const double scale = n == 5 ? 1.0 : 1.4;
    auto place = [&](auto & list, auto to_item) {
      for (int tries = 0; list.size() < n; ++tries) {
        if (tries > 100000) throw std::runtime_error("no room for the robots");
        const double x = scale * wide(gen), y = scale * wide(gen);
        if (std::all_of(list.begin(), list.end(), [&](const auto & o) { return std::hypot(o.x - x, o.y - y) > 0.9; }))
          list.push_back(to_item(x, y));
      }
    };
    place(out.start, [](double x, double y) { return State{x, y, 0, 0, 0}; });
    place(out.goal, [](double x, double y) { return Goal{x, y}; });
  } else {
    throw std::invalid_argument("unknown layout " + name);
  }
  return out;
}

// ORCA (reciprocal velocity obstacles) by its authors' library. Like the other modes, every robot works alone with what
// it last heard, and the guard limits the result. ORCA has no acceleration limit and no rule for the side to pass on;
// `bias` turns the wanted velocity right, which its authors also suggest against symmetric deadlocks.
struct OrcaConfig { double time_horizon{12.0}, bias{0.6}, max_speed{0.3}, speed_ratio{1.0}; };

baekgu_swarm::ControlOutput calculate_orca(const State & self, const Goal & goal, const std::vector<State> & others,
                                           double distance, const OrcaConfig & cfg) {
#ifdef BAEKGU_WITH_RVO2
  using baekgu_swarm::kMaxVx; using baekgu_swarm::kMaxVy; using baekgu_swarm::kMinVx; using baekgu_swarm::kMinVy;
  RVO::RVOSimulator sim;
  const double k = cfg.speed_ratio;  // ORCA plans with the speed the body reaches; the guard gets the command for it
  const auto f = [](double v) { return static_cast<float>(v); };
  sim.setTimeStep(f(kDt));
  sim.setAgentDefaults(20.0F, 20, f(cfg.time_horizon), f(cfg.time_horizon), f(distance / 2), f(cfg.max_speed * cfg.speed_ratio));
  sim.addAgent(RVO::Vector2(f(self.x), f(self.y)));
  sim.setAgentVelocity(0, RVO::Vector2(f(k * self.vx), f(k * self.vy)));
  for (const auto & o : others) {
    const auto id = sim.addAgent(RVO::Vector2(f(o.x), f(o.y)));
    sim.setAgentVelocity(id, RVO::Vector2(f(o.vx), f(o.vy)));
    sim.setAgentPrefVelocity(id, RVO::Vector2(f(o.vx), f(o.vy)));
  }
  const double px = std::clamp(0.6 * (goal.x - self.x), kMinVx, kMaxVx), py = std::clamp(0.6 * (goal.y - self.y), kMinVy, kMaxVy);
  sim.setAgentPrefVelocity(0, RVO::Vector2(f(k * (px + cfg.bias * py)), f(k * (py - cfg.bias * px))));
  sim.doStep();
  const RVO::Vector2 v = sim.getAgentVelocity(0);
  return {{std::clamp<double>(v.x() / k, kMinVx, kMaxVx), std::clamp<double>(v.y() / k, kMinVy, kMaxVy), 0}, baekgu_swarm::Result::ok};
#else
  (void)self; (void)goal; (void)others; (void)distance; (void)cfg;
  throw std::invalid_argument("built without RVO2: see experiments/swarm-control/orca_comparison_20270102.md");
#endif
}

struct Tuning { baekgu_swarm::BrakeAwareConfig brake; OrcaConfig orca; bool measure_ratio{true}; double speed_noise{0}; };

// NAME=VALUE arguments after the seeds. Without them every mode runs with its defaults.
Tuning read_tuning(const std::vector<std::string> & items) {
  Tuning t;
  for (const auto & item : items) {
    const auto cut = item.find('=');
    const std::string key = item.substr(0, cut);
    const double value = std::stod(item.substr(cut + 1));
    if (!std::isfinite(value) || value < 0 || value > 100) throw std::invalid_argument("bad value: " + item);
    if (key == "horizon") t.brake.horizon_s = value;
    else if (key == "side") t.brake.side_weight = value;
    else if (key == "conflict") t.brake.conflict_weight = value;
    else if (key == "extra") t.brake.plan_extra = value;
    else if (key == "wait") t.brake.wait_weight = value;
    else if (key == "ratio") t.measure_ratio = value > 0;
    else if (key == "speed_noise") t.speed_noise = value;  // m/s, on every told velocity
    else if (key == "orca_horizon") t.orca.time_horizon = value;
    else if (key == "orca_bias") t.orca.bias = value;
    else if (key == "orca_speed") t.orca.max_speed = value;
    else throw std::invalid_argument("unknown setting " + key);
  }
  return t;
}

struct Row { bool arrived{false}, overlap{false}; double time{0}, nearest{1e9}, changed{0}, us{0}; };

Row run(const Layout & layout, const std::string & mode, double margin, int late_steps, double loss, double follow, double noise, unsigned seed, const Tuning & tuning, std::ostream * trace) {
  const std::size_t n = layout.start.size();
  std::mt19937 gen(seed + 7919u);
  std::uniform_real_distribution<double> chance(0, 1);
  std::normal_distribution<double> error(0, 1);
  auto state = layout.start;
  std::vector<baekgu_safety::CommandGuard> guards(n);
  std::vector<baekgu_swarm::Command> last(n);  // what the guard sent; the body only does `follow` times that
  std::deque<std::vector<State>> history;
  std::vector<std::vector<State>> known(n, state);  // what robot i last heard about j
  baekgu_swarm::BrakeAwareConfig config = tuning.brake;
  OrcaConfig orca = tuning.orca;
  config.minimum_distance = kMinimum;
  config.margin = margin;
  std::vector<baekgu_swarm::SpeedRatio> ratio(n);
  Row row;
  std::chrono::nanoseconds spent{};
  const int steps = static_cast<int>(layout.limit_s / std::min(1.0, follow) / kDt);  // slower bodies get more time
  int k = 0;
  for (; k < steps; ++k) {
    auto told = state;
    if (noise > 0) for (auto & s : told) { s.x += noise * error(gen); s.y += noise * error(gen); }
    if (tuning.speed_noise > 0) for (auto & s : told) { s.vx += tuning.speed_noise * error(gen); s.vy += tuning.speed_noise * error(gen); }
    history.push_back(told);
    if (history.size() > static_cast<std::size_t>(late_steps) + 1) history.pop_front();
    for (std::size_t i = 0; i < n; ++i) for (std::size_t j = 0; j < n; ++j)
      if (i != j && (loss <= 0 || chance(gen) >= loss)) known[i][j] = history.front()[j];
    auto next = state;
    const auto begin = std::chrono::steady_clock::now();
    for (std::size_t i = 0; i < n; ++i) {
      std::vector<State> others;
      for (std::size_t j = 0; j < n; ++j) if (i != j) others.push_back(known[i][j]);
      State me = told[i];
      if (tuning.measure_ratio && mode != "cbf") config.speed_ratio = orca.speed_ratio = ratio[i].update(last[i].vx, last[i].vy, me.vx, me.vy, kDt);
      if (mode != "cbf") { me.vx = last[i].vx; me.vy = last[i].vy; }  // as swarm_node.cpp
      const auto out = mode == "brake" ? baekgu_swarm::calculate_brake_aware(me, layout.goal[i], others, config)
                     : mode == "orca"  ? calculate_orca(me, layout.goal[i], others, kMinimum + margin, orca)
                                       : baekgu_swarm::calculate(me, layout.goal[i], others, kMinimum + margin);
      baekgu_safety::Input in;
      in.now = in.sensor_time = k * kDt;
      in.cmd_time = in.now;
      in.loop_dt = kDt;
      in.cmd = {out.command.vx, out.command.vy, out.command.wz};
      const auto after = guards[i].step(in);
      row.changed = std::max(row.changed, std::hypot(after.cmd[0] - in.cmd[0], after.cmd[1] - in.cmd[1]));
      last[i] = {after.cmd[0], after.cmd[1], 0};
      next[i].vx = follow * after.cmd[0];  // yaw stays 0, so body and world axes agree
      next[i].vy = follow * after.cmd[1];
      next[i].x += kDt * next[i].vx;
      next[i].y += kDt * next[i].vy;
    }
    spent += std::chrono::steady_clock::now() - begin;
    state = next;
    if (trace) for (std::size_t i = 0; i < n; ++i)
      *trace << (k + 1) * kDt << ',' << i << ',' << state[i].x << ',' << state[i].y << ',' << layout.goal[i].x << ',' << layout.goal[i].y << '\n';
    bool there = true;
    for (std::size_t i = 0; i < n; ++i) {
      there = there && std::hypot(state[i].x - layout.goal[i].x, state[i].y - layout.goal[i].y) <= kTolerance;
      for (std::size_t j = i + 1; j < n; ++j)
        row.nearest = std::min(row.nearest, std::hypot(state[i].x - state[j].x, state[i].y - state[j].y));
    }
    if (there) { row.arrived = true; ++k; break; }
  }
  row.overlap = row.nearest < kMinimum;
  row.time = k * kDt;
  row.us = std::chrono::duration<double, std::micro>(spent).count() / (static_cast<double>(k) * static_cast<double>(n));
  return row;
}
}  // namespace

int main(int argc, char ** argv) {
  try {
    std::vector<std::string> settings;
    while (argc > 10 && std::string(argv[argc - 1]).find('=') != std::string::npos) settings.emplace_back(argv[--argc]);
    if (argc != 10 && argc != 11) throw std::invalid_argument("usage: scenario_eval LAYOUT MODE(cbf|brake|orca) MARGIN_M LATE_STEPS LOSS FOLLOW NOISE_M FIRST_SEED TRIALS [TRACE_CSV of the first trial] [NAME=VALUE ...]");
    const Tuning tuning = read_tuning(settings);
    const std::string layout = argv[1], mode = argv[2];
    const double margin = std::stod(argv[3]), loss = std::stod(argv[5]);
    const int late = std::stoi(argv[4]), trials = std::stoi(argv[9]);
    const double follow = std::stod(argv[6]), noise = std::stod(argv[7]);
    const long seed = std::stol(argv[8]);
    if ((mode != "cbf" && mode != "brake" && mode != "orca") || !(margin >= 0 && margin < 1) || !(loss >= 0 && loss < 1) || late < 0 || late > 100 || !(follow > 0 && follow <= 1.5) || !(noise >= 0 && noise < 0.5) ||
        trials < 1 || trials > 100000 || seed < 0 || seed > 1000000000L) throw std::invalid_argument("a value is out of range");
    std::ofstream trace;
    if (argc == 11) {
      trace.open(argv[10]);
      if (!trace) throw std::runtime_error("cannot write the trace file");
      trace << "time_s,robot,x_m,y_m,goal_x_m,goal_y_m\n";
    }
    std::cout << "layout,mode,margin_m,late_ms,loss,follow,noise_m,seed,arrived,overlap,success,time_s,min_center_distance_m,max_guard_change_mps,compute_us\n"
              << std::fixed;
    for (int t = 0; t < trials; ++t) {
      const unsigned id = static_cast<unsigned>(seed + t);
      const Row r = run(make(layout, id), mode, margin, late, loss, follow, noise, id, tuning, trace.is_open() && t == 0 ? &trace : nullptr);
      std::cout << layout << ',' << mode << ',' << std::setprecision(3) << margin << ',' << late * 20 << ',' << loss << ',' << follow << ',' << noise << ',' << id << ','
                << r.arrived << ',' << r.overlap << ',' << (r.arrived && !r.overlap) << ',' << std::setprecision(2) << r.time << ','
                << std::setprecision(6) << r.nearest << ',' << r.changed << ',' << std::setprecision(2) << r.us << '\n';
    }
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
