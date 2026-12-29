// stdin: one step per line, "reset" or 12 numbers (see test_same_as_python.py). stdout: state reason vx vy wz.
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "baekgu_safety/command_guard.hpp"

int main()
{
  using namespace baekgu_safety;
  CommandGuard guard;
  std::string line, word;
  while (std::getline(std::cin, line)) {
    if (line == "reset") {
      guard.reset();
      continue;
    }
    std::istringstream words(line);
    std::vector<double> v;
    while (words >> word) {
      v.push_back(std::strtod(word.c_str(), nullptr));   // reads nan and inf, which operator>> does not
    }
    if (v.size() != 12) {
      return 2;
    }
    Input in;
    in.now = v[0]; in.sensor_time = v[1]; in.roll = v[2]; in.pitch = v[3];
    in.cmd = {v[4], v[5], v[6]};
    if (v[7] != -999) {in.cmd_time = v[7];}
    in.stop = v[8] != 0; in.cut = v[9] != 0;
    if (v[10] != -999) {in.loop_dt = v[10];}
    in.slow = v[11];
    const Output out = guard.step(in);
    std::printf("%s %s %.17g %.17g %.17g\n", name(out.state), name(out.reason), out.cmd[0], out.cmd[1], out.cmd[2]);
  }
}
