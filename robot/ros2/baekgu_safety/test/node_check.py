"""The real command_guard_node over ROS 2 with a fake IMU: python3 node_check.py   (after colcon build and source)

No simulator and no robot. Two guards run in two namespaces, so crossed names would show."""
import math
import os
import signal
import subprocess
import time
import unittest

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger

ROBOTS = "baekgu", "hwanggu"


class T(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.n = rclpy.create_node("node_check")
        self.p = subprocess.Popen(["ros2", "launch", "baekgu_safety", "guards.launch.py", "robots:=" + ",".join(ROBOTS)],
                                  start_new_session=True)
        self.out, self.state, self.told = dict.fromkeys(ROBOTS), dict.fromkeys(ROBOTS), dict.fromkeys(ROBOTS, 0)
        self.cmd, self.age, self.roll = dict.fromkeys(ROBOTS), dict.fromkeys(ROBOTS, 0.0), dict.fromkeys(ROBOTS, 0.0)
        self.pub, self.imu, self.keep = {}, {}, []
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for r in ROBOTS:
            self.pub[r] = self.n.create_publisher(TwistStamped, f"/{r}/cmd_vel_in", 1)
            self.imu[r] = self.n.create_publisher(Imu, f"/{r}/imu/data", qos_profile_sensor_data)
            self.keep += [self.n.create_subscription(Twist, f"/{r}/cmd_vel", lambda m, r=r: self.out.update({r: m.linear.x}), 1),
                          self.n.create_subscription(String, f"/{r}/guard/state", lambda m, r=r: self.state.update({r: m.data}), latched),
                          self.n.create_service(Trigger, f"/{r}/stop", lambda _, a, r=r: self.on_stop(r, a))]
        self.n.create_timer(0.01, self.tick)
        self.until(lambda: all(s == "WAIT no_imu" for s in self.state.values()), 20)
        self.send_imu = True
        self.until(lambda: all(s == "STAND link_lost" for s in self.state.values()), 5)

    send_imu = False

    def tearDown(self):
        os.killpg(self.p.pid, signal.SIGINT)               # the launch file and both guards
        self.p.wait(10)
        self.n.destroy_node()
        rclpy.shutdown()

    def on_stop(self, r, answer):
        self.told[r] += 1
        answer.success = True
        return answer

    def tick(self):
        t = self.n.get_clock().now()
        for r in ROBOTS:
            if self.send_imu:
                m = Imu()
                m.header.stamp = t.to_msg()
                m.orientation.x, m.orientation.w = math.sin(self.roll[r] / 2), math.cos(self.roll[r] / 2)
                self.imu[r].publish(m)
            if self.cmd[r] is not None:
                c = TwistStamped()
                c.header.stamp = (t - rclpy.duration.Duration(seconds=self.age[r])).to_msg()
                c.twist.linear.x = self.cmd[r]
                self.pub[r].publish(c)

    def until(self, ok, seconds):
        end = time.monotonic() + seconds
        while not ok():
            self.assertLess(time.monotonic(), end, f"timeout: {self.state} {self.out}")
            rclpy.spin_once(self.n, timeout_sec=0.05)

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.n, timeout_sec=0.01)

    def call(self, r, name):
        c = self.n.create_client(Trigger, f"/{r}/guard/{name}")
        self.assertTrue(c.wait_for_service(5))
        f = c.call_async(Trigger.Request())
        self.until(f.done, 5)

    def test_limits_loss_and_independence(self):
        self.cmd["baekgu"] = 5.0
        self.until(lambda: self.out["baekgu"] == 0.1, 3)                       # clamped to the crawl limit
        self.assertEqual((self.out["hwanggu"], self.state["hwanggu"]), (0.0, "STAND link_lost"))
        self.cmd["baekgu"] = None                                              # link gone
        t = time.monotonic()
        self.until(lambda: self.out["baekgu"] == 0.0, 2)
        print(f"zero {time.monotonic() - t:.2f} s after the last command")
        self.assertEqual(self.state["baekgu"], "STAND link_lost")
        self.cmd["baekgu"], self.age["baekgu"] = 0.1, 0.5                      # commands arrive, but all are 0.5 s old
        self.spin(1)
        self.assertEqual((self.out["baekgu"], self.state["baekgu"]), (0.0, "STAND link_lost"))
        self.age["baekgu"] = 0.0
        self.until(lambda: self.state["baekgu"] == "RUN none", 1)

    def test_stop_one_robot_and_reset(self):
        self.cmd = dict.fromkeys(ROBOTS, 0.1)
        self.until(lambda: all(v == 0.1 for v in self.out.values()), 3)
        self.call("baekgu", "stop")
        self.until(lambda: self.state["baekgu"] == "STOP stop_button", 5)
        self.spin(0.5)
        self.assertEqual(self.out, {"baekgu": 0.0, "hwanggu": 0.1})            # commands go on, only one robot listens
        self.assertEqual(self.told, {"baekgu": 1, "hwanggu": 0})
        self.cmd["baekgu"] = None
        self.spin(0.2)
        self.call("baekgu", "reset")
        self.spin(0.5)
        self.assertEqual((self.out["baekgu"], self.state["baekgu"]), (0.0, "STAND link_lost"))   # no old command moves it
        self.cmd["baekgu"] = 0.1
        self.until(lambda: self.out["baekgu"] == 0.1, 3)

    def test_tilt_and_lost_imu(self):
        self.cmd = dict.fromkeys(ROBOTS, 0.1)
        self.until(lambda: all(v == 0.1 for v in self.out.values()), 3)
        self.roll["baekgu"] = 0.7
        self.until(lambda: self.state["baekgu"] == "STOP tilt" and self.out["baekgu"] == 0.0, 1)
        self.assertEqual(self.state["hwanggu"], "RUN none")
        self.send_imu = False
        self.until(lambda: self.state["hwanggu"] == "STOP stale_sensor", 1)


if __name__ == "__main__":
    unittest.main()
