"""Session 5, step 1: identify the passenger from a free fall (NO control running).

ros2 run dashgo_control identify_passenger --ros-args -p use_sim_time:=true
Start the simulation without a controller; the nervous push makes him fall.
The node fits theta(t) ~ A exp(lam t) between 0.5 and 8 deg and prints
  lam           unstable pole of the passenger  [1/s]
  K_ankle       implied ankle stiffness  K = m g h - I lam^2  (damping neglected)
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from dashgo_control.balance import identify_fall_rate


class Identify(Node):
    def __init__(self):
        super().__init__("identify_passenger")
        self.m = self.declare_parameter("mass", 91.0).value
        self.h = self.declare_parameter("com_height", 0.9657).value
        self.I = self.declare_parameter("inertia", 99.66).value
        self.t, self.th = [], []
        self.done = False
        self.create_subscription(JointState, "/joint_states", self.cb, 50)
        self.get_logger().info("Waiting for the passenger to fall...")

    def cb(self, msg):
        if self.done or "passenger_sway_pitch" not in msg.name:
            return
        th = msg.position[msg.name.index("passenger_sway_pitch")]
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if abs(th) > math.radians(0.3):
            self.t.append(t)
            self.th.append(th)
        if abs(th) > math.radians(10.0) and len(self.t) > 10:
            self.done = True
            lam = identify_fall_rate(self.t, self.th)
            mgh = self.m * 9.81 * self.h
            K = mgh - self.I * lam ** 2
            self.get_logger().info(
                f"\n  lam = {lam:.3f} 1/s (doubling time {math.log(2) / lam:.2f} s)"
                f"\n  m g h = {mgh:.0f} N m/rad,  K_ankle = {K:.0f} N m/rad ({K / mgh:.2f} m g h)"
                f"\n  b = m h / I = {self.m * self.h / self.I:.3f}")


def main(args=None):
    rclpy.init(args=args)
    node = Identify()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
