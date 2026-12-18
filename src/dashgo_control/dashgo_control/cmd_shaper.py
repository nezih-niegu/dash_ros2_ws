"""Session 3: discretised command shaping between the teleop and the robot.

teleop_twist_keyboard  --/cmd_vel_raw-->  cmd_shaper  --/cmd_vel-->  robot

The keyboard produces steps (0 -> 0.5 m/s instantly). This node samples the
latest key command every 'sample_time' seconds (zero-order hold) and passes
it through a discretised first-order filter  tau*y' + y = u  or a slew-rate
limiter, so the wheels receive a smooth, physically feasible reference.

Parameters:
  sample_time  [s]   controller period Ts                         (0.02)
  method             none | euler | backward | tustin | zoh | slew (zoh)
  tau          [s]   filter time constant                         (0.3)
  max_lin_acc  [m/s^2], max_ang_acc [rad/s^2]  for method = slew
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from dashgo_control.discretisation import FirstOrderLag, RateLimiter


class CmdShaper(Node):
    def __init__(self):
        super().__init__("cmd_shaper")
        p = self.declare_parameter
        self.dt = p("sample_time", 0.02).value
        self.method = p("method", "zoh").value
        tau = p("tau", 0.3).value
        if self.method == "slew":
            self.fv = RateLimiter(p("max_lin_acc", 0.8).value)
            self.fw = RateLimiter(p("max_ang_acc", 2.5).value)
        elif self.method != "none":
            self.fv = FirstOrderLag(tau, self.dt, self.method)
            self.fw = FirstOrderLag(tau, self.dt, self.method)
        self.u = Twist()
        self.create_subscription(Twist, "cmd_vel_raw", self.on_raw, 10)
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(f"cmd_shaper: method={self.method} Ts={self.dt}s tau={tau}s")

    def on_raw(self, msg):
        self.u = msg  # zero-order hold: keep the last key until a new one arrives

    def on_timer(self):
        out = Twist()
        if self.method == "none":
            out = self.u
        elif self.method == "slew":
            out.linear.x = self.fv.step(self.u.linear.x, self.dt)
            out.angular.z = self.fw.step(self.u.angular.z, self.dt)
        else:
            out.linear.x = self.fv.step(self.u.linear.x)
            out.angular.z = self.fw.step(self.u.angular.z)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdShaper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
