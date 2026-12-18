"""Session 4: Lyapunov-based go-to-pose controller with on-line stability check.

ros2 run dashgo_control lyapunov_controller --ros-args -p mode:=pose \\
     -p goal_x:=2.0 -p goal_y:=1.0 -p goal_theta:=1.57

mode:  point  V = 1/2 rho^2 + 1/2 alpha^2
       pose   V = 1/2 rho^2 + 1/2 (alpha^2 + h beta^2)
       naive  same V, but a controller WITHOUT a guarantee (for comparison)

Publishes (std_msgs/Float64, easy to plot with rqt_plot / PlotJuggler):
  /lyapunov/V              V(x_k)
  /lyapunov/V_dot          predicted dV/dt from the analysis (pose/point modes)
  /lyapunov/V_dot_measured (V_k - V_{k-1}) / Ts  from the real data
  /lyapunov/violations     count of samples where V increased (should stay 0)
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64, Int32

from dashgo_control.control_laws import (lyapunov_point, lyapunov_pose, naive_point,
                                         wrap_angle)
from dashgo_control.node_base import ControllerNode, quaternion_to_yaw


class LyapunovController(ControllerNode):
    def __init__(self):
        super().__init__("lyapunov_controller")
        p = self.declare_parameter
        self.mode = p("mode", "pose").value
        self.k1 = p("k_rho", 0.4).value
        self.k2 = p("k_alpha", 1.5).value
        self.h = p("h_beta", 1.0).value
        self.pos_tol = p("position_tolerance", 0.02).value
        self.ang_tol = p("heading_tolerance", 0.03).value
        self.goal = (p("goal_x", 2.0).value, p("goal_y", 1.0).value,
                     p("goal_theta", 0.0).value)
        self.V_prev = None
        self.violations = 0
        self.done = False
        self.pubs = {n: self.create_publisher(Float64, f"lyapunov/{n}", 10)
                     for n in ("V", "V_dot", "V_dot_measured")}
        self.viol_pub = self.create_publisher(Int32, "lyapunov/violations", 10)
        self.create_subscription(PoseStamped, "goal_pose", self.on_goal, 10)
        self.get_logger().info(f"Lyapunov controller mode={self.mode} goal={self.goal}")

    def on_goal(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y,
                     quaternion_to_yaw(msg.pose.orientation))
        self.V_prev, self.violations, self.done = None, 0, False
        self.get_logger().info(f"New goal {self.goal}")

    def _pub(self, name, value):
        m = Float64()
        m.data = float(value)
        self.pubs[name].publish(m)

    def control_step(self):
        if self.done:
            self.stop()
            return
        if self.mode == "pose":
            v, w, V, Vdot, rho, alpha, _ = lyapunov_pose(
                self.pose, self.goal, self.k1, self.k2, self.h, self.v_max, self.w_max)
        elif self.mode == "point":
            v, w, V, Vdot, rho, alpha = lyapunov_point(
                self.pose, self.goal, self.k1, self.k2, self.v_max, self.w_max)
        else:
            v, w, V = naive_point(self.pose, self.goal, self.k1, self.k2, self.v_max, self.w_max)
            Vdot = float("nan")
            rho = math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1])

        Ts = 1.0 / self.rate
        if self.V_prev is not None:
            dV = (V - self.V_prev) / Ts
            self._pub("V_dot_measured", dV)
            if V > self.V_prev + 1e-6:
                self.violations += 1
        self.V_prev = V
        self._pub("V", V)
        self._pub("V_dot", Vdot)
        msg = Int32()
        msg.data = self.violations
        self.viol_pub.publish(msg)

        heading_ok = (self.mode != "pose" or
                      abs(wrap_angle(self.pose[2] - self.goal[2])) < self.ang_tol)
        if rho < self.pos_tol and heading_ok:
            self.done = True
            self.get_logger().info(
                f"Goal reached. V={V:.2e}, samples with V increasing: {self.violations}")
            self.stop()
            return
        self.send(v, w)


def main(args=None):
    rclpy.init(args=args)
    node = LyapunovController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
