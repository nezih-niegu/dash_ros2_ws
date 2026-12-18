"""Session 5 CHALLENGE: balance the nervous 91 kg passenger with the Dashgo.

The passenger stands on the robot in a T-pose. He got scared, he pushes and
fidgets, and his own ankles are too weak to keep him upright: alone he falls
in about one second. The ONLY thing that can keep him up is the robot moving
under him (like a cart-pole / a self-balancing transporter).

YOUR CONTROLLER is the method `balance_law` (inner loop):
    du = balance_law(e_s, e_v, theta, theta_dot)
    v_cmd = v_ref + du      -> TwistStamped -> /diff_drive_controller/cmd_vel
  e_s       = along-track position error to the moving reference [m]
  e_v       = v - v_ref [m/s]
  theta     = passenger lean (passenger_sway_pitch, + = leaning forward) [rad]
  theta_dot = lean rate [rad/s]
The default is a state feedback du = -K z with K from the parameter file
(all zeros = no balance = the passenger falls). With 5 gains the first one
multiplies the integral of e_s (LQI, anti-windup clamp `i_max`). Identify the passenger,
design K (Session 3: ZOH, Session 4: Lyapunov / LQR), or write your own law.

The rest (catch phase, turning, trapezoidal delivery profile, scoring) is in
challenge_logic.py and is the same for everybody.

Publishes /balance/state  std_msgs/Float64MultiArray [(int e_s), e_s, e_v, theta, theta_dot, v_cmd, V]
"""
import csv
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from dashgo_control.challenge_logic import PassengerChallenge
from dashgo_control.node_base import quaternion_to_yaw


class PassengerChallengeNode(Node):
    def __init__(self):
        super().__init__("passenger_challenge")
        p = self.declare_parameter
        self.K = np.array(p("K", [0.0, 0.0, 0.0, 0.0]).value, dtype=float)
        P = list(p("lyapunov_P", [0.0]).value)
        n = int(round(math.sqrt(len(P))))
        self.P = np.array(P).reshape(n, n) if n * n == len(P) and n >= 4 else None
        self.e_max = p("e_max", 0.35).value
        self.i_max = p("i_max", 0.3).value
        self.Ts = 1.0 / p("control_rate", 100.0).value
        self.e_int = 0.0
        self.v_cmd_max = p("v_cmd_max", 0.7).value
        rate = 1.0 / self.Ts
        tg = list(p("targets", [2.0, 0.0, 2.0, 1.5]).value)
        self.log_dir = os.path.expanduser(p("log_dir", "~/dashgo_runs").value)
        self.logic = PassengerChallenge(
            [(tg[i], tg[i + 1]) for i in range(0, len(tg) - 1, 2)], self.balance_law,
            catch_time=p("catch_time", 10.0).value, dwell=p("dwell_time", 5.0).value,
            v_ref_max=p("v_ref_max", 0.35).value, a_ref_max=p("a_ref_max", 0.15).value,
            pos_tol=p("position_tolerance", 0.15).value,
            sway_limit=math.radians(p("sway_limit_deg", 8.0).value),
            fall_angle=math.radians(p("fall_angle_deg", 12.0).value),
            time_limit=p("time_limit", 120.0).value)
        self.pose = None
        self.v = 0.0
        self.theta = self.theta_dot = None
        self.reported = False
        self.n_res = 0
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, "cmd_vel", 10)
        self.state_pub = self.create_publisher(Float64MultiArray, "balance/state", 10)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(f"Passenger challenge, K={self.K.tolist()}")
        if not self.K.any():
            self.get_logger().warn("K is all zeros: nobody is balancing the passenger!")

    # ------------------------------------------------------------------ #
    def balance_law(self, e_s, e_v, theta, theta_dot):
        """TODO(student): this is the inner balance loop. Returns du [m/s]."""
        e = max(-self.e_max, min(self.e_max, e_s))   # reference governor
        z = np.array([e, e_v, theta, theta_dot])
        if len(self.K) == 5:                          # LQI: integral of e_s
            if self.logic.phase != "TURN":
                self.e_int = max(-self.i_max, min(self.i_max, self.e_int + e * self.Ts))
            z = np.concatenate([[self.e_int], z])
        du = -float(self.K @ z)
        self._z = z
        return du
    # ------------------------------------------------------------------ #

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, quaternion_to_yaw(p.orientation))
        self.v = msg.twist.twist.linear.x

    def on_joints(self, msg):
        if "passenger_sway_pitch" in msg.name:
            i = msg.name.index("passenger_sway_pitch")
            self.theta = msg.position[i]
            self.theta_dot = msg.velocity[i] if len(msg.velocity) > i else 0.0

    def on_timer(self):
        if self.pose is None or self.theta is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        self._z = np.zeros(len(self.K))
        u, w = self.logic.step(t, self.pose, self.v, self.theta, self.theta_dot)
        u = max(-self.v_cmd_max, min(self.v_cmd_max, u))
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.twist.linear.x, cmd.twist.angular.z = float(u), float(w)
        self.cmd_pub.publish(cmd)
        if self.P is not None:            # V on the states P was designed for (last n)
            zz = self._z[-self.P.shape[0]:]
            V = float(zz @ self.P @ zz)
        else:
            V = float("nan")
        self.state_pub.publish(Float64MultiArray(data=[*map(float, self._z), float(u), V]))
        while self.n_res < len(self.logic.results):
            i, tt, e = self.logic.results[self.n_res]
            self.get_logger().info(f"Target {i} delivered at t={tt:.1f}s, error {100 * e:.1f} cm")
            self.n_res += 1
        if self.logic.finished and not self.reported:
            self.report()

    def report(self):
        self.reported = True
        lg = self.logic
        os.makedirs(self.log_dir, exist_ok=True)
        name = os.path.join(self.log_dir, f"passenger_{lg.phase.lower()}_{int(time.time())}.csv")
        with open(name, "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t", "phase", "x", "y", "yaw", "v", "v_cmd", "w_cmd",
                         "theta", "theta_dot", "e_s", "v_ref"])
            wr.writerows(lg.log)
        lines = ["", "========== NERVOUS PASSENGER CHALLENGE ==========",
                 f" outcome            : {lg.phase}",
                 f" targets delivered  : {len(lg.results)}/{len(lg.targets)}",
                 f" max lean           : {math.degrees(lg.max_sway):.1f} deg "
                 f"(limit {math.degrees(lg.sway_limit):.0f}, falls at {math.degrees(lg.fall_angle):.0f})",
                 f" RMS lean           : {math.degrees(lg.rms_sway):.2f} deg"]
        for i, tt, e in lg.results:
            lines.append(f"   target {i}: t = {tt:5.1f} s   error {100 * e:4.1f} cm")
        if lg.phase == "FELL":
            lines.append(" !!! THE PASSENGER FELL !!!")
        lines += [f" RESULT             : {'PASS' if lg.passed else 'FAIL'}",
                  f" log                : {name}",
                  "=================================================="]
        self.get_logger().info("\n".join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = PassengerChallengeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
