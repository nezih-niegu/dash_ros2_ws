"""Session 5 challenge: payload delivery mission through ros2_control.

The node visits a list of poses with the Lyapunov pose controller and sends
geometry_msgs/TwistStamped to diff_drive_controller. A parcel is delivered
when the robot stays inside the tolerance, stopped, for `dwell` seconds
(see mission_logic.py). At the end it prints a score card and writes a CSV.

ros2 run dashgo_control mission --ros-args --params-file mission.yaml \\
   -r cmd_vel:=/diff_drive_controller/cmd_vel -r odom:=/diff_drive_controller/odom
"""
import csv
import math
import os
import time

import rclpy
from sensor_msgs.msg import JointState

from dashgo_control.mission_logic import MissionLogic
from dashgo_control.node_base import ControllerNode


class Mission(ControllerNode):
    def __init__(self):
        super().__init__("dashgo_mission")
        p = self.declare_parameter
        wp = list(p("waypoints", [1.5, 0.0, 0.0, 1.5, 1.5, 1.5708, 0.0, 1.5, 3.1416,
                                  0.0, 0.0, -1.5708]).value)
        goals = [tuple(wp[i:i + 3]) for i in range(0, len(wp) - 2, 3)]
        scale = p("gain_scale", 1.0).value
        self.payload = p("payload_mass", 0.0).value
        self.passenger = p("passenger", True).value
        self.log_dir = os.path.expanduser(p("log_dir", "~/dashgo_runs").value)
        self.logic = MissionLogic(
            goals, k1=scale * p("k_rho", 1.5).value, k2=scale * p("k_alpha", 5.0).value,
            h=p("h_beta", 1.0).value, v_max=self.v_max, w_max=self.w_max,
            pos_tol=p("position_tolerance", 0.03).value,
            ang_tol=math.radians(p("heading_tolerance_deg", 3.0).value),
            dwell=p("dwell_time", 1.0).value, time_limit=p("time_limit", 45.0).value,
            sway_limit=math.radians(p("sway_limit_deg", 5.0).value),
            fall_angle=math.radians(p("fall_angle_deg", 10.0).value))
        self.sway = (0.0, 0.0)
        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.rows = []
        self.t0 = None
        self.reported = 0
        self.final_report = False
        self.get_logger().info(
            f"Mission: {len(goals)} stops, passenger={self.passenger}, payload={self.payload} kg, "
            f"k_rho={self.logic.k1:.2f} k_alpha={self.logic.k2:.2f}")

    def on_joints(self, msg):
        d = dict(zip(msg.name, msg.position))
        if "passenger_sway_pitch" in d:
            self.sway = (d["passenger_sway_pitch"], d.get("passenger_sway_roll", 0.0))
            self.logic.balance(*self.sway)

    def control_step(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = t
        if self.logic.finished:  # e.g. the passenger fell (detected in on_joints)
            if not self.final_report:
                self.report(t)
            self.stop()
            return
        v, w = self.logic.step(t, self.pose, *self.twist)
        L = self.logic.last
        self.rows.append([round(t - self.t0, 3), self.logic.idx,
                          *[round(q, 4) for q in self.pose], round(self.twist[0], 4),
                          round(self.twist[1], 4), round(v, 4), round(w, 4),
                          round(L.get("V", 0.0), 6), round(L.get("rho", 0.0), 4),
                          round(L.get("e_th", 0.0), 4), round(self.sway[0], 4),
                          round(self.sway[1], 4)])
        while self.reported < len(self.logic.results):
            i, tw, e, eth, reap = self.logic.results[self.reported]
            self.get_logger().info(f"Stop {i} delivered in {tw:.1f}s "
                                   f"(err {100 * e:.1f} cm, {eth:+.1f} deg, re-approaches {reap})")
            self.reported += 1
        if self.logic.finished:
            self.report(t)
        self.send(v, w)

    def report(self, t):
        self.final_report = True
        lg = self.logic
        os.makedirs(self.log_dir, exist_ok=True)
        name = os.path.join(self.log_dir,
                            f"mission_{'passenger' if self.passenger else 'empty'}_"
                            f"payload{self.payload:g}kg_{int(time.time())}.csv")
        with open(name, "w", newline="") as f:
            wr = csv.writer(f)
            wr.writerow(["t", "stop", "x", "y", "theta", "v_meas", "w_meas", "v_cmd", "w_cmd",
                         "V", "rho", "heading_err", "sway_pitch", "sway_roll"])
            wr.writerows(self.rows)
        total = sum(r[1] for r in lg.results)
        lines = ["", "=========== DASHGO PAYLOAD CHALLENGE ===========",
                 f" passenger (91 kg) : {'yes' if self.passenger else 'no'}",
                 f" extra payload     : {self.payload:.1f} kg",
                 f" stops delivered   : {len(lg.results)}/{len(lg.goals)}",
                 f" mission time      : {total:.1f} s (limit {lg.time_limit:.0f} s)",
                 f" V increased in    : {100 * lg.violation_ratio:.2f} % of samples (< 2 %)",
                 f" passenger sway    : pitch {math.degrees(lg.max_pitch):.1f} deg, "
                 f"roll {math.degrees(lg.max_roll):.1f} deg (limit {math.degrees(lg.sway_limit):.0f})"]
        if lg.fell:
            lines.append(" !!! THE PASSENGER FELL (lean > %.0f deg) !!!" % math.degrees(lg.fall_angle))
        for i, tw, e, eth, reap in lg.results:
            lines.append(f"   stop {i}: {tw:5.1f} s  err {100 * e:4.1f} cm  {eth:+5.1f} deg"
                         f"  re-approaches {reap}")
        lines += [f" RESULT            : {'PASS' if lg.passed else 'FAIL'}",
                  f" log               : {name}",
                  "================================================"]
        self.get_logger().info("\n".join(lines))


def main(args=None):
    rclpy.init(args=args)
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
