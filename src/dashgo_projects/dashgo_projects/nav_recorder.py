"""Score card for the navigation projects (P5-P8).

Logs at 20 Hz: pose (tf2 odom -> base_link), command, closest obstacle (from /scan),
cross-track error to /plan if there is one, and the active state of bump_go if it runs.
After `duration` seconds (or when the goal is reached) it writes a CSV and prints one line:

  RESULT nav: <distance> m in <time> s, closest obstacle <d> m, collisions <n>,
              goal <reached/not> (<distance left> m), cross-track rms <e> m, max <e> m,
              transitions <n>
A collision is counted when the closest obstacle is nearer than `robot_radius` (the laser is
at the axle midpoint, the Dashgo body reaches 0.21 m around it).
"""
import csv
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener


def point_segment_distance(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


class NavRecorder(Node):
    def __init__(self):
        super().__init__("nav_recorder")
        self.out = self.declare_parameter("csv", "/tmp/nav_run.csv").value
        self.duration = self.declare_parameter("duration", 60.0).value
        self.radius = self.declare_parameter("robot_radius", 0.21).value
        goal = self.declare_parameter("goal", [0.0, 0.0, 0.0]).value  # x, y, use(>0)
        self.goal = np.array(goal[:2]) if goal[2] > 0 else None
        self.goal_tol = self.declare_parameter("goal_tolerance", 0.2).value
        obj = self.declare_parameter("object", [0.0, 0.0, 0.0]).value  # capstone: x, y, use(>0)
        self.object = np.array(obj[:2]) if obj[2] > 0 else None
        self.last_p, self.last_yaw, self.last_t = None, 0.0, 0.0
        self.finished = False
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.scan_min = math.inf
        self.cmd = (0.0, 0.0)
        self.path = None
        self.state = ""
        self.transitions = 0
        self.battery = math.nan
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "cmd_vel", self.on_cmd, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path, "plan", self.on_path, latched)
        self.create_subscription(String, "bump_go/state", self.on_state, latched)
        self.create_subscription(Float32, "battery_level", self.on_battery, 10)
        self.rows = []
        self.t0 = None
        self.prev = None
        self.dist = 0.0
        self.collisions = 0
        self.in_collision = False
        self.create_timer(0.05, self.tick)

    def on_scan(self, m):
        r = np.array(m.ranges)
        r = r[np.isfinite(r) & (r >= m.range_min)]
        self.scan_min = float(r.min()) if len(r) else math.inf

    def on_cmd(self, m):
        self.cmd = (m.twist.linear.x, m.twist.angular.z)

    def on_path(self, m):
        self.path = np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses])

    def on_state(self, m):
        if m.data != self.state:
            self.transitions += 1
        self.state = m.data

    def on_battery(self, m):
        self.battery = m.data

    def tick(self):
        try:
            tf = self.tfb.lookup_transform("odom", "base_link", Time())
        except TransformException:
            return
        now = self.get_clock().now()
        if self.t0 is None:
            self.t0 = now
        t = (now - self.t0).nanoseconds * 1e-9
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = np.array([tf.transform.translation.x, tf.transform.translation.y])
        if self.prev is not None:
            self.dist += float(np.linalg.norm(p - self.prev))
        self.prev = p
        hit = self.scan_min < self.radius
        if hit and not self.in_collision:
            self.collisions += 1
        self.in_collision = hit
        xte = math.nan
        if self.path is not None and len(self.path) > 1:
            xte = min(point_segment_distance(p, self.path[i], self.path[i + 1])
                      for i in range(len(self.path) - 1))
        self.rows.append((t, p[0], p[1], yaw, self.cmd[0], self.cmd[1], self.scan_min, xte,
                          self.state, self.battery))
        self.last_p, self.last_yaw, self.last_t = p, yaw, t
        reached = self.goal is not None and np.linalg.norm(p - self.goal) < self.goal_tol
        if t >= self.duration or reached:
            self.finish(p, t, reached)

    def finish(self, p, t, reached):
        if self.finished or not self.rows:
            raise SystemExit
        self.finished = True
        with open(self.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "x", "y", "yaw", "v_cmd", "w_cmd", "closest", "xte", "state", "battery"])
            w.writerows(self.rows)
        closest = min(r[6] for r in self.rows)
        msg = (f"RESULT nav: {self.dist:.2f} m in {t:.1f} s, closest obstacle {closest:.2f} m, "
               f"collisions {self.collisions}")
        if self.goal is not None:
            msg += (f", goal {'reached' if reached else 'NOT reached'} "
                    f"({np.linalg.norm(p - self.goal):.2f} m left)")
        x = np.array([r[7] for r in self.rows if not math.isnan(r[7])])
        if len(x):
            msg += f", cross-track rms {np.sqrt(np.mean(x ** 2)):.3f} m, max {x.max():.3f} m"
        if self.transitions:
            msg += f", state transitions {self.transitions}"
        if self.object is not None:
            d = self.object - p
            bearing = math.atan2(math.sin(math.atan2(d[1], d[0]) - self.last_yaw),
                                 math.cos(math.atan2(d[1], d[0]) - self.last_yaw))
            msg += f", object distance {np.linalg.norm(d):.3f} m, bearing {math.degrees(bearing):.1f} deg"
        print(msg, flush=True)
        self.get_logger().info(msg)
        raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    node = NavRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:          # launch shut down (e.g. the mission ended): write anyway
        try:
            node.finish(node.last_p, node.last_t, False)
        except SystemExit:
            pass
    except SystemExit:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
