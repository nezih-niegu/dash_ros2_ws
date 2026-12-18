"""Reference generator for the projects.

mode:=spin   publishes cmd_vel (geometry_msgs/Twist) turning the base at spin_rate (P4)
mode:=goal   publishes goal_pose (geometry_msgs/PoseStamped) once, latched, if goal[2] > 0 (P5)
mode:=path   publishes a nav_msgs/Path once, latched (P7, P8):
             shape:= square | figure8 | slalom, in the odom frame, spacing 0.05 m
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


def make_shape(shape, size):
    pts = []
    if shape == "figure8":
        for k in range(400):
            t = 2.0 * math.pi * k / 400
            pts.append((size * math.sin(t), size * math.sin(t) * math.cos(t)))
        pts.append(pts[0])
    elif shape == "slalom":
        x = 0.0
        while x <= 4.0 * size:
            pts.append((x, 0.5 * size * math.sin(math.pi * x / size)))
            x += 0.05
    else:  # square of side `size` with corners rounded to radius size/4, counter-clockwise
        r = size / 4.0
        segs = [((r, 0.0), (size - r, 0.0), (size - r, r)),
                ((size, r), (size, size - r), (size - r, size - r)),
                ((size - r, size), (r, size), (r, size - r)),
                ((0.0, size - r), (0.0, r), (r, r))]
        for i, (a0, a1, c) in enumerate(segs):
            n = int(math.hypot(a1[0] - a0[0], a1[1] - a0[1]) / 0.05)
            pts += [(a0[0] + (a1[0] - a0[0]) * j / n, a0[1] + (a1[1] - a0[1]) * j / n) for j in range(n)]
            start = -math.pi / 2.0 + i * math.pi / 2.0
            pts += [(c[0] + r * math.cos(start + (math.pi / 2.0) * j / 16),
                     c[1] + r * math.sin(start + (math.pi / 2.0) * j / 16)) for j in range(16)]
        pts.append(pts[0])
    return pts


class PathPublisher(Node):
    def __init__(self):
        super().__init__("path_publisher")
        self.mode = self.declare_parameter("mode", "path").value
        if self.mode == "spin":
            self.rate = self.declare_parameter("spin_rate", 0.3).value
            self.spin_period = self.declare_parameter("spin_period", 4.0).value  # 0: constant
            self.t0 = self.get_clock().now()
            self.pub = self.create_publisher(Twist, "cmd_vel", 1)
            self.create_timer(0.05, self.spin)
            return
        if self.mode == "goal":
            g = self.declare_parameter("goal", [0.0, 0.0, 0.0]).value
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub = self.create_publisher(PoseStamped, "goal_pose", qos)
            if g[2] > 0:
                ps = PoseStamped()
                ps.header.frame_id = "odom"
                ps.header.stamp = self.get_clock().now().to_msg()
                ps.pose.position.x, ps.pose.position.y = float(g[0]), float(g[1])
                ps.pose.orientation.w = 1.0
                self.pub.publish(ps)
                self.get_logger().info(f"goal ({g[0]}, {g[1]}) in odom")
            return
        shape = self.declare_parameter("shape", "square").value
        size = self.declare_parameter("size", 2.0).value
        frame = self.declare_parameter("frame_id", "odom").value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Path, "plan", qos)
        path = Path()
        path.header.frame_id = frame
        path.header.stamp = self.get_clock().now().to_msg()
        pts = make_shape(shape, size)
        for i, (x, y) in enumerate(pts):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            nx, ny = pts[min(i + 1, len(pts) - 1)]
            yaw = math.atan2(ny - y, nx - x) if i + 1 < len(pts) else 0.0
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(ps)
        self.path = path
        self.pub.publish(path)
        # re-send the same path (same stamp) now and then: a late or lost subscriber still gets it
        self.create_timer(2.0, lambda: self.pub.publish(self.path))
        self.get_logger().info(f"published {shape} path with {len(pts)} poses")

    def spin(self):
        t = Twist()
        s = (self.get_clock().now() - self.t0).nanoseconds * 1e-9
        w = self.rate * math.sin(2.0 * math.pi * s / self.spin_period) if self.spin_period > 0 else self.rate
        t.angular.z = float(w)
        self.pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
