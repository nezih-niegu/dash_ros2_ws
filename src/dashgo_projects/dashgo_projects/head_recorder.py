"""Records the true tracking error of the head (P1-P4) and prints a score card.

At `rate` Hz it looks up the camera pose (latest tf2) and the true ball position, and
computes the angle between the optical axis and the ball, split into
    e_pan  = atan2(X, Z)   (ball right of the axis: positive)
    e_tilt = atan2(Y, Z)   (ball below the axis: positive)
in camera_optical_frame. Writes a CSV and, after `duration` seconds, prints
RMS and max of the total error (ignoring the first `settle` seconds) and shuts down.
"""
import csv
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

from dashgo_interfaces.msg import LoopTiming, TargetEstimate


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class HeadRecorder(Node):
    def __init__(self):
        super().__init__("head_recorder")
        self.out = self.declare_parameter("csv", "/tmp/head_run.csv").value
        self.duration = self.declare_parameter("duration", 30.0).value
        self.settle = self.declare_parameter("settle", 4.0).value
        rate = self.declare_parameter("rate", 50.0).value
        self.tfb = Buffer()
        self.tfl = TransformListener(self.tfb, self)
        self.truth = None
        self.js = {}
        self.timing = []
        self.create_subscription(PointStamped, "target/truth", self.on_truth, 10)
        self.create_subscription(JointState, "joint_states", self.on_js, 50)
        self.create_subscription(LoopTiming, "head_tracker/timing", self.timing.append, 10)
        self.nis = []
        for topic in ("target_estimate", "head_tracking_controller/reference"):
            self.create_subscription(TargetEstimate, topic, lambda m: self.nis.append(m.nis), 10)
        self.rows = []
        self.t0 = None
        self.create_timer(1.0 / rate, self.tick)

    def on_truth(self, m):
        self.truth = m

    def on_js(self, m):
        for n, p in zip(m.name, m.position):
            self.js[n] = p

    def tick(self):
        now = self.get_clock().now()
        if self.t0 is None:
            if "head_pan_joint" not in self.js:
                return          # start the clock when the head is alive, not when we are
            self.t0 = now
        t = (now - self.t0).nanoseconds * 1e-9
        if self.truth is not None:
            try:
                tf = self.tfb.lookup_transform("camera_optical_frame", self.truth.header.frame_id, Time())
            except TransformException:
                tf = None
            if tf is not None:
                R = quat_to_matrix(tf.transform.rotation)
                tr = tf.transform.translation
                p = self.truth.point
                X, Y, Z = R @ np.array([p.x, p.y, p.z]) + np.array([tr.x, tr.y, tr.z])
                self.rows.append((t, math.atan2(X, Z), math.atan2(Y, Z),
                                  self.js.get("head_pan_joint", 0.0), self.js.get("head_tilt_joint", 0.0),
                                  p.x, p.y, p.z))
        if t >= self.duration:
            self.finish()

    def finish(self):
        with open(self.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "e_pan", "e_tilt", "pan", "tilt", "bx", "by", "bz"])
            w.writerows(self.rows)
        a = np.array([r for r in self.rows if r[0] >= self.settle])
        if len(a):
            e = np.hypot(a[:, 1], a[:, 2])
            msg = (f"RESULT tracking error: rms {math.degrees(np.sqrt(np.mean(e ** 2))):.2f} deg, "
                   f"max {math.degrees(e.max()):.2f} deg over {a[-1, 0] - a[0, 0]:.1f} s")
            if self.timing:
                pm = np.mean([m.period_mean for m in self.timing])
                ps = np.mean([m.period_std for m in self.timing])
                pmax = max(m.period_max for m in self.timing)
                lm = np.mean([m.latency_mean for m in self.timing])
                msg += (f" | loop period {pm * 1e3:.1f} ms, jitter {ps * 1e3:.2f} ms, "
                        f"max {pmax * 1e3:.1f} ms, data age {lm * 1e3:.0f} ms")
            if self.nis:
                n = np.array(self.nis[30:])
                msg += f" | NIS mean {n.mean():.2f} (2 if consistent) over {len(n)} updates"
            self.get_logger().info(msg)
            print(msg, flush=True)
        self.get_logger().info(f"wrote {self.out}")
        raise SystemExit


def main(args=None):
    rclpy.init(args=args)
    node = HeadRecorder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
