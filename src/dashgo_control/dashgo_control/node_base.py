"""Common plumbing for every controller: read odometry, publish a command.

A controller in ROS 2 is just a node that
  1. SUBSCRIBES to the state      (nav_msgs/Odometry on 'odom')
  2. runs a control law at a FIXED RATE (a timer, not the odometry callback)
  3. PUBLISHES the actuation      (Twist or TwistStamped on 'cmd_vel')
Change topics with remapping (--ros-args -r odom:=/diff_drive_controller/odom).
"""
import math

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ControllerNode(Node):
    def __init__(self, name):
        super().__init__(name)
        self.rate = self.declare_parameter("control_rate", 50.0).value
        self.stamped = self.declare_parameter("cmd_vel_stamped", False).value
        self.v_max = self.declare_parameter("v_max", 0.5).value
        self.w_max = self.declare_parameter("w_max", 1.5).value
        self.pose = None
        self.twist = (0.0, 0.0)
        self.odom_stamp = None
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        msg_type = TwistStamped if self.stamped else Twist
        self._cmd_pub = self.create_publisher(msg_type, "cmd_vel", 10)
        self.timer = self.create_timer(1.0 / self.rate, self._on_timer)

    def _on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, quaternion_to_yaw(p.orientation))
        self.twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.odom_stamp = msg.header.stamp

    def _on_timer(self):
        if self.pose is None:
            return  # no state yet -> do not command anything
        self.control_step()

    def control_step(self):
        raise NotImplementedError

    def send(self, v, w):
        if self.stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            twist = msg.twist
        else:
            msg = Twist()
            twist = msg
        twist.linear.x = float(v)
        twist.angular.z = float(w)
        self._cmd_pub.publish(msg)

    def stop(self):
        self.send(0.0, 0.0)
