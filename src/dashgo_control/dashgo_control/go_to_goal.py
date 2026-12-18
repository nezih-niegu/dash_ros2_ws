"""Session 2: proportional go-to-goal controller ("the controller is a node").

ros2 run dashgo_control go_to_goal --ros-args -p goal_x:=2.0 -p goal_y:=1.0
Also accepts goals from RViz2 '2D Goal Pose' (topic /goal_pose) and a list of
waypoints: -p waypoints:="[1.0, 0.0, 1.0, 1.0, 0.0, 1.0, 0.0, 0.0]"

Publishes /dashgo/control_error (geometry_msgs/Vector3Stamped):
   x = distance error [m], y = heading error [rad]
"""
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped

from dashgo_control.control_laws import go_to_goal
from dashgo_control.node_base import ControllerNode


class GoToGoal(ControllerNode):
    def __init__(self):
        super().__init__("go_to_goal")
        p = self.declare_parameter
        self.kv = p("kv", 0.5).value
        self.kw = p("kw", 1.5).value
        self.tol = p("tolerance", 0.03).value
        wp = list(p("waypoints", [0.0]).value)
        if len(wp) >= 2:
            self.goals = [(wp[i], wp[i + 1]) for i in range(0, len(wp) - 1, 2)]
        else:
            self.goals = [(p("goal_x", 2.0).value, p("goal_y", 1.0).value)]
        self.idx = 0
        self.err_pub = self.create_publisher(Vector3Stamped, "dashgo/control_error", 10)
        self.create_subscription(PoseStamped, "goal_pose", self.on_goal, 10)
        self.add_on_set_parameters_callback(self.on_params)  # live gain tuning
        self.get_logger().info(f"Go-to-goal, goals={self.goals}, kv={self.kv}, kw={self.kw}")

    def on_goal(self, msg):
        self.goals = [(msg.pose.position.x, msg.pose.position.y)]
        self.idx = 0
        self.get_logger().info(f"New goal from RViz: {self.goals[0]}")

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name in ("kv", "kw", "tolerance"):
                setattr(self, {"kv": "kv", "kw": "kw", "tolerance": "tol"}[prm.name], prm.value)
        return SetParametersResult(successful=True)

    def control_step(self):
        if self.idx >= len(self.goals):
            self.stop()
            return
        v, w, e_d, e_th = go_to_goal(self.pose, self.goals[self.idx],
                                     self.kv, self.kw, self.v_max, self.w_max)
        err = Vector3Stamped()
        err.header.stamp = self.get_clock().now().to_msg()
        err.vector.x, err.vector.y = e_d, e_th
        self.err_pub.publish(err)
        if e_d < self.tol:
            self.get_logger().info(f"Reached goal {self.idx}: {self.goals[self.idx]}")
            self.idx += 1
            self.stop()
            return
        self.send(v, w)


def main(args=None):
    rclpy.init(args=args)
    node = GoToGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
