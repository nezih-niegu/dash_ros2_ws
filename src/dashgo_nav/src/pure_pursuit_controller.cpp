// Project 7 (standard): the same law as a Nav2 controller plugin.
//
// Nav2's controller_server loads plugins through pluginlib and calls, at controller_frequency:
//   setPlan(path)                      when the planner sends a new path
//   computeVelocityCommands(pose, vel) every cycle -> geometry_msgs/TwistStamped
// To use it in Nav2 (nav2_params.yaml):
//   controller_server:
//     ros__parameters:
//       controller_plugins: ["FollowPath"]
//       FollowPath:
//         plugin: "dashgo_nav::PurePursuitController"
//         lookahead: 0.6
//         v_desired: 0.3
#include <memory>
#include <string>
#include <vector>

#include "dashgo_ctrl_lib/pure_pursuit.hpp"
#include "dashgo_nav/ros_helpers.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace dashgo_nav
{

class PurePursuitController : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    node_ = parent;
    auto node = parent.lock();
    tf_ = tf;
    costmap_ = costmap;
    name_ = name;
    auto declare = [&](const std::string & p, double def) {
        nav2_util::declare_parameter_if_not_declared(node, name + "." + p, rclcpp::ParameterValue(def));
        return node->get_parameter(name + "." + p).as_double();
      };
    pp_.lookahead = declare("lookahead", pp_.lookahead);
    pp_.v_desired = declare("v_desired", pp_.v_desired);
    pp_.w_max = declare("w_max", pp_.w_max);
    pp_.regulate_radius = declare("regulate_radius", pp_.regulate_radius);
    pp_.approach_distance = declare("approach_distance", pp_.approach_distance);
    v_nominal_ = pp_.v_desired;
    logger_ = node->get_logger();
  }

  void cleanup() override {path_.poses.clear();}
  void activate() override {}
  void deactivate() override {}

  void setPlan(const nav_msgs::msg::Path & path) override {path_ = path;}

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist &,
    nav2_core::GoalChecker *) override
  {
    if (path_.poses.empty()) {
      throw nav2_core::InvalidPath("dashgo pure pursuit: empty path");
    }
    if (path_.header.frame_id != pose.header.frame_id) {
      throw nav2_core::ControllerTFError("dashgo pure pursuit: path and pose in different frames");
    }
    const dashgo_ctrl::Pose2 robot{pose.pose.position.x, pose.pose.position.y,
      yaw_of(pose.pose.orientation)};
    std::vector<dashgo_ctrl::Vec2> local;
    local.reserve(path_.poses.size());
    for (const auto & p : path_.poses) {
      local.push_back(robot.to_local({p.pose.position.x, p.pose.position.y}));
    }
    const auto r = dashgo_ctrl::pure_pursuit(local, local.back().norm(), pp_);
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.frame_id = pose.header.frame_id;
    cmd.header.stamp = pose.header.stamp;
    cmd.twist.linear.x = r.cmd.v;
    cmd.twist.angular.z = r.cmd.w;
    return cmd;
  }

  void setSpeedLimit(const double & limit, const bool & percentage) override
  {
    if (limit <= 0.0 || limit >= 100.0) {   // nav2: 0 or 100 mean "no limit"
      pp_.v_desired = v_nominal_;
    } else {
      pp_.v_desired = percentage ? v_nominal_ * limit / 100.0 : std::min(limit, v_nominal_);
    }
  }

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  std::string name_;
  rclcpp::Logger logger_{rclcpp::get_logger("PurePursuitController")};
  dashgo_ctrl::PurePursuitParams pp_;
  double v_nominal_{0.3};
  nav_msgs::msg::Path path_;
};

}  // namespace dashgo_nav

PLUGINLIB_EXPORT_CLASS(dashgo_nav::PurePursuitController, nav2_core::Controller)
