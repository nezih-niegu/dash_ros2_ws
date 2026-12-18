// Behaviour-tree nodes shared by the patrol (P8, battery) and the capstone (visual servoing).
// The tree decides WHAT to do; the controllers (path_follower, visual_servo) decide HOW.
#pragma once

#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"
#include "dashgo_nav/ros_helpers.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_listener.h"

namespace dashgo_nav
{

using PoseStamped = geometry_msgs::msg::PoseStamped;
using FollowPathAction = nav2_msgs::action::FollowPath;

// Everything the BT nodes share, put on the blackboard as "ctx".
struct Context
{
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::shared_ptr<tf2_ros::TransformListener> tfl;
  rclcpp_action::Client<FollowPathAction>::SharedPtr follow;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr battery_pub;
  double battery{100.0};
  double v_abs{0.0};
  rclcpp::Time last_battery;
  size_t next_wp{0};
  int visited{0}, recharges{0};
  // capstone (visual servoing): what the camera pipeline reports
  rclcpp::Time object_update{0, 0, RCL_ROS_TIME};   // last accepted object estimate
  rclcpp::Time seen_since{0, 0, RCL_ROS_TIME};      // start of the current sighting
};

inline std::shared_ptr<Context> ctx_of(const BT::TreeNode & n)
{
  return n.config().blackboard->get<std::shared_ptr<Context>>("ctx");
}

// ---------------------------------------------------------------- BatteryOK (condition)
class BatteryOK : public BT::ConditionNode
{
public:
  BatteryOK(const std::string & name, const BT::NodeConfig & cfg) : ConditionNode(name, cfg) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("min_level", 20.0, "[%]")};}

  BT::NodeStatus tick() override
  {
    auto c = ctx_of(*this);
    const rclcpp::Time t = c->node->now();
    const double dt = c->last_battery.nanoseconds() ? (t - c->last_battery).seconds() : 0.0;
    c->last_battery = t;
    // TODO(student) [P8x]: write this part, the tests tell you what it must do
    (void)dt;  // TODO: integrate the battery model
    std_msgs::msg::Float32 m;
    m.data = static_cast<float>(c->battery);
    c->battery_pub->publish(m);
    return c->battery >= getInput<double>("min_level").value() ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// ---------------------------------------------------------------- GetWaypoint (sync)
class GetWaypoint : public BT::SyncActionNode
{
public:
  GetWaypoint(const std::string & name, const BT::NodeConfig & cfg) : SyncActionNode(name, cfg) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("wp_id", "next | recharge"),
      BT::OutputPort<PoseStamped>("waypoint")};
  }

  BT::NodeStatus tick() override
  {
    auto c = ctx_of(*this);
    const auto wps = c->node->get_parameter("waypoints").as_double_array();
    const auto dock = c->node->get_parameter("recharge_point").as_double_array();
    PoseStamped p;
    p.header.frame_id = c->node->get_parameter("world_frame").as_string();
    p.header.stamp = c->node->now();
    if (getInput<std::string>("wp_id").value() == "recharge") {
      p.pose.position.x = dock[0];
      p.pose.position.y = dock[1];
    } else {
      const size_t n = wps.size() / 2;
      p.pose.position.x = wps[2 * (c->next_wp % n)];
      p.pose.position.y = wps[2 * (c->next_wp % n) + 1];
    }
    p.pose.orientation.w = 1.0;
    setOutput("waypoint", p);
    return BT::NodeStatus::SUCCESS;
  }
};

// ---------------------------------------------------------------- FollowPath (async, action client)
class FollowPathBT : public BT::StatefulActionNode
{
public:
  FollowPathBT(const std::string & name, const BT::NodeConfig & cfg) : StatefulActionNode(name, cfg) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<PoseStamped>("goal"), BT::InputPort<std::string>("advance", "true", "")};
  }

  BT::NodeStatus onStart() override
  {
    auto c = ctx_of(*this);
    const auto goal = getInput<PoseStamped>("goal");
    if (!goal) {return BT::NodeStatus::FAILURE;}
    const auto pose = lookup_pose(*c->tf, goal->header.frame_id, "base_link");
    if (!pose || !c->follow->action_server_is_ready()) {return BT::NodeStatus::FAILURE;}
    // the simplest planner: a straight line, the safety layer of P7 handles small obstacles
    FollowPathAction::Goal g;
    g.path.header = goal->header;
    const double dx = goal->pose.position.x - pose->x, dy = goal->pose.position.y - pose->y;
    const int n = std::max(2, static_cast<int>(std::hypot(dx, dy) / 0.05));
    for (int i = 0; i <= n; ++i) {
      PoseStamped p = *goal;
      p.pose.position.x = pose->x + dx * i / n;
      p.pose.position.y = pose->y + dy * i / n;
      g.path.poses.push_back(p);
    }
    done_ = false;
    ok_ = false;
    rclcpp_action::Client<FollowPathAction>::SendGoalOptions opt;
    opt.result_callback = [this](const auto & r) {
        done_ = true;
        ok_ = r.code == rclcpp_action::ResultCode::SUCCEEDED;
      };
    handle_future_ = c->follow->async_send_goal(g, opt);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (!done_) {return BT::NodeStatus::RUNNING;}
    if (ok_ && getInput<std::string>("advance").value() == "true") {
      auto c = ctx_of(*this);
      ++c->next_wp;
      ++c->visited;
    }
    return ok_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  void onHalted() override
  {
    // halted by the ReactiveSequence (battery low): cancel the goal, the robot must stop
    auto c = ctx_of(*this);
    if (handle_future_.valid() &&
      handle_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
    {
      if (auto h = handle_future_.get()) {c->follow->async_cancel_goal(h);}
    }
    RCLCPP_INFO(c->node->get_logger(), "FollowPath halted: goal cancelled");
  }

private:
  std::shared_future<rclcpp_action::ClientGoalHandle<FollowPathAction>::SharedPtr> handle_future_;
  bool done_{false}, ok_{false};
};

// ---------------------------------------------------------------- SkipWaypoint (sync)
class SkipWaypoint : public BT::SyncActionNode
{
public:
  SkipWaypoint(const std::string & name, const BT::NodeConfig & cfg) : SyncActionNode(name, cfg) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    auto c = ctx_of(*this);
    RCLCPP_WARN(c->node->get_logger(), "waypoint %zu unreachable: skipping it", c->next_wp);
    ++c->next_wp;
    return BT::NodeStatus::SUCCESS;
  }
};

// ---------------------------------------------------------------- Recharge, LookAround (async)
class Recharge : public BT::StatefulActionNode
{
public:
  Recharge(const std::string & name, const BT::NodeConfig & cfg) : StatefulActionNode(name, cfg) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("rate", 25.0, "[%/s]")};}
  BT::NodeStatus onStart() override {last_ = ctx_of(*this)->node->now(); return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override
  {
    auto c = ctx_of(*this);
    const rclcpp::Time t = c->node->now();
    c->battery = std::min(100.0, c->battery + getInput<double>("rate").value() * (t - last_).seconds());
    last_ = t;
    if (c->battery >= 100.0) {
      ++c->recharges;
      RCLCPP_INFO(c->node->get_logger(), "recharged (%d)", c->recharges);
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override {}

private:
  rclcpp::Time last_;
};

class LookAround : public BT::StatefulActionNode
{
public:
  LookAround(const std::string & name, const BT::NodeConfig & cfg) : StatefulActionNode(name, cfg) {}
  static BT::PortsList providedPorts() {return {BT::InputPort<double>("duration", 2.0, "[s]")};}
  BT::NodeStatus onStart() override {start_ = ctx_of(*this)->node->now(); return BT::NodeStatus::RUNNING;}
  BT::NodeStatus onRunning() override
  {
    auto c = ctx_of(*this);
    const bool done = (c->node->now() - start_).seconds() > getInput<double>("duration").value();
    c->cmd->publish(make_cmd(c->node->now(), "base_link", 0.0, done ? 0.0 : 0.6));
    return done ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }
  void onHalted() override
  {
    auto c = ctx_of(*this);
    c->cmd->publish(make_cmd(c->node->now(), "base_link", 0.0, 0.0));
  }

private:
  rclcpp::Time start_;
};

}  // namespace dashgo_nav

