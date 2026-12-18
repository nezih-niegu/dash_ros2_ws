// Project 8 (capstone): supervisory control with a behaviour tree (BehaviorTree.CPP v4).
//
// The tree (behavior_trees/patrol.xml) only decides WHAT to do. The controllers of the
// previous projects decide HOW: FollowPath is an action client of the path_follower (P7,
// with the P5 safety layer), exactly like Nav2's BT talks to its controller_server.
//
// Battery model (the book's BatteryChecker, as an ODE):  dL/dt = -(k_move |v| + k_idle)
// so the level is the integral of the power drawn; the ReactiveSequence re-checks it every
// tick and halts the running branch (cancelling the FollowPath goal) when it drops below min.
#include "dashgo_nav/bt_nodes.hpp"

int main(int argc, char ** argv)
{
  using namespace dashgo_nav;
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("patrol");
  node->declare_parameter("waypoints", std::vector<double>{2.0, 0.0, 2.0, 2.0, 0.0, 2.0});
  node->declare_parameter("recharge_point", std::vector<double>{0.0, 0.0});
  node->declare_parameter("world_frame", "odom");
  node->declare_parameter("battery_k_move", 3.0);
  node->declare_parameter("battery_k_idle", 0.4);
  node->declare_parameter("tree", ament_index_cpp::get_package_share_directory("dashgo_nav") +
    "/behavior_trees/patrol.xml");
  node->declare_parameter("duration", 0.0);   // > 0: stop and print the score after this [s]

  auto c = std::make_shared<Context>();
  c->node = node;
  c->tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  c->tfl = std::make_shared<tf2_ros::TransformListener>(*c->tf);
  c->follow = rclcpp_action::create_client<FollowPathAction>(node, "follow_path");
  c->cmd = node->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
  c->battery_pub = node->create_publisher<std_msgs::msg::Float32>("battery_level", 10);
  auto odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
    "odom", 10, [c](nav_msgs::msg::Odometry::SharedPtr m) {c->v_abs = std::fabs(m->twist.twist.linear.x);});

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<BatteryOK>("BatteryOK");
  factory.registerNodeType<GetWaypoint>("GetWaypoint");
  factory.registerNodeType<FollowPathBT>("FollowPath");
  factory.registerNodeType<Recharge>("Recharge");
  factory.registerNodeType<SkipWaypoint>("SkipWaypoint");
  factory.registerNodeType<LookAround>("LookAround");
  auto bb = BT::Blackboard::create();
  bb->set("ctx", c);
  auto tree = factory.createTreeFromFile(node->get_parameter("tree").as_string(), bb);
  BT::StdCoutLogger logger(tree);

  // do not tick before the robot exists: the action server and the odom -> base_link transform
  const auto t_wait = node->now();
  while (rclcpp::ok() && (node->now() - t_wait).seconds() < 30.0 &&
    (!c->follow->action_server_is_ready() || !lookup_pose(*c->tf, "odom", "base_link")))
  {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  const double duration = node->get_parameter("duration").as_double();
  const rclcpp::Time t0 = node->now();
  double min_battery = 100.0;
  rclcpp::Rate rate(10);
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    const auto status = tree.tickOnce();
    min_battery = std::min(min_battery, c->battery);
    if (status != BT::NodeStatus::RUNNING) {
      RCLCPP_INFO(node->get_logger(), "tree finished: %s", BT::toStr(status).c_str());
      break;
    }
    if (duration > 0.0 && (node->now() - t0).seconds() > duration) {break;}
    rate.sleep();
  }
  RCLCPP_INFO(node->get_logger(),
    "RESULT patrol: %d waypoints, %d recharges, minimum battery %.1f %% in %.0f s",
    c->visited, c->recharges, min_battery, (node->now() - t0).seconds());
  tree.haltTree();
  rclcpp::shutdown();
  return 0;
}
