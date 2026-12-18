// Capstone (P8): find an object in the field with the camera and drive to it.
//
// behavior_trees/find_and_reach.xml:
//   RetryUntilSuccessful
//     Sequence
//       ReactiveFallback                 <- ObjectSeen is re-checked on every tick
//         ObjectSeen                     (seen continuously for min_time: hysteresis, P6)
//         KeepRunningUntilFailure        search: follow waypoints (P7), turn on the spot,
//           Sequence ...                 while the head sweeps (head_tracker scan_when_lost)
//       ApproachObject                   action client of visual_servo (IBVS or PBVS)
// When the object is seen, the ReactiveFallback halts the search (the FollowPath goal is
// cancelled). If the approach loses the object, the Sequence fails and the Retry searches again.
#include "dashgo_interfaces/action/approach_object.hpp"
#include "dashgo_interfaces/msg/object_estimate.hpp"
#include "dashgo_nav/bt_nodes.hpp"

namespace dashgo_nav
{

using ApproachAction = dashgo_interfaces::action::ApproachObject;

// ---------------------------------------------------------------- ObjectSeen (condition)
class ObjectSeen : public BT::ConditionNode
{
public:
  ObjectSeen(const std::string & name, const BT::NodeConfig & cfg) : ConditionNode(name, cfg) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("min_time", 0.6, "seen continuously this long [s]"),
      BT::InputPort<double>("max_age", 0.5, "last sighting no older than [s]")};
  }
  BT::NodeStatus tick() override
  {
    auto c = ctx_of(*this);
    if (c->object_update.nanoseconds() == 0) {return BT::NodeStatus::FAILURE;}
    const rclcpp::Time t = c->node->now();
    // TODO(student) [P8]: write this part, the tests tell you what it must do
    (void)t; return BT::NodeStatus::FAILURE;
  }
};

// ---------------------------------------------------------------- ApproachObject (async, action client)
class ApproachObjectBT : public BT::StatefulActionNode
{
public:
  ApproachObjectBT(const std::string & name, const BT::NodeConfig & cfg)
  : StatefulActionNode(name, cfg) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("standoff", 0.6, "[m]"), BT::InputPort<std::string>("mode", "ibvs", "")};
  }
  BT::NodeStatus onStart() override
  {
    auto c = ctx_of(*this);
    auto client = c->node->get_parameter("approach_action").as_string();
    if (!client_) {
      client_ = rclcpp_action::create_client<ApproachAction>(c->node, client);
    }
    if (!client_->action_server_is_ready()) {return BT::NodeStatus::FAILURE;}
    ApproachAction::Goal g;
    g.standoff = getInput<double>("standoff").value();
    g.mode = getInput<std::string>("mode").value();
    done_ = ok_ = false;
    rclcpp_action::Client<ApproachAction>::SendGoalOptions opt;
    opt.result_callback = [this](const auto & r) {
        done_ = true;
        ok_ = r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result->reached;
      };
    future_ = client_->async_send_goal(g, opt);
    ++attempts;
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override
  {
    if (!done_) {return BT::NodeStatus::RUNNING;}
    return ok_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
  void onHalted() override
  {
    if (future_.valid() && future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      if (auto h = future_.get()) {client_->async_cancel_goal(h);}
    }
  }
  static inline int attempts{0};

private:
  rclcpp_action::Client<ApproachAction>::SharedPtr client_;
  std::shared_future<rclcpp_action::ClientGoalHandle<ApproachAction>::SharedPtr> future_;
  bool done_{false}, ok_{false};
};

}  // namespace dashgo_nav

int main(int argc, char ** argv)
{
  using namespace dashgo_nav;
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("find_and_reach");
  node->declare_parameter("waypoints", std::vector<double>{2.0, 0.0, 2.0, 2.0});
  node->declare_parameter("recharge_point", std::vector<double>{0.0, 0.0});
  node->declare_parameter("world_frame", "odom");
  node->declare_parameter("battery_k_move", 0.0);
  node->declare_parameter("battery_k_idle", 0.0);
  node->declare_parameter("mode", "ibvs");
  node->declare_parameter("approach_action", "approach_object");
  node->declare_parameter("tree", ament_index_cpp::get_package_share_directory("dashgo_nav") +
    "/behavior_trees/find_and_reach.xml");
  node->declare_parameter("timeout", 0.0);   // > 0: give up after this [s]

  auto c = std::make_shared<Context>();
  c->node = node;
  c->tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  c->tfl = std::make_shared<tf2_ros::TransformListener>(*c->tf);
  c->follow = rclcpp_action::create_client<FollowPathAction>(node, "follow_path");
  c->cmd = node->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
  c->battery_pub = node->create_publisher<std_msgs::msg::Float32>("battery_level", 10);
  auto obj_sub = node->create_subscription<dashgo_interfaces::msg::ObjectEstimate>(
    "object_estimate", 10, [c](dashgo_interfaces::msg::ObjectEstimate::SharedPtr m) {
      const rclcpp::Time t = c->node->now();
      if (!m->valid) {return;}
      // a gap of more than 0.5 s starts a new sighting
      if (c->object_update.nanoseconds() == 0 || (t - c->object_update).seconds() > 0.5) {
        c->seen_since = t;
      }
      c->object_update = t;
    });

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<GetWaypoint>("GetWaypoint");
  factory.registerNodeType<FollowPathBT>("FollowPath");
  factory.registerNodeType<SkipWaypoint>("SkipWaypoint");
  factory.registerNodeType<LookAround>("LookAround");
  factory.registerNodeType<ObjectSeen>("ObjectSeen");
  factory.registerNodeType<ApproachObjectBT>("ApproachObject");
  auto bb = BT::Blackboard::create();
  bb->set("ctx", c);
  bb->set("mode", node->get_parameter("mode").as_string());
  auto tree = factory.createTreeFromFile(node->get_parameter("tree").as_string(), bb);
  BT::StdCoutLogger logger(tree);

  const auto t_wait = node->now();
  while (rclcpp::ok() && (node->now() - t_wait).seconds() < 30.0 &&
    (!c->follow->action_server_is_ready() || !lookup_pose(*c->tf, "odom", "base_link")))
  {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  const double timeout = node->get_parameter("timeout").as_double();
  const rclcpp::Time t0 = node->now();
  double found = -1.0;
  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  rclcpp::Rate rate(10);
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    status = tree.tickOnce();
    if (found < 0.0 && c->object_update.nanoseconds() > 0) {found = (node->now() - t0).seconds();}
    if (status != BT::NodeStatus::RUNNING) {break;}
    if (timeout > 0.0 && (node->now() - t0).seconds() > timeout) {break;}
    rate.sleep();
  }
  RCLCPP_INFO(node->get_logger(),
    "RESULT servo: %s, first seen at %.1f s, finished at %.1f s, approach attempts %d, waypoints %d",
    status == BT::NodeStatus::SUCCESS ? "REACHED" : "NOT reached", found,
    (node->now() - t0).seconds(), ApproachObjectBT::attempts, c->visited);
  tree.haltTree();
  rclcpp::shutdown();
  return status == BT::NodeStatus::SUCCESS ? 0 : 1;
}
