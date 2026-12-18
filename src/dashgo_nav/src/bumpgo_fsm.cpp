// Project 6 (part A): bump-and-go as a hybrid automaton.
//
//   variant:=book    the book's FSM: one beam straight ahead, one threshold (1.0 m),
//                    back 2 s, turn 2 s at 0.3 rad/s ("hope it is 0.6 rad")
//   variant:=hybrid  guard on the corridor the body sweeps (|y| < 0.30 m), hysteresis [on, off],
//                    closed-loop turn to a measured angle, towards the freer side
//
//          d_front < on                 t_state > back_time
//   FORWARD ----------------> BACK -----------------------> TURN
//      ^                                                     |
//      +------------- turn.done() (or t > 2 s in book) ------+
//   any state --(no scan for 1 s)--> STOP --(scan back)--> FORWARD
#include <memory>
#include <random>
#include <string>

#include "dashgo_ctrl_lib/hybrid.hpp"
#include "dashgo_nav/ros_helpers.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_listener.h"

namespace dashgo_nav
{

class BumpGo : public rclcpp::Node
{
public:
  enum State {FORWARD, BACK, TURN, STOP};

  BumpGo()
  : Node("bump_go"),
    near_(declare_parameter("near_on", 0.6), declare_parameter("near_off", 0.8)),
    turn_(declare_parameter("turn_gain", 2.0), declare_parameter("turn_w_max", 0.8),
      declare_parameter("turn_tolerance", 0.05), declare_parameter("turn_dwell", 0.2))
  {
    variant_ = declare_parameter("variant", "hybrid");
    base_ = declare_parameter("base_frame", "base_link");
    world_ = declare_parameter("world_frame", "odom");
    v_ = declare_parameter("speed_linear", 0.3);
    w_book_ = declare_parameter("speed_angular", 0.3);
    back_time_ = declare_parameter("back_time", 1.0);
    turn_angle_ = declare_parameter("turn_angle", 1.2);   // [rad] hybrid: measured turn
    sector_ = declare_parameter("sector_half_angle", 0.35);   // unused by hybrid: see corridor
    corridor_ = declare_parameter("corridor_half_width", 0.30);  // robot radius 0.21 + margin
    if (variant_ == "book") {   // the book's constants
      back_time_ = 2.0;
    }
    tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>("~/state", rclcpp::QoS(1).transient_local());
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr s) {scan_ = s;});
    go(FORWARD);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), std::bind(&BumpGo::cycle, this));
  }

private:
  void go(State s)
  {
    state_ = s;
    t_state_ = now();
    static const char * names[] = {"FORWARD", "BACK", "TURN", "STOP"};
    std_msgs::msg::String m;
    m.data = names[s];
    state_pub_->publish(m);
    ++transitions_;
  }

  double elapsed() {return (now() - t_state_).seconds();}

  void cycle()
  {
    if (!scan_) {return;}
    const bool scan_ok = (now() - rclcpp::Time(scan_->header.stamp)).seconds() < 1.0;
    const auto pose = lookup_pose(*tf_, world_, base_);
    const double dt = 0.05;
    double v = 0.0, w = 0.0;

    // TODO(student) [P6]: write this part, the tests tell you what it must do
    (void)pose; (void)dt; (void)scan_ok; v = v_;  // TODO: the automaton
    cmd_pub_->publish(make_cmd(now(), base_, v, w));
  }

  dashgo_ctrl::Hysteresis near_;
  dashgo_ctrl::TurnController turn_;
  std::string variant_, base_, world_;
  double v_, w_book_, back_time_, turn_angle_, sector_, corridor_;
  State state_{FORWARD};
  rclcpp::Time t_state_;
  int transitions_{0};
  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dashgo_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dashgo_nav::BumpGo>());
  rclcpp::shutdown();
  return 0;
}
