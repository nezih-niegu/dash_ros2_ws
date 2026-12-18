// Project 2 tests: the controller without a controller_manager.
// We build the interfaces ourselves, loan them to the controller, and call update() like the
// manager would, closing the loop with a "mock" joint: state(k+1) = command(k).
#include <gmock/gmock.h>

#include <memory>
#include <string>
#include <vector>

#include "dashgo_head_controller/head_tracking_controller.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "rclcpp/rclcpp.hpp"

using dashgo_head_controller::HeadTrackingController;
using dashgo_head_controller::Reference;
using hardware_interface::CommandInterface;
using hardware_interface::InterfaceDescription;
using hardware_interface::InterfaceInfo;
using hardware_interface::StateInterface;

class HeadControllerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    controller_ = std::make_unique<HeadTrackingController>();
    controller_interface::ControllerInterfaceParams p;
    p.controller_name = "head_tracking_controller";
    p.update_rate = 100;
    p.controller_manager_update_rate = 100;
    p.node_options = controller_->define_custom_node_options();
    p.node_options.parameter_overrides({{"ki", 0.0}, {"kp", 4.0}, {"feedforward", true}});
    ASSERT_EQ(controller_->init(p), controller_interface::return_type::OK);

    for (const std::string j : {"head_pan_joint", "head_tilt_joint"}) {
      InterfaceInfo info;
      info.name = "position";
      info.initial_value = "0.0";
      state_.push_back(std::make_shared<StateInterface>(InterfaceDescription(j, info)));
      cmd_.push_back(std::make_shared<CommandInterface>(InterfaceDescription(j, info)));
    }
    std::vector<hardware_interface::LoanedCommandInterface> c;
    std::vector<hardware_interface::LoanedStateInterface> s;
    for (size_t i = 0; i < 2; ++i) {
      c.emplace_back(cmd_[i], nullptr);
      s.emplace_back(state_[i], nullptr);
    }
    ASSERT_EQ(controller_->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    controller_->assign_interfaces(std::move(c), std::move(s));
    ASSERT_EQ(controller_->get_node()->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  // one manager cycle: update, then the mock hardware copies command -> state
  void cycle(double t)
  {
    ASSERT_EQ(controller_->update(rclcpp::Time(static_cast<int64_t>(t * 1e9), RCL_ROS_TIME),
      rclcpp::Duration::from_seconds(0.01)), controller_interface::return_type::OK);
    for (size_t i = 0; i < 2; ++i) {
      ASSERT_TRUE(state_[i]->set_value(cmd_[i]->get_optional().value()));
    }
  }

  double pan() {return state_[0]->get_optional().value();}

  std::unique_ptr<HeadTrackingController> controller_;
  std::vector<StateInterface::SharedPtr> state_;
  std::vector<CommandInterface::SharedPtr> cmd_;
};

TEST_F(HeadControllerTest, ClaimsPositionInterfacesOfBothJoints)
{
  const auto c = controller_->command_interface_configuration();
  EXPECT_THAT(c.names, ::testing::ElementsAre("head_pan_joint/position", "head_tilt_joint/position"));
}

TEST_F(HeadControllerTest, ReachesAFixedBearing)
{
  double t = 100.0;
  for (int k = 0; k < 300; ++k, t += 0.01) {
    controller_->set_reference({true, t, 0.5, 0.0, -0.2, 0.0});
    cycle(t);
  }
  EXPECT_NEAR(pan(), 0.5, 1e-3);
  EXPECT_NEAR(state_[1]->get_optional().value(), -0.2, 1e-3);
}

TEST_F(HeadControllerTest, FeedForwardRemovesTheRampError)
{
  double t = 100.0;
  for (int k = 0; k < 500; ++k, t += 0.01) {
    const double bearing = 0.3 * (t - 100.0);   // target moving at 0.3 rad/s
    controller_->set_reference({true, t, bearing, 0.3, 0.0, 0.0});
    cycle(t);
  }
  EXPECT_NEAR(pan(), 0.3 * (t - 0.01 - 100.0), 0.01);
}

TEST_F(HeadControllerTest, HoldsWhenTheReferenceIsStale)
{
  double t = 100.0;
  controller_->set_reference({true, t, 0.5, 0.0, 0.0, 0.0});   // one reference, then silence
  for (int k = 0; k < 60; ++k, t += 0.01) {cycle(t);}          // 0.6 s > reference_timeout
  const double held = pan();
  for (int k = 0; k < 100; ++k, t += 0.01) {cycle(t);}
  EXPECT_DOUBLE_EQ(pan(), held);   // not one more radian after the timeout
  EXPECT_LT(pan(), 0.5);
}

TEST_F(HeadControllerTest, RespectsTheJointLimits)
{
  double t = 100.0;
  for (int k = 0; k < 300; ++k, t += 0.01) {
    controller_->set_reference({true, t, 3.0, 0.0, 0.0, 0.0});
    cycle(t);
  }
  EXPECT_LE(pan(), 2.0 + 1e-9);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleMock(&argc, argv);
  rclcpp::init(argc, argv);
  const int r = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return r;
}
