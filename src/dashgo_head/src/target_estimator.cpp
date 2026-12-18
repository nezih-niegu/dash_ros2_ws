// Project 3: estimate where the target is AND how fast it moves.
//
// Measurement: the bearing (pan, tilt) of each detection, computed with the camera pose at the
// capture time (tf2 lookup at header.stamp). Model: constant velocity per axis,
//     x = [pan, pan_rate, tilt, tilt_rate],  F = blockdiag(cv_F(dt), cv_F(dt))
//     Q = blockdiag(cv_Q(dt, q), cv_Q(dt, q)),  H selects pan and tilt,
//     R = sigma^2 I with sigma = pixel_noise / fx  [rad]
// Each update is gated with the NIS: chi-square(2 dof) > 11.8 (99.7 %) is rejected as an outlier.
// Output: dashgo_interfaces/TargetEstimate stamped with the capture time of the last update.
#include <cmath>
#include <memory>
#include <string>

#include "dashgo_ctrl_lib/kalman.hpp"
#include "dashgo_head/bearing.hpp"
#include "dashgo_interfaces/msg/target_estimate.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d.hpp"

namespace dashgo_head
{

class TargetEstimator : public rclcpp::Node
{
public:
  TargetEstimator()
  : Node("target_estimator")
  {
    q_ = declare_parameter("process_noise", 0.5);        // [rad^2/s^3]
    sigma_px_ = declare_parameter("pixel_noise", 1.5);   // [px]
    gate_ = declare_parameter("nis_gate", 11.8);
    timeout_ = declare_parameter("timeout", 1.0);
    k_.fx = declare_parameter("fx", 554.26);
    k_.fy = declare_parameter("fy", 554.26);
    k_.cx = declare_parameter("width", 640.0) / 2.0;
    k_.cy = declare_parameter("height", 480.0) / 2.0;
    base_frame_ = declare_parameter("base_frame", std::string("head_base"));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    pub_ = create_publisher<dashgo_interfaces::msg::TargetEstimate>("target_estimate", 10);
    sub_ = create_subscription<vision_msgs::msg::Detection2D>(
      "detection", rclcpp::SensorDataQoS(),
      std::bind(&TargetEstimator::on_detection, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
        if (kf_.initialised() && (now() - last_stamp_).seconds() > timeout_) {
          kf_ = dashgo_ctrl::Kalman<4, 2>();   // lost: start again on the next detection
          RCLCPP_INFO(get_logger(), "target lost, filter reset");
        }
      });
  }

private:
  void on_detection(vision_msgs::msg::Detection2D::SharedPtr d)
  {
    const rclcpp::Time stamp(d->header.stamp);
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(base_frame_, d->header.frame_id, stamp,
          rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", ex.what());
      return;
    }
    const auto & q = tf.transform.rotation;
    const Bearing b = pixel_to_bearing(
      d->bbox.center.position.x, d->bbox.center.position.y, k_,
      Eigen::Quaterniond(q.w, q.x, q.y, q.z));
    Eigen::Vector2d z(b.pan, b.tilt);

    const double sigma = sigma_px_ / k_.fx;
    Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * sigma * sigma;
    Eigen::Matrix<double, 2, 4> H = Eigen::Matrix<double, 2, 4>::Zero();
    H(0, 0) = 1.0;
    H(1, 2) = 1.0;

    if (!kf_.initialised()) {
      Eigen::Vector4d x0(z(0), 0.0, z(1), 0.0);
      Eigen::Vector4d p0(sigma * sigma, 1.0, sigma * sigma, 1.0);
      kf_.init(x0, p0.asDiagonal());
      last_stamp_ = stamp;
      return;
    }
    const double dt = (stamp - last_stamp_).seconds();
    if (dt <= 0.0) {
      return;   // out of order or duplicate: never predict backwards
    }
    // TODO(student) [P3]: write this part, the tests tell you what it must do
    auto candidate = kf_; const double nis = 0.0; (void)z; (void)H; (void)R;
    last_stamp_ = stamp;
    if (nis > gate_) {
      ++rejected_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "NIS %.1f > %.1f: detection rejected (%d so far)", nis, gate_, rejected_);
      // keep the prediction, drop the measurement
      Eigen::Matrix4d F2 = Eigen::Matrix4d::Identity();
      F2(0, 1) = F2(2, 3) = dt;
      Eigen::Matrix4d Q2 = Eigen::Matrix4d::Zero();
      Q2.block<2, 2>(0, 0) = dashgo_ctrl::cv_Q(dt, q_);
      Q2.block<2, 2>(2, 2) = dashgo_ctrl::cv_Q(dt, q_);
      kf_.predict(F2, Q2);
      return;
    }
    kf_ = candidate;

    dashgo_interfaces::msg::TargetEstimate m;
    m.header.stamp = d->header.stamp;
    m.header.frame_id = base_frame_;
    m.valid = true;
    m.pan = kf_.x()(0);
    m.pan_rate = kf_.x()(1);
    m.tilt = kf_.x()(2);
    m.tilt_rate = kf_.x()(3);
    for (int i = 0; i < 4; ++i) {
      for (int j = 0; j < 4; ++j) {
        m.covariance[i * 4 + j] = kf_.P()(i, j);
      }
    }
    m.nis = nis;
    pub_->publish(m);
  }

  dashgo_ctrl::Kalman<4, 2> kf_;
  Intrinsics k_;
  double q_, sigma_px_, gate_, timeout_;
  int rejected_{0};
  std::string base_frame_;
  rclcpp::Time last_stamp_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<dashgo_interfaces::msg::TargetEstimate>::SharedPtr pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2D>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace dashgo_head

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dashgo_head::TargetEstimator>());
  rclcpp::shutdown();
  return 0;
}
