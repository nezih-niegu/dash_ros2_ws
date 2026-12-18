// Capstone (P8): where is the object on the floor?
//
// For every detection (stamped at capture time):
//   1. tf2: pose of camera_optical_frame in odom AT THE STAMP (P4)
//   2. ray in the optical frame ((u - cx)/fx, (v - cy)/fy, 1), rotated into odom
//   3. a measurement of the object's position, by one of
//        ground : the ray meets the plane z = radius (the ball lies on the floor)
//        size   : depth Z = 2 f r / size along the optical axis (pinhole), point = o + Z d
//        fused  : both, as two Kalman updates
//   4. a static Kalman filter on [x, y] (F = I, tiny Q), each update gated with the NIS
// Measurement covariances (P3 consistency matters here too):
//   ground: radial (rho^2 + h^2)/h * sigma, lateral sqrt(rho^2 + h^2) * sigma, sigma = pixel_noise/fx
//   size  : radial  Z * size_noise,          lateral the same as ground
// The estimate survives occlusions: the object does not move.
#include <cmath>
#include <memory>
#include <string>

#include "dashgo_ctrl_lib/kalman.hpp"
#include "dashgo_ctrl_lib/visual_servo.hpp"
#include "dashgo_interfaces/msg/object_estimate.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "vision_msgs/msg/detection2_d.hpp"

namespace dashgo_head
{

class ObjectLocalizer : public rclcpp::Node
{
public:
  ObjectLocalizer()
  : Node("object_localizer")
  {
    method_ = declare_parameter("method", std::string("ground"));
    world_ = declare_parameter("world_frame", std::string("odom"));
    base_ = declare_parameter("base_frame", std::string("base_link"));
    radius_ = declare_parameter("object_radius", 0.08);
    fx_ = declare_parameter("fx", 554.26);
    fy_ = declare_parameter("fy", 554.26);
    cx_ = declare_parameter("width", 640.0) / 2.0;
    cy_ = declare_parameter("height", 480.0) / 2.0;
    sigma_px_ = declare_parameter("pixel_noise", 2.0);
    size_noise_ = declare_parameter("size_noise", 0.05);
    q_ = declare_parameter("process_noise", 1e-3);      // [m^2/s] the object may be nudged
    max_rejections_ = declare_parameter("max_consecutive_rejections", 10);
    gate_ = declare_parameter("nis_gate", 13.8);         // chi-square 2 dof, 99.9 %

    tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tfl_ = std::make_shared<tf2_ros::TransformListener>(*tf_);
    pub_ = create_publisher<dashgo_interfaces::msg::ObjectEstimate>("object_estimate", 10);
    point_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("object_point", 10);
    sub_ = create_subscription<vision_msgs::msg::Detection2D>(
      "detection", rclcpp::SensorDataQoS(),
      std::bind(&ObjectLocalizer::on_detection, this, std::placeholders::_1));
  }

private:
  void on_detection(vision_msgs::msg::Detection2D::SharedPtr d)
  {
    const rclcpp::Time stamp(d->header.stamp);
    geometry_msgs::msg::TransformStamped tc, tb;
    try {
      tc = tf_->lookupTransform(world_, d->header.frame_id, stamp, rclcpp::Duration::from_seconds(0.05));
      tb = tf_->lookupTransform(world_, base_, stamp, rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what());
      return;
    }
    const auto & q = tc.transform.rotation;
    const Eigen::Quaterniond R(q.w, q.x, q.y, q.z);
    const Eigen::Vector3d o(tc.transform.translation.x, tc.transform.translation.y,
      tc.transform.translation.z);
    const Eigen::Vector3d ray_opt((d->bbox.center.position.x - cx_) / fx_,
      (d->bbox.center.position.y - cy_) / fy_, 1.0);
    const Eigen::Vector3d dir = R * ray_opt;
    const double h = o.z() - radius_;               // camera height above the ball's centre
    const double sigma = sigma_px_ / fx_;

    std::vector<std::pair<Eigen::Vector2d, Eigen::Matrix2d>> meas;
    // TODO(student) [P8]: write this part, the tests tell you what it must do
    (void)dir; (void)h; (void)sigma;  // TODO: measurements from the ground plane and/or the size
    if (meas.empty()) {return;}

    const Eigen::Matrix2d H = Eigen::Matrix2d::Identity();
    for (const auto & [z, Rz] : meas) {
      if (!kf_.initialised()) {
        kf_.init(z, Rz);
        last_ = stamp;
        ++updates_;
        continue;
      }
      const double dt = std::max(0.0, (stamp - last_).seconds());
      auto cand = kf_;
      cand.predict(Eigen::Matrix2d::Identity(), Eigen::Matrix2d::Identity() * q_ * dt);
      const double nis = cand.update(z, H, Rz);
      last_ = stamp;
      if (nis > gate_) {
        ++rejected_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "NIS %.1f: rejected (%d)", nis, rejected_);
        // a streak of rejections means the ESTIMATE is wrong, not the measurements:
        // an over-confident filter would otherwise ignore good data for ever
        if (++streak_ > max_rejections_) {
          kf_.init(z, Rz);
          streak_ = 0;
          ++reinits_;
          RCLCPP_WARN(get_logger(), "%d rejections in a row: re-initialised (%d)", max_rejections_, reinits_);
        }
        continue;
      }
      streak_ = 0;
      kf_ = cand;
      ++updates_;
    }

    dashgo_interfaces::msg::ObjectEstimate m;
    m.header.stamp = d->header.stamp;
    m.header.frame_id = world_;
    m.valid = true;
    m.x = kf_.x()(0);
    m.y = kf_.x()(1);
    m.covariance = {kf_.P()(0, 0), kf_.P()(0, 1), kf_.P()(1, 0), kf_.P()(1, 1)};
    const double bx = tb.transform.translation.x, by = tb.transform.translation.y;
    const auto & qb = tb.transform.rotation;
    const double yaw = std::atan2(2.0 * (qb.w * qb.z + qb.x * qb.y), 1.0 - 2.0 * (qb.y * qb.y + qb.z * qb.z));
    m.range = std::hypot(m.x - bx, m.y - by);
    m.bearing = std::atan2(std::sin(std::atan2(m.y - by, m.x - bx) - yaw),
        std::cos(std::atan2(m.y - by, m.x - bx) - yaw));
    m.updates = updates_;
    pub_->publish(m);
    geometry_msgs::msg::PointStamped pt;
    pt.header = m.header;
    pt.point.x = m.x;
    pt.point.y = m.y;
    pt.point.z = radius_;
    point_pub_->publish(pt);
  }

  std::string method_, world_, base_;
  double radius_, fx_, fy_, cx_, cy_, sigma_px_, size_noise_, q_, gate_;
  dashgo_ctrl::Kalman<2, 2> kf_;
  rclcpp::Time last_;
  uint32_t updates_{0};
  int rejected_{0}, streak_{0}, reinits_{0};
  int64_t max_rejections_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<tf2_ros::TransformListener> tfl_;
  rclcpp::Publisher<dashgo_interfaces::msg::ObjectEstimate>::SharedPtr pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr point_pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection2D>::SharedPtr sub_;
};

}  // namespace dashgo_head

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dashgo_head::ObjectLocalizer>());
  rclcpp::shutdown();
  return 0;
}
