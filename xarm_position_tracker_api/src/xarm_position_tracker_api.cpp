#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <xarm_msgs/msg/move_velocity.hpp>
#include <xarm_msgs/msg/robot_msg.hpp>

class XarmPositionTrackerApi : public rclcpp::Node
{
public:
  XarmPositionTrackerApi()
  : Node("xarm_position_tracker_api")
  {
    kp_ = declare_parameter<double>("Kp", 1.0);
    q_w_ = declare_parameter<double>("q_w", 0.0);
    q_x_ = declare_parameter<double>("q_x", 1.0);
    q_y_ = declare_parameter<double>("q_y", 0.0);
    q_z_ = declare_parameter<double>("q_z", 0.0);
    target_y_flip_ = declare_parameter<bool>("target_y_flip", false);
    target_y_offset_ = declare_parameter<double>("target_y_offset", 0.0);
    target_z_offset_ = declare_parameter<double>("target_z_offset", 0.0);

    // Keep the same fixed-orientation convention as move_cont_cart_vel.cpp.
    tcp_orientation_ref_.setValue(q_w_, q_x_, q_y_, q_z_);
    if (tcp_orientation_ref_.length2() == 0.0) {
      RCLCPP_WARN(get_logger(), "The target orientation is zero; using the identity quaternion");
      tcp_orientation_ref_.setValue(1.0, 0.0, 0.0, 0.0);
    } else {
      tcp_orientation_ref_.normalize();
    }

    velocity_publisher_ = create_publisher<xarm_msgs::msg::MoveVelocity>(
      "/xarm/vc_set_cartesian_velocity", 10);

    robot_states_subscription_ = create_subscription<xarm_msgs::msg::RobotMsg>(
      "/xarm/robot_states", 10,
      std::bind(&XarmPositionTrackerApi::robot_states_callback, this, std::placeholders::_1));

    target_pose_subscription_ = create_subscription<geometry_msgs::msg::Pose>(
      "/target_pose", 10,
      std::bind(&XarmPositionTrackerApi::target_pose_callback, this, std::placeholders::_1));

  }

private:
  void robot_states_callback(const xarm_msgs::msg::RobotMsg::SharedPtr msg)
  {
    if (msg->pose.size() < 6) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "robot_states.pose must contain at least 6 values");
      return;
    }
    
    constexpr double MillimetreToMeter = 1.0 / 1000.0;
    tcp_position_.setValue(
      msg->pose[0] * MillimetreToMeter,
      msg->pose[1] * MillimetreToMeter,
      msg->pose[2] * MillimetreToMeter);
    tcp_orientation_.setRPY(msg->pose[3], msg->pose[4], msg->pose[5]);
    received_robot_state_ = true;
  }

  void target_pose_callback(const geometry_msgs::msg::Pose::SharedPtr msg)
  {
    const double target_y =
      (target_y_flip_ ? -msg->position.y : msg->position.y) + target_y_offset_;
    tcp_position_ref_.setValue(
      msg->position.x,
      target_y,
      msg->position.z + target_z_offset_);

    if (!received_robot_state_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "A target_pose was received before robot_states; velocity was not published");
      return;
    }

    publish_velocity();
  }

  void publish_velocity()
  {
    const tf2::Vector3 tcp_velocity = tcp_position_ref_ - tcp_position_;

    tf2::Quaternion orientation_error = tcp_orientation_ref_ * tcp_orientation_.inverse();
    orientation_error.normalize();

    // q and -q represent the same orientation. Use the shorter rotation.
    if (orientation_error.getW() < 0.0) {
      orientation_error = tf2::Quaternion(
        -orientation_error.getX(), -orientation_error.getY(),
        -orientation_error.getZ(), -orientation_error.getW());
    }

    const double half_angle_cosine = std::clamp(orientation_error.getW(), -1.0, 1.0);
    const double angular_error = 2.0 * std::acos(half_angle_cosine);
    tf2::Vector3 angular_velocity(0.0, 0.0, 0.0);
    const double half_angle_sine = std::sin(angular_error / 2.0);
    if (angular_error > 1e-6 && std::abs(half_angle_sine) > 1e-9) {
      angular_velocity.setValue(
        orientation_error.getX() / half_angle_sine * angular_error,
        orientation_error.getY() / half_angle_sine * angular_error,
        orientation_error.getZ() / half_angle_sine * angular_error);
    }

    xarm_msgs::msg::MoveVelocity command;
    const double MeterToMillimetre = 1000.0;
    command.speeds.resize(6);
    command.speeds[0] = kp_ * tcp_velocity.getX() * MeterToMillimetre;
    command.speeds[1] = kp_ * tcp_velocity.getY() * MeterToMillimetre;
    command.speeds[2] = kp_ * tcp_velocity.getZ() * MeterToMillimetre;
    command.speeds[3] = kp_ * angular_velocity.getX();
    command.speeds[4] = kp_ * angular_velocity.getY();
    command.speeds[5] = kp_ * angular_velocity.getZ();
    command.duration = 0.5;
    velocity_publisher_->publish(command);
  }

  rclcpp::Publisher<xarm_msgs::msg::MoveVelocity>::SharedPtr velocity_publisher_;
  rclcpp::Subscription<xarm_msgs::msg::RobotMsg>::SharedPtr robot_states_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr target_pose_subscription_;

  tf2::Vector3 tcp_position_ref_;
  tf2::Vector3 tcp_position_;
  tf2::Quaternion tcp_orientation_ref_;
  tf2::Quaternion tcp_orientation_;

  bool received_robot_state_ = false;
  double kp_;
  double q_w_;
  double q_x_;
  double q_y_;
  double q_z_;
  bool target_y_flip_;
  double target_y_offset_;
  double target_z_offset_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<XarmPositionTrackerApi>());
  rclcpp::shutdown();
  return 0;
}
