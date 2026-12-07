#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "robot/app/robot_factory.hpp"
#include "robot/config/encoder_config.hpp"
#include "robot/drivers/lm393_encoder.hpp"
#include "robot/drivers/mpu9250_imu.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "utils/clock.hpp"

class DriveController : public rclcpp::Node
{
public:
  explicit DriveController(robot::app::Robot &robot)
      : Node("drive_controller"), robot_(robot),
        wheel_separation_m_(declare_parameter<double>("wheel_separation", 0.98))
  {
    if (!std::isfinite(wheel_separation_m_) || wheel_separation_m_ <= 0.0)
    {
      throw std::invalid_argument("wheel_separation must be a finite positive value");
    }

    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&DriveController::cmd_vel_callback, this, std::placeholders::_1));

    odometry_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
      "/imu/data_raw", rclcpp::SensorDataQoS());

    RCLCPP_INFO(
      this->get_logger(),
      "Real sensors active; actuator outputs are unconfigured and /cmd_vel is ignored.");

    update_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&DriveController::update_robot, this));
  }

private:
  void update_robot()
  {
    if (auto result = robot_.spin_once(); !result)
    {
      RCLCPP_ERROR(this->get_logger(), "Robot update failed: %s", result.error().message.c_str());
      update_timer_->cancel();
      rclcpp::shutdown();
      return;
    }

    publish_sensor_data();
  }

  void publish_sensor_data()
  {
    const auto &state = robot_.state();
    // Sensor timestamps are monotonic and have no ROS-time epoch mapping.
    const auto stamp = now();

    nav_msgs::msg::Odometry odometry_message;
    odometry_message.header.stamp = stamp;
    odometry_message.header.frame_id = "odom";
    odometry_message.child_frame_id = "base_footprint";

    const auto &odometry = state.odometry;
    if (!has_previous_odometry_sample_)
    {
      previous_left_distance_m_ = odometry.left_distance_m;
      previous_right_distance_m_ = odometry.right_distance_m;
      has_previous_odometry_sample_ = true;
    }
    else
    {
      const double left_delta_m = odometry.left_distance_m - previous_left_distance_m_;
      const double right_delta_m = odometry.right_distance_m - previous_right_distance_m_;
      const double distance_m = (left_delta_m + right_delta_m) * 0.5;
      const double yaw_delta =
        (right_delta_m - left_delta_m) / wheel_separation_m_;
      const double midpoint_yaw = yaw_rad_ + yaw_delta * 0.5;

      x_m_ += distance_m * std::cos(midpoint_yaw);
      y_m_ += distance_m * std::sin(midpoint_yaw);
      yaw_rad_ = std::remainder(yaw_rad_ + yaw_delta, 2.0 * std::numbers::pi);

      previous_left_distance_m_ = odometry.left_distance_m;
      previous_right_distance_m_ = odometry.right_distance_m;
    }

    odometry_message.pose.pose.position.x = x_m_;
    odometry_message.pose.pose.position.y = y_m_;
    odometry_message.pose.pose.orientation.z = std::sin(yaw_rad_ * 0.5);
    odometry_message.pose.pose.orientation.w = std::cos(yaw_rad_ * 0.5);
    odometry_message.twist.twist.linear.x =
      (odometry.left_velocity_mps + odometry.right_velocity_mps) * 0.5;
    odometry_message.twist.twist.angular.z =
      (odometry.right_velocity_mps - odometry.left_velocity_mps) / wheel_separation_m_;
    odometry_publisher_->publish(odometry_message);

    sensor_msgs::msg::Imu imu_message;
    imu_message.header.stamp = stamp;
    imu_message.header.frame_id = "base_link";
    imu_message.orientation_covariance[0] = -1.0;
    imu_message.angular_velocity.x = state.imu.gyro.x;
    imu_message.angular_velocity.y = state.imu.gyro.y;
    imu_message.angular_velocity.z = state.imu.gyro.z;
    imu_message.linear_acceleration.x = state.imu.accel.x;
    imu_message.linear_acceleration.y = state.imu.accel.y;
    imu_message.linear_acceleration.z = state.imu.accel.z;
    imu_publisher_->publish(imu_message);
  }

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) const
  {
    (void)msg;
    RCLCPP_DEBUG(this->get_logger(), "Ignoring /cmd_vel because actuator outputs are unconfigured.");
  }

  robot::app::Robot &robot_;
  const double wheel_separation_m_;
  bool has_previous_odometry_sample_{false};
  double previous_left_distance_m_{0.0};
  double previous_right_distance_m_{0.0};
  double x_m_{0.0};
  double y_m_{0.0};
  double yaw_rad_{0.0};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::TimerBase::SharedPtr update_timer_;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);

  utils::Clock clock;
  const robot::drivers::Config imu_config{
      .i2c_bus = 1,
      .mpu_addr = 0x68,
      .use_internal_ak8963 = false};
  const robot::config::EncoderConfig left_encoder_config{
      .line_name = "left_encoder",
      .line = 18};
  const robot::config::EncoderConfig right_encoder_config{
      .line_name = "right_encoder",
      .line = 17};

  robot::app::Hardware hardware{
      .imu = std::make_unique<robot::drivers::Mpu9250Imu>(clock, imu_config),
      .left_encoder = std::make_unique<robot::drivers::Lm393Encoder>(left_encoder_config),
      .right_encoder = std::make_unique<robot::drivers::Lm393Encoder>(right_encoder_config),
      .rear_motor = nullptr,
      .front_motor = nullptr};

  auto robot_result = robot::app::make_robot_with_hardware(std::move(hardware));
  if (!robot_result)
  {
    std::fprintf(stderr, "Failed to initialize robot: %s\n", robot_result.error().message.c_str());
    rclcpp::shutdown();
    return 1;
  }

  auto robot = std::move(*robot_result);
  rclcpp::spin(std::make_shared<DriveController>(*robot));
  rclcpp::shutdown();

  if (auto result = robot->shutdown(); !result)
  {
    std::fprintf(stderr, "Failed to stop motor outputs: %s\n", result.error().message.c_str());
    return 1;
  }
  return 0;
}
