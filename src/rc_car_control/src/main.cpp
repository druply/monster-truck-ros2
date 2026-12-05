#include <chrono>
#include <cstdio>
#include <functional>
#include <memory>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "robot/app/robot_factory.hpp"
#include "mocks/mock_encoder.hpp"
#include "mocks/mock_imu.hpp"
#include "mocks/mock_pwm.hpp"

class DriveController : public rclcpp::Node
{
public:
  explicit DriveController(robot::app::Robot &robot)
      : Node("drive_controller"), robot_(robot)
  {
    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&DriveController::cmd_vel_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "RC Car Drive Controller started. Listening on /cmd_vel...");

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
    }
  }

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) const
  {
    double throttle = msg->linear.x;  // Forward/Reverse speed (m/s)
    double steering = msg->angular.z; // Steering rate (rad/s)

    RCLCPP_INFO(this->get_logger(), "Throttle: %.2f | Steering: %.2f", throttle, steering);
  }

  robot::app::Robot &robot_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr update_timer_;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);

  robot::app::Hardware hardware{
      .imu = std::make_unique<MockImu>(),
      .left_encoder = std::make_unique<MockEncoder>(),
      .right_encoder = std::make_unique<MockEncoder>(),
      .rear_motor = std::make_unique<MockPWM>(),
      .front_motor = std::make_unique<MockPWM>()};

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
