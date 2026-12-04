#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

class DriveController : public rclcpp::Node
{
public:
  DriveController() : Node("drive_controller")
  {
    // Subscribe to standard velocity commands
    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&DriveController::cmd_vel_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "RC Car Drive Controller started. Listening on /cmd_vel...");
  }

private:
  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg) const
  {
    double throttle = msg->linear.x;   // Forward/Reverse speed (m/s)
    double steering = msg->angular.z;  // Steering rate (rad/s)

    // TODO: Send throttle and steering commands to your ESC and Servo
    RCLCPP_INFO(this->get_logger(), "Throttle: %.2f | Steering: %.2f", throttle, steering);
  }

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DriveController>());
  rclcpp::shutdown();
  return 0;
}
