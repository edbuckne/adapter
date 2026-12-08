#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "ros_robot_controller_msgs/msg/servo_position.hpp"
#include "ros_robot_controller_msgs/msg/servos_position.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

class GripperTrajectoryBridge : public rclcpp::Node {
public:
  GripperTrajectoryBridge() : Node("gripper_trajectory_bridge") {
    // Optional parameter if your URDF/MoveIt uses a specific gripper joint name
    this->declare_parameter<std::string>("gripper_joint_name", "");
    gripper_joint_name_ = this->get_parameter("gripper_joint_name").as_string();

    publisher_ = this->create_publisher<ros_robot_controller_msgs::msg::ServosPosition>(
        "/ros_robot_controller/bus_servo/set_position", 10);

    subscription_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        "/gripper_controller/joint_trajectory", 10,
        std::bind(&GripperTrajectoryBridge::trajectory_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Gripper Trajectory Bridge started.");
  }

private:
  void trajectory_callback(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
    if (msg->points.empty()) {
      RCLCPP_WARN(this->get_logger(), "Received empty JointTrajectory message.");
      return;
    }

    // Determine which index in the joint array corresponds to the gripper
    size_t joint_idx = 0;
    if (!gripper_joint_name_.empty() && !msg->joint_names.empty()) {
      auto it = std::find(msg->joint_names.begin(), msg->joint_names.end(), gripper_joint_name_);
      if (it == msg->joint_names.end()) {
        RCLCPP_WARN(this->get_logger(), "Joint '%s' not found in trajectory.",
                    gripper_joint_name_.c_str());
        return;
      }
      joint_idx = static_cast<size_t>(std::distance(msg->joint_names.begin(), it));
    }

    // Use the final point in the trajectory as the target state
    const auto &target_point = msg->points.back();
    if (target_point.positions.size() <= joint_idx) {
      RCLCPP_WARN(this->get_logger(), "Trajectory point missing position data for index %zu.",
                  joint_idx);
      return;
    }

    // 1. Extract angle theta_10 (in radians) and apply conversion formula:
    //    p_10 = 700 + (1000 * 180) / (240 * pi) * theta_10
    const double theta_10 = target_point.positions[joint_idx];
    const double raw_pulse = (700 - 500 * theta_10);

    // 2. Round and clamp to valid HiWonder bus servo pulse range [0, 1000]
    const double clamped_pulse = std::clamp(std::round(raw_pulse), 0.0, 1000.0);

    // 3. Calculate duration in seconds from time_from_start (fallback to 0.5s if zero)
    double duration_sec = static_cast<double>(target_point.time_from_start.sec) +
                          static_cast<double>(target_point.time_from_start.nanosec) * 1e-9;
    if (duration_sec <= 0.0) {
      duration_sec = 0.5;
    }

    // 4. Construct and publish ServosPosition message for Servo ID 10
    ros_robot_controller_msgs::msg::ServoPosition servo_pos;
    servo_pos.id = 10;
    servo_pos.position = static_cast<uint16_t>(clamped_pulse);

    ros_robot_controller_msgs::msg::ServosPosition out_msg;
    out_msg.duration = duration_sec;
    out_msg.position.push_back(servo_pos);

    publisher_->publish(out_msg);
  }

  std::string gripper_joint_name_;
  rclcpp::Publisher<ros_robot_controller_msgs::msg::ServosPosition>::SharedPtr publisher_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr subscription_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GripperTrajectoryBridge>());
  rclcpp::shutdown();
  return 0;
}
