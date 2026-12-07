#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ros_robot_controller_msgs/msg/servo_position.hpp"
#include "ros_robot_controller_msgs/msg/servos_position.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

using namespace std::chrono_literals;

namespace
{
// HiWonder bus servos map 0-1000 pulses across 240 degrees (4*pi/3 radians)
constexpr double kTwoFortyDegRad = 240.0 * M_PI / 180.0;
constexpr double kPulsesPerRadian = 1000.0 / kTwoFortyDegRad;

struct JointConfig
{
  uint8_t id;
  double direction;
  int64_t center;
};
}  // namespace

class JointController : public rclcpp::Node
{
public:
  JointController()
  : Node("joint_controller")
  {
    this->declare_parameter<bool>("wait_for_controller_service", true);
    this->declare_parameter<std::vector<std::string>>(
      "joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "r_joint"});
    this->declare_parameter<std::vector<int64_t>>("servo_ids", {1, 2, 3, 4, 5, 10});
    this->declare_parameter<std::vector<double>>("directions", {1.0, 1.0, 1.0, 1.0, 1.0, 1.0});
    this->declare_parameter<std::vector<int64_t>>(
      "center_pulses", {500, 500, 500, 500, 500, 500});
    this->declare_parameter<double>("min_duration", 0.05);

    const auto joint_names = this->get_parameter("joint_names").as_string_array();
    const auto servo_ids = this->get_parameter("servo_ids").as_integer_array();
    const auto directions = this->get_parameter("directions").as_double_array();
    const auto center_pulses = this->get_parameter("center_pulses").as_integer_array();
    min_duration_ = this->get_parameter("min_duration").as_double();

    if (joint_names.size() != servo_ids.size() ||
      joint_names.size() != directions.size() ||
      joint_names.size() != center_pulses.size())
    {
      throw std::invalid_argument(
              "joint_names, servo_ids, directions, and center_pulses must have equal length.");
    }

    for (size_t i = 0; i < joint_names.size(); ++i) {
      joint_map_[joint_names[i]] = JointConfig{
        static_cast<uint8_t>(servo_ids[i]),
        directions[i],
        center_pulses[i]
      };
    }

    servo_pub_ = this->create_publisher<ros_robot_controller_msgs::msg::ServosPosition>(
      "/ros_robot_controller/bus_servo/set_position", 10);

    if (this->get_parameter("wait_for_controller_service").as_bool()) {
      init_client_ = this->create_client<std_srvs::srv::Trigger>(
        "/ros_robot_controller/init_finish");
      RCLCPP_INFO(this->get_logger(), "Waiting for /ros_robot_controller/init_finish service...");
      while (rclcpp::ok() && !init_client_->wait_for_service(1s)) {
        RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "Still waiting for /ros_robot_controller/init_finish...");
      }
    }

    trajectory_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "/arm_controller/joint_trajectory", 10,
      std::bind(&JointController::trajectoryCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "JetArm joint_controller adapter initialized.");
  }

private:
  uint16_t radToPulse(const std::string & joint_name, double angle_rad) const
  {
    const auto & cfg = joint_map_.at(joint_name);
    const double raw_pulse =
      static_cast<double>(cfg.center) + (angle_rad * cfg.direction * kPulsesPerRadian);
    const long rounded = std::lround(raw_pulse);
    return static_cast<uint16_t>(std::clamp<long>(rounded, 0L, 1000L));
  }

  void cancelPendingTimers()
  {
    for (auto & timer : active_timers_) {
      if (timer) {
        timer->cancel();
      }
    }
    active_timers_.clear();
  }

  void trajectoryCallback(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
  {
    if (msg->points.empty()) {
      RCLCPP_WARN(this->get_logger(), "Received empty JointTrajectory; ignoring.");
      return;
    }

    cancelPendingTimers();

    double prev_time_sec = 0.0;
    for (size_t idx = 0; idx < msg->points.size(); ++idx) {
      const auto & point = msg->points[idx];
      const double time_from_start =
        static_cast<double>(point.time_from_start.sec) +
        static_cast<double>(point.time_from_start.nanosec) * 1e-9;

      const double segment_duration = std::max(min_duration_, time_from_start - prev_time_sec);

      ros_robot_controller_msgs::msg::ServosPosition out_msg;
      out_msg.duration = segment_duration;

      for (size_t j_idx = 0; j_idx < msg->joint_names.size(); ++j_idx) {
        const auto & joint_name = msg->joint_names[j_idx];
        if (joint_map_.find(joint_name) == joint_map_.end()) {
          continue;
        }
        if (j_idx >= point.positions.size()) {
          continue;
        }

        ros_robot_controller_msgs::msg::ServoPosition sp;
        sp.id = joint_map_.at(joint_name).id;
        sp.position = radToPulse(joint_name, point.positions[j_idx]);
        out_msg.position.push_back(sp);
      }

      if (out_msg.position.empty()) {
        RCLCPP_WARN(this->get_logger(), "No mapped joints found in waypoint %zu.", idx);
        continue;
      }

      if (prev_time_sec <= 0.0) {
        servo_pub_->publish(out_msg);
      } else {
        auto delay = std::chrono::duration<double>(prev_time_sec);
        auto timer_holder = std::make_shared<rclcpp::TimerBase::SharedPtr>();

        *timer_holder = this->create_wall_timer(
          std::chrono::duration_cast<std::chrono::nanoseconds>(delay),
          [this, out_msg, timer_holder]() {
            servo_pub_->publish(out_msg);
            if (*timer_holder) {
              (*timer_holder)->cancel();
            }
          });

        active_timers_.push_back(*timer_holder);
      }

      prev_time_sec = time_from_start;
    }
  }

  double min_duration_{0.05};
  std::unordered_map<std::string, JointConfig> joint_map_;
  std::vector<rclcpp::TimerBase::SharedPtr> active_timers_;

  rclcpp::Publisher<ros_robot_controller_msgs::msg::ServosPosition>::SharedPtr servo_pub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr init_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<JointController>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
