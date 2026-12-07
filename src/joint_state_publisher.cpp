
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <ros_robot_controller_msgs/srv/get_bus_servo_state.hpp>
#include <ros_robot_controller_msgs/msg/get_bus_servo_cmd.hpp>

#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

class JetArmJointStatePublisher : public rclcpp::Node
{
public:
    using GetServoState =
        ros_robot_controller_msgs::srv::GetBusServoState;

    using GetServoCmd =
        ros_robot_controller_msgs::msg::GetBusServoCmd;

    JetArmJointStatePublisher()
        : Node("jetarm_joint_state_publisher")
    {
        // ----------------------------------
        // Parameters
        // ----------------------------------

        publish_rate_ = this->declare_parameter<double>(
            "publish_rate", 10.0);

        joint_names_ = this->declare_parameter<std::vector<std::string>>(
            "joint_names",
            {"joint1", "joint2", "joint3", "joint4", "joint5"});

        servo_ids_ = this->declare_parameter<std::vector<int64_t>>(
            "servo_ids", {1, 2, 3, 4, 5});

        // Pulse corresponding to zero radians.
        // These are initial placeholder values.
        zero_pulses_ = this->declare_parameter<std::vector<double>>(
            "zero_pulses",
            {500.0, 500.0, 500.0, 500.0, 500.0});

        // Joint direction: +1 or -1.
        directions_ = this->declare_parameter<std::vector<double>>(
            "directions",
            {1.0, 1.0, 1.0, 1.0, 1.0});

        servo_range_degrees_ = this->declare_parameter<double>(
            "servo_range_degrees", 240.0);

        // ----------------------------------
        // Validate configuration
        // ----------------------------------

        if (joint_names_.size() != 5 ||
            servo_ids_.size() != 5 ||
            zero_pulses_.size() != 5 ||
            directions_.size() != 5)
        {
            throw std::runtime_error(
                "Exactly five joints and calibration values are required.");
        }

        if (publish_rate_ <= 0.0 || servo_range_degrees_ <= 0.0)
        {
            throw std::runtime_error(
                "Publish rate and servo range must be positive.");
        }

        // Nominal radians per pulse.
        rad_per_pulse_ =
            (servo_range_degrees_ * M_PI / 180.0) / 1000.0;

        // ----------------------------------
        // Joint state publisher
        // ----------------------------------

        joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "/joint_states", 10);

        // ----------------------------------
        // Servo feedback service client
        // ----------------------------------

        client_ = this->create_client<GetServoState>(
            "/ros_robot_controller/bus_servo/get_state");

        RCLCPP_INFO(
            this->get_logger(),
            "Waiting for servo feedback service...");

        while (rclcpp::ok() && !client_->wait_for_service(
            std::chrono::seconds(1)))
        {
            RCLCPP_INFO(
                this->get_logger(),
                "Waiting for /ros_robot_controller/bus_servo/get_state");
        }

        if (!rclcpp::ok())
            return;

        RCLCPP_INFO(
            this->get_logger(),
            "Connected to servo feedback service.");

        // ----------------------------------
        // Periodic feedback timer
        // ----------------------------------

        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(1.0 / publish_rate_),
            std::bind(
                &JetArmJointStatePublisher::requestServoPositions,
                this));

        RCLCPP_INFO(
            this->get_logger(),
            "Publishing joint states at %.1f Hz",
            publish_rate_);
    }

private:

    // ----------------------------------
    // Request servo encoder positions
    // ----------------------------------

    void requestServoPositions()
    {
        // Prevent overlapping requests.
        if (request_in_progress_)
            return;

        auto request = std::make_shared<GetServoState::Request>();

        // Request ID and measured position for each servo.
        for (const auto servo_id : servo_ids_)
        {
            GetServoCmd cmd;

            cmd.id = static_cast<uint8_t>(servo_id);
            cmd.get_id = 1;
            cmd.get_position = 1;

            request->cmd.push_back(cmd);
        }

        request_in_progress_ = true;

        client_->async_send_request(
            request,
            [this](
                rclcpp::Client<GetServoState>::SharedFuture future)
            {
                servoResponseCallback(future);
            });
    }

    // ----------------------------------
    // Process servo feedback response
    // ----------------------------------

    void servoResponseCallback(
        rclcpp::Client<GetServoState>::SharedFuture future)
    {
        request_in_progress_ = false;

        std::shared_ptr<GetServoState::Response> response;

        try
        {
            response = future.get();
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Servo feedback request failed: %s",
                e.what());

            return;
        }

        if (!response->success)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Servo feedback request unsuccessful.");

            return;
        }

        // Map servo ID to measured pulse position.
        std::map<int, double> servo_positions;

        for (const auto &state : response->state)
        {
            const size_t count = std::min(
                state.present_id.size(),
                state.position.size());

            for (size_t i = 0; i < count; ++i)
            {
                servo_positions[
                    static_cast<int>(state.present_id[i])] =
                    static_cast<double>(state.position[i]);
            }
        }

        // Verify all five servo readings are present.
        for (const auto servo_id : servo_ids_)
        {
            if (servo_positions.find(
                static_cast<int>(servo_id)) == servo_positions.end())
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Missing feedback for servo ID %ld",
                    static_cast<long>(servo_id));

                return;
            }
        }

        // ----------------------------------
        // Construct JointState message
        // ----------------------------------

        sensor_msgs::msg::JointState msg;

        msg.header.stamp = this->now();

        msg.name = joint_names_;

        msg.position.clear();

        for (size_t i = 0; i < servo_ids_.size(); ++i)
        {
            const int servo_id = static_cast<int>(servo_ids_[i]);

            const double pulse = servo_positions[servo_id];

            // Convert pulse position to joint radians.
            const double angle =
                directions_[i] *
                (pulse - zero_pulses_[i]) *
                rad_per_pulse_;

            msg.position.push_back(angle);
        }

        // Publish measured joint positions.
        joint_pub_->publish(msg);
    }

    // ----------------------------------
    // ROS interfaces
    // ----------------------------------

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
        joint_pub_;

    rclcpp::Client<GetServoState>::SharedPtr client_;

    rclcpp::TimerBase::SharedPtr timer_;

    bool request_in_progress_ = false;

    // ----------------------------------
    // Configuration parameters
    // ----------------------------------

    double publish_rate_;
    double servo_range_degrees_;
    double rad_per_pulse_;

    std::vector<std::string> joint_names_;
    std::vector<int64_t> servo_ids_;

    std::vector<double> zero_pulses_;
    std::vector<double> directions_;
};


// ----------------------------------
// Main
// ----------------------------------

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    try
    {
        auto node =
            std::make_shared<JetArmJointStatePublisher>();

        rclcpp::spin(node);
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(
            rclcpp::get_logger("jetarm_joint_state_publisher"),
            "%s", e.what());
    }

    rclcpp::shutdown();

    return 0;
}
