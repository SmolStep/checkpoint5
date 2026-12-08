
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <cmath>
#include <algorithm>
#include <memory>
#include <chrono>
#include <functional>
#include <limits>
#include <stdexcept>

class PreApproach : public rclcpp::Node
{
public:
    PreApproach() : Node("pre_approach")
    {
        // Declare parameters
        this->declare_parameter<double>("obstacle", 0.5);
        this->declare_parameter<int>("degrees", -90);

        obstacle_ = this->get_parameter("obstacle").as_double();
        degrees_ = this->get_parameter("degrees").as_int();

        if (obstacle_ <= 0.0) {
            throw std::invalid_argument("obstacle must be greater than zero");
        }

        // Subscribers
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&PreApproach::scan_callback, this,
                      std::placeholders::_1));

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&PreApproach::odom_callback, this,
                      std::placeholders::_1));

        // Publisher
        cmd_vel_pub_ =
            this->create_publisher<geometry_msgs::msg::Twist>(
                "/cmd_vel", 10);

        // Control loop: 20 Hz
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),
            std::bind(&PreApproach::control_loop, this));

        RCLCPP_INFO(this->get_logger(),
                    "Pre-approach started. Obstacle: %.2f m, Rotation: %d degrees",
                    obstacle_, degrees_);
    }

private:

    enum class State
    {
        FORWARD,
        ROTATE,
        FINISHED
    };

    State state_ = State::FORWARD;

    double obstacle_;
    int degrees_;

    double front_distance_ = std::numeric_limits<double>::infinity();

    double current_yaw_ = 0.0;
    double initial_yaw_ = 0.0;
    double target_yaw_ = 0.0;

    bool scan_received_ = false;
    bool odom_received_ = false;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

    rclcpp::TimerBase::SharedPtr timer_;

    // Normalize angle to [-PI, PI]
    double normalize_angle(double angle)
    {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    // Read laser data in a small cone in front of the robot
    void scan_callback(
        const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        double min_distance = std::numeric_limits<double>::infinity();

        for (size_t i = 0; i < msg->ranges.size(); ++i)
        {
            double angle = msg->angle_min + i * msg->angle_increment;

            // Consider only the front +/- 10 degrees
            if (std::abs(normalize_angle(angle)) <= 0.174533)
            {
                double distance = msg->ranges[i];

                if (std::isfinite(distance) &&
                    distance >= msg->range_min &&
                    distance <= msg->range_max)
                {
                    min_distance = std::min(min_distance, distance);
                }
            }
        }

        front_distance_ = min_distance;
        scan_received_ = true;
    }

    // Read robot orientation from odometry
    void odom_callback(
        const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        const auto &q = msg->pose.pose.orientation;

        // Convert quaternion to yaw
        current_yaw_ = std::atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z));

        odom_received_ = true;
    }

    void publish_velocity(double linear, double angular)
    {
        geometry_msgs::msg::Twist cmd;

        cmd.linear.x = linear;
        cmd.angular.z = angular;

        cmd_vel_pub_->publish(cmd);
    }

    void control_loop()
    {
        // Wait until both sensors have provided data
        if (!scan_received_ || !odom_received_)
        {
            publish_velocity(0.0, 0.0);
            return;
        }

        switch (state_)
        {
            case State::FORWARD:
            {
                if (front_distance_ <= obstacle_)
                {
                    publish_velocity(0.0, 0.0);

                    initial_yaw_ = current_yaw_;

                    target_yaw_ = normalize_angle(
                        initial_yaw_ * 1.0 +
                        degrees_ * M_PI / 180.0);

                    state_ = State::ROTATE;

                    RCLCPP_INFO(
                        this->get_logger(),
                        "Obstacle detected at %.2f m. Starting rotation.",
                        front_distance_);
                }
                else
                {
                    publish_velocity(0.15, 0.0);
                }

                break;
            }

            case State::ROTATE:
            {
                double error = normalize_angle(
                    target_yaw_ - current_yaw_);

                if (std::abs(error) < 0.02)
                {
                    publish_velocity(0.0, 0.0);

                    state_ = State::FINISHED;

                    RCLCPP_INFO(
                        this->get_logger(),
                        "Rotation completed. Pre-approach finished.");
                }
                else
                {
                    // Rotate in the direction of the remaining error
                    double angular_velocity =
                        (error > 0.0) ? 0.3 : -0.3;

                    publish_velocity(0.0, angular_velocity);
                }

                break;
            }

            case State::FINISHED:
            {
                publish_velocity(0.0, 0.0);

                RCLCPP_INFO(
                    this->get_logger(),
                    "Shutting down pre-approach node.");

                rclcpp::shutdown();
                break;
            }
        }
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<PreApproach>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
