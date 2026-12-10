
#include "tf2/time.h"
#include <rclcpp/rclcpp.hpp>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>

#include <attach_shelf/srv/go_to_loading.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

using namespace std::chrono_literals;

class ApproachServiceServer : public rclcpp::Node {
public:
  ApproachServiceServer()
      : Node("approach_service_server"), tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_), tf_broadcaster_(this) {
    // Parameters
    this->declare_parameter<double>("intensity_threshold", 7000.0);
    this->declare_parameter<double>("approach_speed", 0.15);
    this->declare_parameter<double>("rotation_speed", 0.25);

    intensity_threshold_ =
        this->get_parameter("intensity_threshold").as_double();

    approach_speed_ = this->get_parameter("approach_speed").as_double();

    rotation_speed_ = this->get_parameter("rotation_speed").as_double();

    // Laser subscriber
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        std::bind(&ApproachServiceServer::scan_callback, this,
                  std::placeholders::_1));

    // Velocity publisher
    cmd_vel_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Elevator publisher
    elevator_pub_ =
        this->create_publisher<std_msgs::msg::String>("/elevator_up", 10);

    // Service server
    service_ = this->create_service<attach_shelf::srv::GoToLoading>(
        "/approach_shelf",
        std::bind(&ApproachServiceServer::approach_callback, this,
                  std::placeholders::_1, std::placeholders::_2));

    static_tf_broadcaster_ =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    RCLCPP_INFO(this->get_logger(),
                "Approach shelf service ready: /approach_shelf");
  }

private:
  struct Point {
    double x;
    double y;
  };

  struct LegCluster {
    Point center;
    double intensity;
    double angle;
    size_t count;
  };

  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;

  std::mutex scan_mutex_;

  double intensity_threshold_;
  double approach_speed_;
  double rotation_speed_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr elevator_pub_;

  rclcpp::Service<attach_shelf::srv::GoToLoading>::SharedPtr service_;

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  // --------------------------------------------------
  // Laser callback
  // --------------------------------------------------

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    latest_scan_ = msg;
  }

  // --------------------------------------------------
  // Stop robot
  // --------------------------------------------------

  void stop_robot() {
    geometry_msgs::msg::Twist cmd;
    cmd_vel_pub_->publish(cmd);
  }

  // --------------------------------------------------
  // Detect shelf legs
  // --------------------------------------------------

  std::vector<LegCluster>
  detect_legs(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    std::vector<LegCluster> clusters;

    if (scan->intensities.size() != scan->ranges.size()) {
      RCLCPP_WARN(this->get_logger(),
                  "Laser intensity and range arrays have different sizes.");

      return clusters;
    }

    Point sum{0.0, 0.0};
    double intensity_sum = 0.0;
    double angle_sum = 0.0;
    size_t count = 0;

    auto save_cluster = [&]() {
      if (count > 0) {
        clusters.push_back({{sum.x / count, sum.y / count},
                            intensity_sum / count,
                            angle_sum / count,
                            count});
      }

      sum = {0.0, 0.0};
      intensity_sum = 0.0;
      angle_sum = 0.0;
      count = 0;
    };

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      const double range = scan->ranges[i];
      const double intensity = scan->intensities[i];

      bool valid = std::isfinite(range) && range >= scan->range_min &&
                   range <= scan->range_max && std::isfinite(intensity) &&
                   intensity >= intensity_threshold_;

      if (valid) {
        double angle = scan->angle_min + i * scan->angle_increment;

        sum.x += range * std::cos(angle);
        sum.y += range * std::sin(angle);

        intensity_sum += intensity;
        angle_sum += angle;
        count++;
      } else {
        save_cluster();
      }
    }

    save_cluster();

    return clusters;
  }

  // --------------------------------------------------
  // Publish cart_frame between the two legs
  // --------------------------------------------------

  bool publish_cart_frame(const std::vector<LegCluster> &legs,
                          const std::string &parent_frame,
                          const builtin_interfaces::msg::Time &scan_stamp) {
    if (legs.size() < 2) {
      return false;
    }

    // Select the two strongest reflective clusters.
    std::vector<LegCluster> sorted_legs = legs;

    std::sort(sorted_legs.begin(), sorted_legs.end(),
              [](const LegCluster &a, const LegCluster &b) {
                return a.intensity > b.intensity;
              });

    const auto &leg1 = sorted_legs[0];
    const auto &leg2 = sorted_legs[1];

    // Midpoint in the laser frame.
    double center_x = (leg1.center.x + leg2.center.x) / 2.0;
    double center_y = (leg1.center.y + leg2.center.y) / 2.0;

    // Express the midpoint in the original sensor frame.

    geometry_msgs::msg::PointStamped shelf_point;
    shelf_point.header.frame_id = parent_frame;
    shelf_point.header.stamp = scan_stamp;

    shelf_point.point.x = center_x;
    shelf_point.point.y = center_y;
    shelf_point.point.z = 0.0;

    geometry_msgs::msg::PointStamped shelf_point_odom;

    try {
      // First try to use the exact scan timestamp.
      shelf_point_odom =
          tf_buffer_.transform(shelf_point, "odom", tf2::durationFromSec(0.2));

    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN(this->get_logger(),
                  "Transform unavailable at scan timestamp (%s). "
                  "Trying latest available transform.",
                  ex.what());

      try {
        // Fall back to the latest available transform.
        shelf_point.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
        shelf_point_odom = tf_buffer_.transform(shelf_point, "odom",
                                                tf2::durationFromSec(0.5));

      } catch (const tf2::TransformException &ex2) {
        RCLCPP_ERROR(this->get_logger(),
                     "Could not transform shelf point into odom: %s",
                     ex2.what());
        return false;
      }
    }

    geometry_msgs::msg::TransformStamped transform;

    transform.header.stamp = scan_stamp;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "cart_frame";

    transform.transform.translation.x = shelf_point_odom.point.x;
    transform.transform.translation.y = shelf_point_odom.point.y;
    transform.transform.translation.z = shelf_point_odom.point.z;

    // Identity orientation.
    transform.transform.rotation.x = 0.0;
    transform.transform.rotation.y = 0.0;
    transform.transform.rotation.z = 0.0;
    transform.transform.rotation.w = 1.0;

    static_tf_broadcaster_->sendTransform(transform);
    RCLCPP_INFO(this->get_logger(),
                "cart_frame published in odom at x=%.3f, y=%.3f",
                shelf_point_odom.point.x, shelf_point_odom.point.y);

    return true;
  }
  // --------------------------------------------------
  // Move robot towards cart_frame
  // --------------------------------------------------

  bool move_towards_cart() {
    RCLCPP_INFO(this->get_logger(),
                "Starting final approach towards cart_frame.");

    rclcpp::Rate rate(20);

    auto start_time = std::chrono::steady_clock::now();
    int t_message = 0;
    // Move until the robot reaches the TF position.
    while (rclcpp::ok()) {
      auto elapsed = std::chrono::steady_clock::now() - start_time;

      if (elapsed > 60s) {
        RCLCPP_ERROR(this->get_logger(), "Final approach timed out.");

        stop_robot();
        return false;
      }

      geometry_msgs::msg::TransformStamped transform;

      try {
        transform = tf_buffer_.lookupTransform("robot_base_link", "cart_frame",
                                               tf2::TimePointZero);
      } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Waiting for cart_frame TF: %s", ex.what());

        stop_robot();
        rate.sleep();
        continue;
      }

      double x = transform.transform.translation.x;
      double y = transform.transform.translation.y;

      double distance = std::hypot(x, y);
      double angle = std::atan2(y, x);

      geometry_msgs::msg::Twist cmd;

      if (elapsed.count() > 20 * t_message) {
        RCLCPP_INFO(this->get_logger(), "Distance from cart frame: %.2f",
                    distance);
        t_message += 1000;
      }

      // Reached the center point between the legs.
      if (distance < 0.05) {
        stop_robot();
        RCLCPP_INFO(this->get_logger(), "Reached cart_frame coordinates.");

        break;
      }

      // First align with the cart.
      if (std::abs(angle) > 0.03) {
        cmd.angular.z = (angle > 0.0 ? 1.0 : -1.0) * rotation_speed_;
      } else {
        cmd.linear.x = approach_speed_;
      }

      cmd_vel_pub_->publish(cmd);

      rate.sleep();
    }

    stop_robot();

    return rclcpp::ok();
  }

  // --------------------------------------------------
  // Move an additional 30 cm forward
  // --------------------------------------------------

  bool move_under_shelf() {
    RCLCPP_INFO(this->get_logger(), "Moving 30 cm underneath the shelf.");

    // At 0.15 m/s, 2 seconds corresponds to 30 cm.
    // This assumes the robot is already aligned.
    auto start_time = std::chrono::steady_clock::now();

    rclcpp::Rate rate(20);

    while (rclcpp::ok()) {
      auto elapsed = std::chrono::steady_clock::now() - start_time;

      if (elapsed >= 2s) {
        break;
      }

      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = approach_speed_;

      cmd_vel_pub_->publish(cmd);

      rate.sleep();
    }

    stop_robot();

    return rclcpp::ok();
  }

  // --------------------------------------------------
  // Lift shelf
  // --------------------------------------------------

  void lift_shelf() {
    std_msgs::msg::String msg;

    msg.data = "";

    elevator_pub_->publish(msg);

    RCLCPP_INFO(this->get_logger(), "Shelf lifting command published.");
  }

  // --------------------------------------------------
  // Service callback
  // --------------------------------------------------

  void approach_callback(
      const std::shared_ptr<attach_shelf::srv::GoToLoading::Request> request,
      std::shared_ptr<attach_shelf::srv::GoToLoading::Response> response) {
    response->complete = false;

    RCLCPP_INFO(this->get_logger(),
                "Approach shelf service called. attach_to_shelf: %s",
                request->attach_to_shelf ? "true" : "false");

    sensor_msgs::msg::LaserScan::SharedPtr scan;

    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      scan = latest_scan_;
    }

    if (!scan) {
      RCLCPP_ERROR(this->get_logger(), "No laser scan received.");

      return;
    }

    // Detect reflective plates.
    auto legs = detect_legs(scan);

    RCLCPP_INFO(this->get_logger(), "Detected %zu reflective clusters.",
                legs.size());

    // Both legs must be detected.
    if (legs.size() < 2) {
      RCLCPP_WARN(this->get_logger(), "Both shelf legs were not detected.");

      return;
    }

    // Publish the midpoint TF.
    if (!publish_cart_frame(legs, scan->header.frame_id,
                            latest_scan_->header.stamp)) {
      return;
    }

    // If final approach is disabled, only publish TF.
    if (!request->attach_to_shelf) {
      RCLCPP_INFO(this->get_logger(),
                  "Detection completed. Final approach disabled.");

      response->complete = true;
      return;
    }

    // Wait for TF to become available.
    bool tf_available = false;

    for (int i = 0; i < 30 && rclcpp::ok(); ++i) {
      try {
        tf_buffer_.lookupTransform("robot_base_link", "cart_frame",
                                   tf2::TimePointZero);

        tf_available = true;
        break;
      } catch (const tf2::TransformException &) {
        rclcpp::sleep_for(100ms);
      }
    }

    if (!tf_available) {
      RCLCPP_ERROR(this->get_logger(),
                   "Could not obtain transform to cart_frame.");

      return;
    }

    // Drive towards the shelf.
    if (!move_towards_cart()) {
      return;
    }

    // Advance 30 cm under the shelf.
    if (!move_under_shelf()) {
      return;
    }

    // Lift the shelf.
    lift_shelf();

    response->complete = true;

    RCLCPP_INFO(this->get_logger(), "Final approach completed successfully.");
  }
};

// --------------------------------------------------
// Main
// --------------------------------------------------

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ApproachServiceServer>();

  rclcpp::executors::MultiThreadedExecutor executor;

  executor.add_node(node);

  executor.spin();

  rclcpp::shutdown();

  return 0;
}
