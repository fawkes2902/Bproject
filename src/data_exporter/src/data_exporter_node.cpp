#include <memory>
#include <cmath>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float64.hpp"

using namespace std::chrono_literals;

class data_exporter : public rclcpp::Node
{
public:
  data_exporter()
  : Node("data_exporter_node")
  {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    drift_pub_ = this->create_publisher<std_msgs::msg::Float64>("odom_drift/distance", 10);
    yaw_pub_ = this->create_publisher<std_msgs::msg::Float64>("odom_drift/yaw", 10);
    imu_yaw_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("yaw/imu_work_data", 10);
    ekf_yaw_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("yaw/ekf", 10);
    lidar_yaw_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("yaw/lidar", 10);

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/work_data", 10,
      std::bind(&data_exporter::imu_callback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10,
      std::bind(&data_exporter::odom_callback, this, std::placeholders::_1));

    lidar_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/laser_odom_pose", 10,
      std::bind(&data_exporter::lidar_callback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(1000ms, std::bind(&data_exporter::timer_callback, this));
  }

private:
  void timer_callback()
  {
    geometry_msgs::msg::TransformStamped transform_stamped;

    try {
      transform_stamped = tf_buffer_->lookupTransform(
        "map", "odom", tf2::TimePointZero);

      double dx = transform_stamped.transform.translation.x;
      double dy = transform_stamped.transform.translation.y;
      double drift_distance = std::sqrt(dx * dx + dy * dy);

      tf2::Quaternion q(
        transform_stamped.transform.rotation.x,
        transform_stamped.transform.rotation.y,
        transform_stamped.transform.rotation.z,
        transform_stamped.transform.rotation.w);
      double roll, pitch, yaw;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

      std_msgs::msg::Float64 drift_msg;
      drift_msg.data = drift_distance;
      drift_pub_->publish(drift_msg);

      std_msgs::msg::Float64 yaw_msg;
      yaw_msg.data = yaw * 180.0 / M_PI;  // To Degree
      yaw_pub_->publish(yaw_msg);

    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "Could not transform map to odom: %s", ex.what());
    }
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    tf2::Quaternion q(
      msg->orientation.x,
      msg->orientation.y,
      msg->orientation.z,
      msg->orientation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    geometry_msgs::msg::Vector3Stamped yaw_msg;
    yaw_msg.header.stamp = msg->header.stamp;
    yaw_msg.header.frame_id = msg->header.frame_id;
    yaw_msg.vector.x = roll;
    yaw_msg.vector.y = pitch;
    yaw_msg.vector.z = -yaw;  // radian

    imu_yaw_pub_->publish(yaw_msg);
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    tf2::Quaternion q(
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z,
      msg->pose.pose.orientation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    geometry_msgs::msg::Vector3Stamped yaw_msg;
    yaw_msg.header.stamp = msg->header.stamp;
    yaw_msg.header.frame_id = msg->header.frame_id;
    yaw_msg.vector.x = roll;
    yaw_msg.vector.y = pitch;
    yaw_msg.vector.z = yaw;  // radian

    ekf_yaw_pub_->publish(yaw_msg);
  }

  void lidar_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    tf2::Quaternion q(
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z,
      msg->pose.pose.orientation.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

    geometry_msgs::msg::Vector3Stamped yaw_msg;
    yaw_msg.header.stamp = msg->header.stamp;
    yaw_msg.header.frame_id = msg->header.frame_id;
    yaw_msg.vector.x = roll;
    yaw_msg.vector.y = pitch;
    yaw_msg.vector.z = yaw;  // radian

    lidar_yaw_pub_->publish(yaw_msg);
  }

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr drift_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr imu_yaw_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr ekf_yaw_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr lidar_yaw_pub_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lidar_odom_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<data_exporter>());
  rclcpp::shutdown();
  return 0;
}
