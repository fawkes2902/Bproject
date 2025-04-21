#include <memory>
#include <cmath>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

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

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr drift_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<data_exporter>());
  rclcpp::shutdown();
  return 0;
}
