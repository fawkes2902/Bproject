#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

class LaserRepublisher : public rclcpp::Node {
public:
    LaserRepublisher() : Node("laser_pose_republisher") {
        
        laser_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/laser_pose_pose", 10,
            std::bind(&LaserRepublisher::laserPoseCallback, this, std::placeholders::_1)
        );

        laser_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/laser_odom_pose", 10,
            std::bind(&LaserRepublisher::laserOdomCallback, this, std::placeholders::_1)
        );

        laser_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/laser_pose", 10);
        laser_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/laser_odom1", 10);
    }

private:
    void laserPoseCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        laser_pose_pub_->publish(*msg);
    }

    void laserOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        laser_odom_pub_->publish(*msg);
    }

    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr laser_pose_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr laser_odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr laser_pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr laser_odom_pub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LaserRepublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
