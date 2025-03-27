#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

class LaserPoseRepublisher : public rclcpp::Node {
public:
    LaserPoseRepublisher() : Node("laser_pose_republisher") {
        
        laser_odom_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/laser_odom", 10,
            std::bind(&LaserPoseRepublisher::laserOdomCallback, this, std::placeholders::_1)
        );

        laser_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/laser_pose", 10);
    }

private:
    void laserOdomCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        laser_pose_pub_->publish(*msg);
    }

    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr laser_odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr laser_pose_pub_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<LaserPoseRepublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
