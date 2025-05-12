#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>

using std::placeholders::_1;

class OdomCovarianceNode : public rclcpp::Node
{
public:
  OdomCovarianceNode()
  : Node("odom_covariance_node"),
    linear_threshold_(0.01), angular_threshold_(0.01), stable_duration_(1.5)
  {
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&OdomCovarianceNode::cmdVelCallback, this, _1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom_controller", 10,
      std::bind(&OdomCovarianceNode::odomCallback, this, _1));

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/odom_covariance", 10);

    last_cmd_ = geometry_msgs::msg::Twist();
    collecting_ = false;
    variance_computed_ = false;
    RCLCPP_INFO(this->get_logger(), "Odom covariance node started");
  }

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    // Detect significant command change
    bool linear_changed = std::fabs(msg->linear.x - last_cmd_.linear.x) > linear_threshold_;
    bool angular_changed = std::fabs(msg->angular.z - last_cmd_.angular.z) > angular_threshold_;
    if (linear_changed || angular_changed) {
      cmd_linear_ref_ = msg->linear.x;
      last_cmd_ = *msg;
      collecting_ = false;
      variance_computed_ = false;
      samples_.clear();
    //   RCLCPP_INFO(this->get_logger(), "Command changed: linear=%.3f, angular=%.3f", msg->linear.x, msg->angular.z);
    } else {
      last_cmd_ = *msg;
    }
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    auto now = this->now();

    // Only consider straight drive commands
    if (std::fabs(last_cmd_.angular.z) < angular_threshold_) {
      double measured = msg->twist.twist.linear.x;
      double diff = std::fabs(measured - cmd_linear_ref_);

      // Check if measurement within stable threshold
      if (diff < linear_threshold_) {
        if (!collecting_) {
          // Start stable sampling
          collecting_ = true;
          stable_start_time_ = now;
          samples_.clear();
          variance_computed_ = false;
          // RCLCPP_INFO(this->get_logger(), "Stable motion detected: starting data collection");
        }
        if (collecting_ && !variance_computed_) {
          samples_.push_back(measured);
          double dt = (now - stable_start_time_).seconds();
          if (dt >= stable_duration_ && samples_.size() > 1) {
            computed_variance_ = computeVariance(samples_);
            variance_computed_ = true;
            // RCLCPP_INFO(this->get_logger(), "Computed variance: %.6f", computed_variance_);
          }
        }
      } else {
        // Measurement unstable: reset sampling
        if (collecting_) {
          collecting_ = false;
          samples_.clear();
          // RCLCPP_INFO(this->get_logger(), "Measurement out of stable range: reset collection");
        }
      }
    } else {
      // Not straight: reset sampling
      if (collecting_) {
        collecting_ = false;
        samples_.clear();
        RCLCPP_INFO(this->get_logger(), "Turning detected: reset collection");
      }
    }

    // Publish with covariance if available
    auto out_msg = *msg;
    if (variance_computed_) {
      out_msg.twist.covariance[0] = computed_variance_;
    } else {
      out_msg.twist.covariance[0] = 6e-6; //Reference value for variance x velocity
    }
    odom_pub_->publish(out_msg);
  }

  double computeVariance(const std::vector<double> &data)
  {
    double sum = 0.0;
    for (double v : data) sum += v;
    double mean = sum / data.size();
    double sq_sum = 0.0;
    for (double v : data) sq_sum += (v - mean) * (v - mean);
    return sq_sum / (data.size() - 1);
  }

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;

  geometry_msgs::msg::Twist last_cmd_;
  double cmd_linear_ref_;
  rclcpp::Time stable_start_time_;
  bool collecting_;
  bool variance_computed_;
  double computed_variance_;
  std::vector<double> samples_;

  const double linear_threshold_;
  const double angular_threshold_;
  const double stable_duration_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomCovarianceNode>());
  rclcpp::shutdown();
  return 0;
}
