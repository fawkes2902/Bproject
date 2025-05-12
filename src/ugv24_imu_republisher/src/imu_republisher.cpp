#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <vector>
#include <chrono>
#include <numeric>
#include <cmath>

using std::placeholders::_1;
using namespace std::chrono_literals;

// Publisher
rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;

// Subscriptions (giữ handle để không bị hủy)
rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub;

// Threshold to identify stationary based on encoder
const double vel_threshold = 0.001;
bool stationary_by_encoder = false;

// Params for bias estimation
double bias = 0.0;
double bias_sum = 0.0;
size_t bias_count = 0;

// Buffers for covariance calculation
std::vector<double> gyro_z_buffer;
std::vector<double> accel_x_buffer;
std::vector<double> accel_y_buffer;

rclcpp::Time stationary_start_time;
bool is_timing_stationary = false;
const double stationary_duration_threshold = 1.0; // 1 sec

// Covariance matrix (row-major 3×3)
std::array<double, 9> gyro_covariance = {0};
std::array<double, 9> accel_covariance = {0};

double estimateBias(double input) {
  if (stationary_by_encoder) {
    bias_sum += input;
    bias_count++;
    bias = bias_sum / static_cast<double>(bias_count);
  } else {
    bias_sum = 0.0;
    bias_count = 0;
  }
  return bias;
}

double computeVariance(const std::vector<double>& data) {
  if (data.empty()) return 0.0;
  double mean = std::accumulate(data.begin(), data.end(), 0.0) / data.size();
  double var = 0.0;
  for (double v : data) {
    var += (v - mean) * (v - mean);
  }
  return var / data.size();
}

double computeCovariance(const std::vector<double>& a, const std::vector<double>& b) {
  size_t n = a.size();
  if (n == 0 || b.size() != n) {
    return 0.0;
  }
  double mean_a = std::accumulate(a.begin(), a.end(), 0.0) / n;
  double mean_b = std::accumulate(b.begin(), b.end(), 0.0) / n;

  double cov = 0.0;
  for (size_t i = 0; i < n; ++i) {
    cov += (a[i] - mean_a) * (b[i] - mean_b);
  }
  return cov / n;
}

void jointstateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  double vel_r = msg->velocity[0];
  double vel_l = msg->velocity[1];
  stationary_by_encoder = (std::abs(vel_r) < vel_threshold && std::abs(vel_l) < vel_threshold);

  RCLCPP_INFO(rclcpp::get_logger("imu_republisher_node"), 
              "JointState received: vel_r=%.5f, vel_l=%.5f, stationary=%s",
              vel_r, vel_l, stationary_by_encoder ? "true" : "false");
}

void imuCallback(const sensor_msgs::msg::Imu::SharedPtr imu) {
  RCLCPP_INFO(rclcpp::get_logger("imu_republisher_node"),
              "IMU data received: angular_velocity.z=%.5f, linear_accel.x=%.5f, y=%.5f",
              imu->angular_velocity.z, imu->linear_acceleration.x, imu->linear_acceleration.y);

  static rclcpp::Clock steady_clock;
  auto now = steady_clock.now();

  double raw_gyro_z  = imu->angular_velocity.z;
  double raw_accel_x = imu->linear_acceleration.x;
  double raw_accel_y = imu->linear_acceleration.y;

  // Bias Correction for GYRO
  double corrected_gyro_z = raw_gyro_z - estimateBias(raw_gyro_z);

  // === Covariance Estimation ===
  if (stationary_by_encoder) {
    if (!is_timing_stationary) {
      is_timing_stationary = true;
      stationary_start_time = now;
      gyro_z_buffer.clear();
      accel_x_buffer.clear();
      accel_y_buffer.clear();
    }

    // Store data
    gyro_z_buffer.push_back(corrected_gyro_z);
    accel_x_buffer.push_back(raw_accel_x);
    accel_y_buffer.push_back(raw_accel_y);

    double elapsed = (now - stationary_start_time).seconds();
    if (elapsed >= stationary_duration_threshold) {
      // Recalculate covariance
      gyro_covariance = {0};
      accel_covariance = {0};

      gyro_covariance[8] = computeVariance(gyro_z_buffer);          // var gyro_z
      accel_covariance[0] = computeVariance(accel_x_buffer);       // var accel_x
      accel_covariance[4] = computeVariance(accel_y_buffer);       // var accel_y

      // Accel X-Y covariance
      double cov_xy = computeCovariance(accel_x_buffer, accel_y_buffer);
      accel_covariance[1] = cov_xy;  // row 0, col 1
      accel_covariance[3] = cov_xy;  // row 1, col 0

      is_timing_stationary = false;

      RCLCPP_INFO(rclcpp::get_logger("imu_republisher_node"),
                  "Covariance calculated: gyro_var=%.6f, accel_var_x=%.6f, accel_var_y=%.6f, cov_xy=%.6f",
                  gyro_covariance[8], accel_covariance[0], accel_covariance[4], cov_xy);
    }
  } else {
    is_timing_stationary = false;
  }

  // === Publish processed IMU ===
  sensor_msgs::msg::Imu out = *imu;
  out.header.frame_id = "imu_link";
  out.angular_velocity.z = corrected_gyro_z;
  out.orientation_covariance[0] = -1.0;  // no orientation
  out.angular_velocity_covariance = gyro_covariance;
  out.linear_acceleration_covariance = accel_covariance;

  imu_pub->publish(out);
  RCLCPP_INFO(rclcpp::get_logger("imu_republisher_node"), "Published processed IMU data");
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("imu_republisher_node");

  // Publisher
  imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("/imu/work_data", 10);

  // Subscriptions (lưu handle vào biến toàn cục)
  imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/raw_data", 10, std::bind(imuCallback, _1));
  joint_state_sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, std::bind(jointstateCallback, _1));

  RCLCPP_INFO(node->get_logger(), "imu_republisher_node started and waiting for messages...");

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
