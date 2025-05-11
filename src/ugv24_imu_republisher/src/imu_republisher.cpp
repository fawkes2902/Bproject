#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "sensor_msgs/msg/joint_state.hpp"
#include <vector>
#include <chrono>
#include <cmath>

using std::placeholders::_1;
using namespace std::chrono_literals;

rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;

// Threshold để xác định robot đang đứng yên dựa vào encoder
const double vel_threshold = 0.001;
bool stationary_by_encoder = false;

// Các biến liên quan đến bias estimation
double bias = 0.0;
double bias_sum = 0.0;
size_t bias_count = 0;

// Các biến liên quan đến covariance estimation
std::vector<double> gyro_z_buffer;
std::vector<double> accel_x_buffer;
std::vector<double> accel_y_buffer;

rclcpp::Time stationary_start_time;
bool is_timing_stationary = false;
const double stationary_duration_threshold = 1.0; // 1 giây

// Ma trận covariance kết quả
std::array<double, 9> gyro_covariance = {0};
std::array<double, 9> accel_covariance = {0};

// Ước lượng bias nếu robot đang đứng yên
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

// Tính phương sai (variance) của vector dữ liệu
double computeVariance(const std::vector<double>& data) {
  if (data.empty()) return 0.0;
  double mean = 0.0;
  for (double val : data) mean += val;
  mean /= data.size();

  double var = 0.0;
  for (double val : data) var += (val - mean) * (val - mean);
  return var / data.size();
}

void jointstateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  double vel_right = msg->velocity[0];
  double vel_left = msg->velocity[1];
  stationary_by_encoder = ((std::abs(vel_right) < vel_threshold) && (std::abs(vel_left) < vel_threshold));
}

void imuCallback(const sensor_msgs::msg::Imu &imu) {
  static rclcpp::Clock steady_clock;
  auto now = steady_clock.now();

  double raw_gyro_z = imu.angular_velocity.z;
  double raw_accel_x = imu.linear_acceleration.x;
  double raw_accel_y = imu.linear_acceleration.y;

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

    // Tích lũy dữ liệu trong thời gian stationary
    gyro_z_buffer.push_back(corrected_gyro_z);
    accel_x_buffer.push_back(raw_accel_x);
    accel_y_buffer.push_back(raw_accel_y);

    double stationary_elapsed = (now - stationary_start_time).seconds();
    if (stationary_elapsed >= stationary_duration_threshold) {
      // Tính covariance
      gyro_covariance = {0};
      accel_covariance = {0};

      gyro_covariance[8] = computeVariance(gyro_z_buffer);  // z only
      accel_covariance[0] = computeVariance(accel_x_buffer); // x
      accel_covariance[4] = computeVariance(accel_y_buffer); // y
      // Z giữ nguyên là 0

      is_timing_stationary = false;
    }
  } else {
    is_timing_stationary = false;
  }

  // === Export data to new topic with covariance ===
  sensor_msgs::msg::Imu imu_out = imu;
  imu_out.header.frame_id = "imu_link";

  imu_out.angular_velocity.z = corrected_gyro_z;
  imu_out.orientation_covariance[0] = -1.0;  // We dont have orientation

  imu_out.angular_velocity_covariance = gyro_covariance;
  imu_out.linear_acceleration_covariance = accel_covariance;

  imu_pub->publish(imu_out);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("imu_republisher_node");

  imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("/imu/StationaryCovariance", 10);

  auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/raw_data", 10, std::bind(imuCallback, _1));
  auto enc_sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, std::bind(jointstateCallback, _1));

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
