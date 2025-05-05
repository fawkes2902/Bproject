#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "sensor_msgs/msg/joint_state.hpp"
#include <deque>

using std::placeholders::_1;
using namespace std::chrono_literals;

// -- Low-Pass Filter: Exponential Moving Average (EMA)
// -- Sliding Average: Moving Average (MA)

rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_sliding_avg;
rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_lowpass;

// Low-Pass Filter parameters
const double alpha_lpf = 0.98;
double lpf_prev = 0.0;

// Sliding Average parameters
const size_t window_size = 10;
std::deque<double> window;
double window_sum = 0.0;

// Bias Estimation parameters
bool stationary_by_encoder = false;
const double vel_threshold = 0.001;

double bias = 0.0;
double bias_sum = 0.0;
size_t bias_count = 0;

double applyLowPassFilter(double input) {
  double lpf_output = alpha_lpf * lpf_prev + (1.0 - alpha_lpf) * input;
  lpf_prev = lpf_output;
  return lpf_output;
}

double applySlidingAverage(double input) {
  window.push_back(input);
  window_sum += input;
  if (window.size() > window_size) {
    window_sum -= window.front();
    window.pop_front();
  }
  return window_sum / window.size();
}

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

void jointstateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  double vel_right = msg->velocity[0];
  double vel_left = msg->velocity[1];
  stationary_by_encoder = ((std::abs(vel_right) < vel_threshold) && (std::abs(vel_left) < vel_threshold));
}

void imuCallback(const sensor_msgs::msg::Imu &imu) {
  double raw_z = imu.angular_velocity.z;

  // === Full pipeline ===
  double full_z = raw_z;
  full_z = applyLowPassFilter(full_z);
  full_z = applySlidingAverage(full_z);
  // double full_bias = estimateBias(full_z);
  // double full_corrected_z = full_z - full_bias;
  double full_corrected_z = full_z;

  sensor_msgs::msg::Imu out_full = imu;
  out_full.header.frame_id = "imu_link";
  out_full.angular_velocity.z = full_corrected_z;
  imu_pub->publish(out_full);

  // === No Low-Pass Filter ===
  double no_lpf_z = raw_z;
  no_lpf_z = applySlidingAverage(no_lpf_z);
  double no_lpf_bias = estimateBias(no_lpf_z);
  double no_lpf_corrected_z = no_lpf_z - no_lpf_bias;

  sensor_msgs::msg::Imu out_sliding = imu;
  out_sliding.header.frame_id = "imu_link";
  out_sliding.angular_velocity.z = no_lpf_corrected_z;
  imu_pub_sliding_avg->publish(out_sliding);

  // === No Sliding Average ===
  double no_savg_z = raw_z;
  no_savg_z = applyLowPassFilter(no_savg_z);
  double no_savg_bias = estimateBias(no_savg_z);
  double no_savg_corrected_z = no_savg_z - no_savg_bias;

  sensor_msgs::msg::Imu out_lowpass = imu;
  out_lowpass.header.frame_id = "imu_link";
  out_lowpass.angular_velocity.z = no_savg_corrected_z;
  imu_pub_lowpass->publish(out_lowpass);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("imu_republisher_node");
  rclcpp::sleep_for(1s);

  imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("/imu/noise_reduction", 10);
  imu_pub_sliding_avg = node->create_publisher<sensor_msgs::msg::Imu>("/imu/sliding_average", 10);
  imu_pub_lowpass = node->create_publisher<sensor_msgs::msg::Imu>("/imu/lowpass_filter", 10);

  auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/raw_data", 10, std::bind(imuCallback, _1));
  auto enc_sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, std::bind(jointstateCallback, _1));

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}