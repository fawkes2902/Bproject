#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "sensor_msgs/msg/joint_state.hpp"
#include <deque>

using std::placeholders::_1;
using namespace std::chrono_literals;

rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;

// -- Low-Pass Filter: Exponential Moving Average (EMA)
// -- Sliding Average: Moving Average (MA)

// ---- Low-Pass Filter parameters ----
const double alpha_lpf = 0.98;         // LPF smoothing factor (0<alpha<1)
double lpf_prev = 0.0;                // Previous output of LPF

// ---- Sliding Average parameters ----
const size_t window_size = 10;        // Number of samples in moving window
std::deque<double> window;             // Container for recent LPF outputs
double window_sum = 0.0;               // Sum of values in window

// ---- Dynamic Bias Estimation parameters ----
bool stationary_by_encoder = false;    // Flag from encoder callback
const double vel_threshold = 0.001;     // Encoder velocity threshold (m/s)

double bias = 0.0;                     // Current bias estimate
double bias_sum = 0.0;                // Sum of gyro values during stationary
size_t bias_count = 0;               // Number of samples for bias

// ---- Module toggle flags ----
bool enable_lpf = true;
bool enable_sliding_avg = true;
bool enable_bias_estimation = true;

// ---- Low-Pass Filter function ----
double applyLowPassFilter(double input) {
  double lpf_output = alpha_lpf * lpf_prev + (1.0 - alpha_lpf) * input;
  lpf_prev = lpf_output;
  return lpf_output;
}

// ---- Sliding Average Filter function ----
double applySlidingAverage(double input) {
  window.push_back(input);
  window_sum += input;
  if (window.size() > window_size) {
    window_sum -= window.front();
    window.pop_front();
  }
  return window_sum / window.size();
}

// ---- Bias Estimation function ----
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

// ---- Encoder callback: update stationary flag ----
void jointstateCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  double vel_right = msg->velocity[0];
  double vel_left = msg->velocity[1];
  stationary_by_encoder = ((std::abs(vel_right) < vel_threshold) && (std::abs(vel_left) < vel_threshold));
}

// ---- IMU callback: filter, bias-compensate, and republish ----
void imuCallback(const sensor_msgs::msg::Imu &imu) {
  double processed_z = imu.angular_velocity.z;

  // Apply Low-Pass Filter
  if (enable_lpf) {
    processed_z = applyLowPassFilter(processed_z);
  }

  // Apply Sliding Average
  if (enable_sliding_avg) {
    processed_z = applySlidingAverage(processed_z);
  }

  // Apply Bias Estimation and Compensation
  if (enable_bias_estimation) {
    double current_bias = estimateBias(processed_z);
    processed_z -= current_bias;
  }

  // Prepare new IMU message
  sensor_msgs::msg::Imu out_imu = imu;
  out_imu.header.frame_id = "imu_link";
  out_imu.angular_velocity.z = processed_z;
  out_imu.linear_acceleration.z = 0.0;  // Example: zero out accel Z if needed

  imu_pub->publish(out_imu);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("imu_republisher_node");
  rclcpp::sleep_for(1s);

  // Publisher for filtered IMU
  imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("/imu/noise_reduction", 10);

  // Subscriptions
  auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
    "/imu/raw_data", 10, std::bind(imuCallback, _1));
  auto enc_sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, std::bind(jointstateCallback, _1));

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
