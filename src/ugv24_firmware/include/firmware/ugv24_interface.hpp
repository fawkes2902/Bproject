#ifndef UGV24_INTERFACE_HPP
#define UGV24_INTERFACE_HPP

#include <rclcpp/rclcpp.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <yaml-cpp/yaml.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <experimental/filesystem>
#include <libserial/SerialPort.h>

#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <utility>
#include <stdexcept>

#define PI 3.141592653589793

namespace ugv24_firmware
{
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
class UGV24Interface : public hardware_interface::SystemInterface
{
public:
    UGV24Interface();
    virtual ~UGV24Interface();

    virtual CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    virtual CallbackReturn on_deactivate(const rclcpp_lifecycle::State &previous_state) override;

    virtual CallbackReturn on_init(const hardware_interface::HardwareInfo & hardware_info) override;

    virtual std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    virtual std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    virtual hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    virtual hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    LibSerial::SerialPort arduino_;

    std::string port_;
    double transmission_ratio_;
    double track_;
    double wheel_base_;
    std::vector<double> velocity_commands_;
    std::vector<double> position_commands_;
    std::vector<double> velocity_states_;
    std::vector<double> position_states_;

    rclcpp::Time last_run_;

    double convert_angle(const double &key_value, const std::vector<double> &input_angle, const std::vector<double> &output_angle);
    double servo_write_;
    std::vector<double> servo_;
    std::vector<double> right_steer_joint_;
    std::vector<double> left_steer_joint_;
    YAML::Node config;

    double acot(const double &angle);
    
    // ------------------------------- DEBUG
    rclcpp::Time last_log_cmd_time_;
    rclcpp::Time last_log_state_time_;
    // ------------------------------- DEBUG END

};
}

#endif