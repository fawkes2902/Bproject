#include "firmware/ugv24_interface.hpp"
#include <hardware_interface/types/hardware_interface_type_values.hpp>


namespace ugv24_firmware
{
UGV24Interface::UGV24Interface()
{
    
}

UGV24Interface::~UGV24Interface()
{
    if (arduino_.IsOpen())
    {
        try
        {
            arduino_.Close();
        }
        catch(...)
        {
            RCLCPP_FATAL_STREAM(rclcpp::get_logger("UGV24Interface"), "Something went wrong while closing the connection with port" << port_);
        }
    }
}

CallbackReturn UGV24Interface::on_init(const hardware_interface::HardwareInfo & hardware_info)
{
    CallbackReturn result = hardware_interface::SystemInterface::on_init(hardware_info);
    if (result != CallbackReturn::SUCCESS)
    {
        return result;
    }

    try
    {
        port_ = info_.hardware_parameters.at("port"); 
    }
    catch(const std::out_of_range &e)
    {
        RCLCPP_FATAL_STREAM(rclcpp::get_logger("UGV24Interface"), "No Serial Port Provided! Aborting");
        return CallbackReturn::FAILURE;
    }

    try
    {
        transmission_ratio_ = std::stof(info_.hardware_parameters.at("transmission_ratio")); 
        track_ = std::stof(info_.hardware_parameters.at("track"));
        wheel_base_ = std::stof(info_.hardware_parameters.at("wheel_base"));
    }
    catch(const std::out_of_range &e)
    {
        transmission_ratio_ = 1.0;
        return CallbackReturn::SUCCESS;
    }
    
    // velocity_commands_.reserve(info_.joints.size());    // Get No. velocity_commands = No. joints
    velocity_commands_.reserve(2);
    position_commands_.reserve(2);
    velocity_states_.reserve(2);
    position_states_.reserve(4);  
    last_run_ = rclcpp::Clock().now();      

    // Get Data From Yaml file
    std::string yaml_file = std::experimental::filesystem::path(
        ament_index_cpp::get_package_share_directory("ugv24_firmware") + "/lookup_table.yaml"
    ).string();

    try
    {
        YAML::Node config = YAML::LoadFile(yaml_file);
        servo_ = config["lookup_table"]["servo"].as<std::vector<double>>();
        right_steer_joint_ = config["lookup_table"]["right_steer_joint"].as<std::vector<double>>();
        left_steer_joint_ = config["lookup_table"]["left_steer_joint"].as<std::vector<double>>();

        if ((servo_.size() != right_steer_joint_.size()) || (servo_.size() != left_steer_joint_.size())) {
            RCLCPP_ERROR(rclcpp::get_logger("UGV24Interface"),
                        "No. servo_ vs right_steer_joint_ (left_steer_joint_) does not match in file lookup_table.yaml!");
            return hardware_interface::CallbackReturn::ERROR;
        }
    }
    catch(const std::exception& e)
    {
        RCLCPP_ERROR(rclcpp::get_logger("UGV24Interface"),
                   "Error While Reading lookup_table.yaml: %s", e.what());
        return hardware_interface::CallbackReturn::ERROR;
    }
    
    // -------------------- DEBUG
    last_log_cmd_time_ = rclcpp::Clock().now();
    last_log_state_time_ = rclcpp::Clock().now();
    // -------------------- DEBUG END

    return CallbackReturn::SUCCESS;
} 

std::vector<hardware_interface::StateInterface> UGV24Interface::export_state_interfaces()
{
    std::vector<hardware_interface::StateInterface> state_interfaces; 
    for (size_t i = 0; i < 2; i++)
    {
        state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY, &velocity_states_[i]));
    }
    for (size_t i = 0; i < info_.joints.size(); i++)        
    {
        state_interfaces.emplace_back(hardware_interface::StateInterface(info_.joints[i].name,
            hardware_interface::HW_IF_POSITION, &position_states_[i]));       
    }

    return state_interfaces; 
}

std::vector<hardware_interface::CommandInterface> UGV24Interface::export_command_interfaces()
{
    std::vector<hardware_interface::CommandInterface> command_interfaces;
        for (size_t i = 0; i < 2; i++)
    {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[i].name,
            hardware_interface::HW_IF_VELOCITY, &velocity_commands_[i]));
    }
    for (size_t i = 2; i < info_.joints.size(); i++)
    {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(info_.joints[i].name,
            hardware_interface::HW_IF_POSITION, &position_commands_[i-2]));
    }

    return command_interfaces;
}

CallbackReturn UGV24Interface::on_activate(const rclcpp_lifecycle::State &previous_state)
{
    RCLCPP_INFO(rclcpp::get_logger("UGV24Interface"), "Starting UGV hardware...");
    velocity_commands_ = {0.0, 0.0};
    position_commands_ = {0.0, 0.0};
    velocity_states_ = {0.0, 0.0};
    position_states_ = {0.0, 0.0, 0.0, 0.0};            

    try
    {
        arduino_.Open(port_);
        arduino_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
    }
    catch(...)
    {
        RCLCPP_FATAL_STREAM(rclcpp::get_logger("UGV24Interface"), "Something went wrong while interacting with port" << port_);
        return CallbackReturn::FAILURE;
    }

    RCLCPP_INFO(rclcpp::get_logger("UGV24Interface"), "Hardware started, ready to take commands");
    return CallbackReturn::SUCCESS;    
}

CallbackReturn UGV24Interface::on_deactivate(const rclcpp_lifecycle::State &previous_state)
{
    RCLCPP_INFO(rclcpp::get_logger("UGV24Interface"), "Stopping UGV hardware...");
    if (arduino_.IsOpen())
    {
        try
        {
            arduino_.Close();
        }
        catch(...)
        {
            RCLCPP_FATAL_STREAM(rclcpp::get_logger("UGV24Interface"), "Something went wrong while closing the port " << port_);
            return CallbackReturn::FAILURE;
        }
    }
    RCLCPP_INFO(rclcpp::get_logger("UGV24Interface"), "Hardware stopped");
    return CallbackReturn::SUCCESS;
}

hardware_interface::return_type UGV24Interface::read(const rclcpp::Time & time, const rclcpp::Duration & period)
{
    if (arduino_.IsDataAvailable())
    {
        auto dt = (rclcpp::Clock().now() - last_run_).seconds();
        std::string message;
        arduino_.ReadLine(message);
        std::stringstream ss(message);
        std::string res;
        while (std::getline(ss, res, ','))
        {
            if (res.at(0) == 'r')  
            {
                velocity_states_.at(0) = std::stod(res.substr(1, res.size())) / transmission_ratio_;
                position_states_.at(0) += velocity_states_.at(0) * dt;        
            }
            else if (res.at(0) == 'l')
            {
                velocity_states_.at(1) = std::stod(res.substr(1, res.size())) / transmission_ratio_;
                position_states_.at(1) += velocity_states_.at(1) * dt;
            }
            else if (res.at(0) == 's')
            {
                position_states_.at(2) = convert_angle(std::stod(res.substr(1, res.size())), servo_, right_steer_joint_);
                position_states_.at(3) = convert_angle(std::stod(res.substr(1, res.size())), servo_, left_steer_joint_);      
            }
        }

        // -------------------- DEBUG
        // rclcpp::Time now_state = rclcpp::Clock().now();
        // if (now_state - last_log_state_time_ >= rclcpp::Duration::from_seconds(1.0)) 
        // {
        //     RCLCPP_INFO_STREAM(rclcpp::get_logger("UGV24Interface"), "State string to ROS2: " << ss.str());
        //     last_log_state_time_ = now_state;
        // }
        // -------------------- DEBUG END

        last_run_ = rclcpp::Clock().now();
    } 
    
    return hardware_interface::return_type::OK;
}

hardware_interface::return_type UGV24Interface::write(const rclcpp::Time & time, const rclcpp::Duration & period)
{
    std::stringstream message_stream;
    std::string rear_right_motor_sign = velocity_commands_.at(0) >= 0 ? "+" : "-";
    std::string rear_left_motor_sign = velocity_commands_.at(1) >= 0 ? "+" : "-";    
    std::string compensate_zeros_rear_right_motor = "";
    std::string compensate_zeros_rear_left_motor = "";

    if ((std::abs(velocity_commands_.at(0)) * transmission_ratio_) < 10.0)
    {
        compensate_zeros_rear_right_motor = "0";
    } 
    else
    {
        compensate_zeros_rear_right_motor = "";
    }

    if ((std::abs(velocity_commands_.at(1)) * transmission_ratio_) < 10.0)
    {
        compensate_zeros_rear_left_motor = "0";
    } 
    else
    {
        compensate_zeros_rear_left_motor = "";
    }

    servo_write_ = (convert_angle(position_commands_.at(0), right_steer_joint_, servo_) + convert_angle(position_commands_.at(1), left_steer_joint_, servo_)) / 2;
    message_stream << std::fixed << std::setprecision(3) << "r" << rear_right_motor_sign <<
        compensate_zeros_rear_right_motor << std::abs(velocity_commands_.at(0)) * transmission_ratio_ << 
            ",l" << rear_left_motor_sign << compensate_zeros_rear_left_motor << std::abs(velocity_commands_.at(1)) * transmission_ratio_ << 
                ",s" << "+0" << servo_write_ << ",";

    // -------------------- DEBUG
    // rclcpp::Time now_cmd = rclcpp::Clock().now();
    // if (now_cmd - last_log_cmd_time_ >= rclcpp::Duration::from_seconds(1.0)) 
    // {
    //     RCLCPP_INFO_STREAM(rclcpp::get_logger("UGV24Interface"), "Command string to Arduino: " << message_stream.str());
    //     if (velocity_commands_.at(0) == velocity_commands_.at(1))
    //     {
    //         RCLCPP_INFO_STREAM(rclcpp::get_logger("UGV24Interface"), "Re left wheel vel and Re right wheel vel are the same!");
    //     } else {
    //         RCLCPP_INFO_STREAM(rclcpp::get_logger("UGV24Interface"), "Re RIGHT wheel vel: " << std::to_string(velocity_commands_.at(0)) <<
    //             "; Re LEFT wheel vel: " << std::to_string(velocity_commands_.at(1)));
    //     }
    //     last_log_cmd_time_ = now_cmd;
    // }
    // -------------------- DEBUG END

    try
    {
        arduino_.Write(message_stream.str());
    }
    catch(...)
    {
        RCLCPP_ERROR_STREAM(rclcpp::get_logger("UGV24Interface"), "Something went wrong while sending the message " <<
            message_stream.str() << "on the port" << port_);
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK; 
}

double UGV24Interface::convert_angle(const double &key_value, const std::vector<double> &input_angle, const std::vector<double> &output_angle)
{
    // Validation
    if (input_angle.empty() || output_angle.empty() || input_angle.size() != output_angle.size()) {
        throw std::runtime_error("Wrong Data From lookup_table.yaml!");
    }  
    // Looking for a value not less than key_value
    auto found_value = std::lower_bound(input_angle.begin(), input_angle.end(), key_value);   
    // Get index of found_value 
    size_t index_high = std::distance(input_angle.begin(), found_value);

    if (found_value == input_angle.begin()) {
        return output_angle.front();
    }
    else if (found_value == input_angle.end()) {
        return output_angle.back();
    }
    else {
        size_t index_low = index_high - 1; // The element right before
        // Which is nearest to key_value
        if (std::fabs(key_value - input_angle[index_low]) <= std::fabs(key_value - input_angle[index_high])) {
            return output_angle[index_low];
        } else {
            return output_angle[index_high];
        }
    }  
}

double UGV24Interface::acot(const double &angle){
    return PI/2 - atan(angle);
}
}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(ugv24_firmware::UGV24Interface, hardware_interface::SystemInterface);
