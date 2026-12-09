#include "pluginlib/class_list_macros.hpp"
#include "athena_motor_driver_hardware_interface/athena_motor_driver_interface.hpp"


using namespace std::chrono_literals;
using namespace hector;

namespace athena_hardware_interface{
    AthenaHardwareInterface::AthenaHardwareInterface(){
        reboot_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
            "~/reboot",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr request,
                    std_srvs::srv::Trigger::Response::SharedPtr response) {
                onReboot(request, response);
            });
        if ( debug_ ) {
            debug_pub_ = get_node()->create_publisher<athena_motor_interface::msg::DebugData>( "~/debug_data", 1 );
        }
    }

    hardware_interface::CallbackReturn AthenaHardwareInterface::on_init(const hardware_interface::HardwareComponentInterfaceParams & params) {
        if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
            return hardware_interface::CallbackReturn::ERROR;
        }
        const size_t n = info_.joints.size();
        if (n != 4) {
            RCLCPP_FATAL(get_logger(), "Expected 4 joints (FL, FR, RL, RR), got %zu", n);
            return hardware_interface::CallbackReturn::ERROR;
        }
        hw_commands_velocities_.assign(n, 0.0);
        hw_commands_torque_.assign(n, 0.0);
        hw_states_positions_.assign(n, 0.0);
        hw_states_velocities_.assign(n, 0.0);
        hw_states_velocity_high_.assign(n, 0.0);
        hw_states_velocity_low_.assign(n, 0.0);
        hw_states_torque_.assign(n, 0.0);
        hw_states_acceleration_.assign(n, 0.0);
        hw_states_temperature_.assign(n, 0.0);
        hw_states_mode_.assign(n, 0.0);
        hw_states_error_.assign(n, 0.0);
        loadIntParam("baud_rate", baud_rate_);
        loadStringParam("port_name", port_name_);
        declareMicroControllerParameters();
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    
    hardware_interface::CallbackReturn AthenaHardwareInterface::on_configure(const rclcpp_lifecycle::State & previous_state) {
        std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
        if ( now - last_setup_attempt_ < 5s ) {
            // Only reattempt to set up the serial port 5 seconds
            return hardware_interface::CallbackReturn::ERROR;
        }
        last_setup_attempt_ = now;
        try {
            serial_ = std::make_unique<LibSerial::SerialPort>();
            if ( serial_->Open( port_name_ ); !serial_->IsOpen() ) {
                RCLCPP_ERROR( get_logger(), "Failed to open serial port." );
                return hardware_interface::CallbackReturn::ERROR;
            }
            serial_->SetBaudRate( LibSerial::BaudRate::BAUD_1152000 );
            RCLCPP_INFO( get_logger(), "Serial port '%s' configured with baud rate %d", port_name_.c_str(),
                        baud_rate_ );
            cross_talker_ =
                std::make_unique<CrossTalker>( std::make_unique<crosstalk::LibSerialWrapper>( *serial_ ) );
            pid_updated_ = true; // Force PID update on first run
            updateSettings();
            return hardware_interface::CallbackReturn::SUCCESS;
        } catch ( const std::exception &e ) {
            RCLCPP_ERROR( get_logger(), "Failed to initialize serial port: %s", e.what() );
            serial_.reset();
            cross_talker_.reset();
            return hardware_interface::CallbackReturn::ERROR;
        }        
    }
    
    hardware_interface::CallbackReturn AthenaHardwareInterface::on_activate(const rclcpp_lifecycle::State & previous_state) {
        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn AthenaHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & previous_state) {
        serial_->Close();
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    
    hardware_interface::return_type AthenaHardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration & period) {
        if (!serial_ || !serial_->IsOpen()) {
            return hardware_interface::return_type::ERROR;
        }
        try {
            std::vector<uint8_t> buffer;
            cross_talker_->processSerialData();
            std::optional<FullMotorStatus> full_motor_status;

            while (cross_talker_->available() || cross_talker_->hasObject()) {
                if (cross_talker_->available() > 0) {
                    buffer.resize(cross_talker_->available());
                    size_t bytes_read = cross_talker_->read(buffer.data(), buffer.size());
                    RCLCPP_DEBUG_STREAM(get_logger(), "Non-object serial data: " << std::string((const char *)buffer.data(), bytes_read));
                }
                cross_talker_->processSerialData(false);

                if (!cross_talker_->hasObject()) {
                    break;
                }

                switch (cross_talker_->getObjectId()) {
                    case crosstalk::object_id<FullMotorStatus>(): {
                        FullMotorStatus status;
                        auto result = cross_talker_->readObject(status);
                        if (result == crosstalk::ReadResult::Success) {
                            if (!full_motor_status) {
                                full_motor_status = status;
                            } else {
                                if (status.front_left.valid)  full_motor_status->front_left  = status.front_left;
                                if (status.front_right.valid) full_motor_status->front_right = status.front_right;
                                if (status.rear_left.valid)   full_motor_status->rear_left   = status.rear_left;
                                if (status.rear_right.valid)  full_motor_status->rear_right  = status.rear_right;
                            }
                        }
                        break;
                    }
                    case crosstalk::object_id<MotorError>(): {
                        MotorError error;
                        if (cross_talker_->readObject(error) == crosstalk::ReadResult::Success) {
                            RCLCPP_ERROR(get_logger(), "Motor error: %d", static_cast<int>(error.error));
                        }
                        break;
                    }
                    case crosstalk::object_id<AckCommand>(): {
                        AckCommand ack;
                        if (cross_talker_->readObject(ack) == crosstalk::ReadResult::Success) {
                            if (ack.type == CommandType::CHANGE_PID_GAINS) {
                                RCLCPP_INFO(get_logger(), "PID gains updated.");
                            }
                            if ( ack.type == CommandType::CHANGE_PID_GAINS ) {
                                RCLCPP_INFO( get_logger(), "PID gains updated." );
                            } else if ( ack.type == CommandType::UPDATE_SETTINGS ) {
                                RCLCPP_INFO( get_logger(), "Settings updated." );
                            } else if ( ack.type == CommandType::TEENSY_REBOOT ) {
                                RCLCPP_INFO( get_logger(), "Teensy reboot command acknowledged." );
                                serial_->Close();
                            } else if ( ack.type != CommandType::MOTOR_COMMAND ) {
                                RCLCPP_WARN_THROTTLE( get_logger(), *get_clock(), 5000, "Received ACK for unknown command type: %d", static_cast<int>( ack.type ) );
                            }
                        }
                        break;
                    }
                }
            }

            if (full_motor_status) {
                if (full_motor_status->front_left.valid) {
                    hw_states_torque_[0]  = full_motor_status->front_left.torque;
                    hw_states_velocity_high_[0]  = full_motor_status->front_left.velocity_high;
                    hw_states_velocity_low_[0]  = full_motor_status->front_left.velocity_low;
                    hw_states_velocities_[0]  = full_motor_status->front_left.velocity_low;
                    hw_states_positions_[0]  = full_motor_status->front_left.position;
                    hw_states_acceleration_[0]  = full_motor_status->front_left.acceleration;
                    hw_states_temperature_[0]  = full_motor_status->front_left.temperature;
                    hw_states_mode_[0]  = double(full_motor_status->front_left.mode);
                    hw_states_error_[0] = double(full_motor_status->front_left.error);
                }
                if (full_motor_status->front_right.valid) {
                    hw_states_torque_[1]  = full_motor_status->front_right.torque;
                    hw_states_velocity_high_[1]  = full_motor_status->front_right.velocity_high;
                    hw_states_velocity_low_[1]  = full_motor_status->front_right.velocity_low;
                    hw_states_velocities_[1]  = full_motor_status->front_right.velocity_low;
                    hw_states_positions_[1]  = full_motor_status->front_right.position;
                    hw_states_acceleration_[1]  = full_motor_status->front_right.acceleration;
                    hw_states_temperature_[1]  = full_motor_status->front_right.temperature;
                    hw_states_mode_[1]  = double(full_motor_status->front_right.mode);
                    hw_states_error_[1] = double(full_motor_status->front_right.error);
                }
                if (full_motor_status->rear_left.valid) {
                    hw_states_torque_[2]  = full_motor_status->rear_left.torque;
                    hw_states_velocity_high_[2]  = full_motor_status->rear_left.velocity_high;
                    hw_states_velocity_low_[2]  = full_motor_status->rear_left.velocity_low;
                    hw_states_velocities_[2]  = full_motor_status->rear_left.velocity_low;
                    hw_states_positions_[2]  = full_motor_status->rear_left.position;
                    hw_states_acceleration_[2]  = full_motor_status->rear_left.acceleration;
                    hw_states_temperature_[2]  = full_motor_status->rear_left.temperature;
                    hw_states_mode_[2]  = double(full_motor_status->rear_left.mode);
                    hw_states_error_[2] = double(full_motor_status->rear_left.error);
                }
                if (full_motor_status->rear_right.valid) {
                    hw_states_torque_[3]  = full_motor_status->rear_right.torque;
                    hw_states_velocity_high_[3]  = full_motor_status->rear_right.velocity_high;
                    hw_states_velocity_low_[3]  = full_motor_status->rear_right.velocity_low;
                    hw_states_velocities_[3]  = full_motor_status->rear_right.velocity_low;
                    hw_states_positions_[3]  = full_motor_status->rear_right.position;
                    hw_states_acceleration_[3]  = full_motor_status->rear_right.acceleration;
                    hw_states_temperature_[3]  = full_motor_status->rear_right.temperature;
                    hw_states_mode_[3]  = double(full_motor_status->rear_right.mode);
                    hw_states_error_[3] = double(full_motor_status->rear_right.error);
                }
            }
        } catch (const std::exception & e) {
            RCLCPP_ERROR(rclcpp::get_logger("AthenaHardwareInterface"), "Read exception: %s", e.what());
            return hardware_interface::return_type::ERROR;
        }

        return hardware_interface::return_type::OK;



    }
   
    hardware_interface::return_type AthenaHardwareInterface::write(const rclcpp::Time & time, const rclcpp::Duration & period) {
        if (!serial_ || !serial_->IsOpen()) {
            return hardware_interface::return_type::ERROR;
        }
        try {
            MotorCommand command = torque_mode_
            ? MotorCommand::Torque(hw_commands_torque_[0], hw_commands_torque_[1])
            : MotorCommand::Velocity(hw_commands_velocities_[0], hw_commands_velocities_[1]);

            auto result = cross_talker_->sendObject(command);
            if (result != crosstalk::WriteResult::Success) {
                RCLCPP_ERROR_STREAM(get_logger(), "Failed to send MotorCommand: " << crosstalk::to_string(result));
            }

            if (pid_updated_){
                pid_updated_ = false;
                ChangePIDGainsCommand command( left_velocity_pid_gains_, right_velocity_pid_gains_,
                                                left_position_pid_gains_, right_position_pid_gains_ );
                command.left_velocity_feed_forward_k_v = left_velocity_feed_forward_k_v_;
                command.left_velocity_feed_forward_k_s = left_velocity_feed_forward_k_s_;
                command.right_velocity_feed_forward_k_v = right_velocity_feed_forward_k_v_;
                command.right_velocity_feed_forward_k_s = right_velocity_feed_forward_k_s_;
                command.left_velocity_feed_forward_k_s_rotational = left_velocity_feed_forward_k_s_rotational_;
                command.right_velocity_feed_forward_k_s_rotational =
                    right_velocity_feed_forward_k_s_rotational_;
                auto result = cross_talker_->sendObject( command );
                if ( result == crosstalk::WriteResult::Success ) {
                    RCLCPP_INFO( get_logger(), "Sending request to update PID Gains." );
                    RCLCPP_INFO( get_logger(),
                                "Velocity:\n  Left: k_p=%f, K_i=%f, k_d=%f\n  Right: k_p=%f, K_i=%f, k_d=%f",
                                left_velocity_pid_gains_.k_p, left_velocity_pid_gains_.k_i,
                                left_velocity_pid_gains_.k_d, right_velocity_pid_gains_.k_p,
                                right_velocity_pid_gains_.k_i, right_velocity_pid_gains_.k_d );
                    RCLCPP_INFO( get_logger(),
                                "Position:\n  Left: k_p=%f, K_i=%f, k_d=%f\n  Right: k_p=%f, K_i=%f, k_d=%f",
                                left_position_pid_gains_.k_p, left_position_pid_gains_.k_i,
                                left_position_pid_gains_.k_d, right_position_pid_gains_.k_p,
                                right_position_pid_gains_.k_i, right_position_pid_gains_.k_d );
                    RCLCPP_INFO( get_logger(),
                                "Velocity Feed-Forward:\n  Left: k_v=%f, k_s=%f, k_s_rotational=%f\n  Right: "
                                "k_v=%f, k_s=%f, k_s_rotational=%f",
                                left_velocity_feed_forward_k_v_, left_velocity_feed_forward_k_s_,
                                left_velocity_feed_forward_k_s_rotational_, right_velocity_feed_forward_k_v_,
                                right_velocity_feed_forward_k_s_, right_velocity_feed_forward_k_s_rotational_ );
                    RCLCPP_INFO( get_logger(), "You should see 'PID Gains updated.' next, if it worked." );

                } else {
                    RCLCPP_ERROR_STREAM( get_logger(), "Failed to send ChangePIDGainsCommand object. Error:"
                                                        << crosstalk::to_string( result ) );
                }
            }
        } catch (const std::exception & e) {
            RCLCPP_ERROR(rclcpp::get_logger("AthenaHardwareInterface"), "Write exception: %s", e.what());
            return hardware_interface::return_type::ERROR;
        }

        return hardware_interface::return_type::OK;
    }

    void AthenaHardwareInterface::loadBoolParam( const std::string &name, bool &target )
    {
        auto it = info_.hardware_parameters.find( name );
        if ( it != info_.hardware_parameters.end() ) {
            const std::string &val = it->second;
            target = ( val == "true" || val == "True" || val == "TRUE" || val == "1" );
        }
    }

    void AthenaHardwareInterface::loadFloatParam( const std::string &name, float &target )
    {
        auto it = info_.hardware_parameters.find( name );
        if ( it != info_.hardware_parameters.end() ) {
            try {
                target = std::stof( it->second );
            } catch ( const std::exception &e ) {
                RCLCPP_ERROR( get_logger(), "Failed to parse float param '%s' ('%s'): %s",
                            name.c_str(), it->second.c_str(), e.what() );
            }
        }
    }
    
    void AthenaHardwareInterface::loadIntParam( const std::string &name, int &target )
    {
        auto it = info_.hardware_parameters.find( name );
        if ( it != info_.hardware_parameters.end() ) {
            try {
                target = std::stoi( it->second );
            } catch ( const std::exception &e ) {
                RCLCPP_ERROR( get_logger(), "Failed to parse float param '%s' ('%s'): %s",
                            name.c_str(), it->second.c_str(), e.what() );
            }
        }
    }
    
    void AthenaHardwareInterface::loadStringParam( const std::string &name, std::string &target )
    {
        auto it = info_.hardware_parameters.find( name );
        if ( it != info_.hardware_parameters.end() ) {
            try {
                target = std::string( it->second );
            } catch ( const std::exception &e ) {
                RCLCPP_ERROR( get_logger(), "Failed to parse float param '%s' ('%s'): %s",
                            name.c_str(), it->second.c_str(), e.what() );
            }
        }
    }

    void AthenaHardwareInterface::declareMicroControllerParameters()
    {
        loadBoolParam( "enable_debug", debug_ );
        loadBoolParam( "disable_acceleration_limiting", disable_acceleration_limiting_ );
        loadBoolParam( "enable_torque_mode", torque_mode_ );
        loadBoolParam( "invert_forward_direction", invert_forward_direction_ );

        loadFloatParam( "left_velocity_pid.k_p", left_velocity_pid_gains_.k_p );
        loadFloatParam( "left_velocity_pid.k_i", left_velocity_pid_gains_.k_i );
        loadFloatParam( "left_velocity_pid.k_d", left_velocity_pid_gains_.k_d );
        loadFloatParam( "right_velocity_pid.k_p", right_velocity_pid_gains_.k_p );
        loadFloatParam( "right_velocity_pid.k_i", right_velocity_pid_gains_.k_i );
        loadFloatParam( "right_velocity_pid.k_d", right_velocity_pid_gains_.k_d );

        loadFloatParam( "left_position_pid.k_p", left_position_pid_gains_.k_p );
        loadFloatParam( "left_position_pid.k_i", left_position_pid_gains_.k_i );
        loadFloatParam( "left_position_pid.k_d", left_position_pid_gains_.k_d );
        loadFloatParam( "right_position_pid.k_p", right_position_pid_gains_.k_p );
        loadFloatParam( "right_position_pid.k_i", right_position_pid_gains_.k_i );
        loadFloatParam( "right_position_pid.k_d", right_position_pid_gains_.k_d );

        loadFloatParam( "left_velocity_feed_forward.k_v", left_velocity_feed_forward_k_v_ );
        loadFloatParam( "left_velocity_feed_forward.k_s", left_velocity_feed_forward_k_s_ );
        loadFloatParam( "right_velocity_feed_forward.k_v", right_velocity_feed_forward_k_v_ );
        loadFloatParam( "right_velocity_feed_forward.k_s", right_velocity_feed_forward_k_s_ );
        loadFloatParam( "left_velocity_feed_forward.k_s_rotational", left_velocity_feed_forward_k_s_rotational_ );
        loadFloatParam( "right_velocity_feed_forward.k_s_rotational", right_velocity_feed_forward_k_s_rotational_ );

        /*hector::declare_reconfigurable_parameter(
            "enable_debug", std::ref( debug_ ), "Enable debug data collection and publishing",
            hector::ParameterOptions<bool>().onUpdate( [this]( const auto &value ) {
                RCLCPP_INFO( get_logger(), "Setting Debug mode to: %s", value ? "enabled" : "disabled" );
                if ( value && !debug_pub_ ) {
                    debug_pub_ = get_node()->create_publisher<athena_motor_interface::msg::DebugData>( "~/debug_data", 1 );
                }
                updateSettings();
            } ) );
        declare_reconfigurable_parameter(
            "disable_acceleration_limiting", std::ref( disable_acceleration_limiting_ ),
            "Only for PID tuning. NEVER check for normal operation!",
            hector::ParameterOptions<bool>().onUpdate( [this]( const auto &value ) {
                RCLCPP_INFO( get_logger(), "Setting acceleration limiting to: %s",
                            value ? "disabled" : "enabled" );
                updateSettings();
            } ) );
        declare_reconfigurable_parameter(
            "enable_torque_mode", std::ref( torque_mode_ ),
            "Use torque commands instead of velocity commands (ignores cmd_vel topic when active)" );
        declare_reconfigurable_parameter( "invert_forward_direction", std::ref( invert_forward_direction_ ),
                                            "Invert the forward direction of the robot" );
        hector::ParameterOptions<float> pid_options =
            hector::ParameterOptions<float>()
                .onValidate( []( const auto &value ) { return value >= 0; } )
                .onUpdate( [this]( const auto & ) { pid_updated_ = true; } );
        declare_reconfigurable_parameter( "left_velocity_pid.k_p", std::ref( left_velocity_pid_gains_.k_p ),
                                            "Left P-Gain", pid_options );
        declare_reconfigurable_parameter( "left_velocity_pid.k_i", std::ref( left_velocity_pid_gains_.k_i ),
                                            "Left I-Gain", pid_options );
        declare_reconfigurable_parameter( "left_velocity_pid.k_d", std::ref( left_velocity_pid_gains_.k_d ),
                                            "Left D-Gain", pid_options );
        declare_reconfigurable_parameter( "right_velocity_pid.k_p",
                                            std::ref( right_velocity_pid_gains_.k_p ), "Right P-Gain",
                                            pid_options );
        declare_reconfigurable_parameter( "right_velocity_pid.k_i",
                                            std::ref( right_velocity_pid_gains_.k_i ), "Right I-Gain",
                                            pid_options );
        declare_reconfigurable_parameter( "right_velocity_pid.k_d",
                                            std::ref( right_velocity_pid_gains_.k_d ), "Right D-Gain",
                                            pid_options );

        declare_reconfigurable_parameter( "left_position_pid.k_p", std::ref( left_position_pid_gains_.k_p ),
                                            "Left P-Gain", pid_options );
        declare_reconfigurable_parameter( "left_position_pid.k_i", std::ref( left_position_pid_gains_.k_i ),
                                            "Left I-Gain", pid_options );
        declare_reconfigurable_parameter( "left_position_pid.k_d", std::ref( left_position_pid_gains_.k_d ),
                                            "Left D-Gain", pid_options );
        declare_reconfigurable_parameter( "right_position_pid.k_p",
                                            std::ref( right_position_pid_gains_.k_p ), "Right P-Gain",
                                            pid_options );
        declare_reconfigurable_parameter( "right_position_pid.k_i",
                                            std::ref( right_position_pid_gains_.k_i ), "Right I-Gain",
                                            pid_options );
        declare_reconfigurable_parameter( "right_position_pid.k_d",
                                            std::ref( right_position_pid_gains_.k_d ), "Right D-Gain",
                                            pid_options );

        declare_reconfigurable_parameter( "left_velocity_feed_forward.k_v",
                                            std::ref( left_velocity_feed_forward_k_v_ ),
                                            "Left velocity feed-forward velocity gain", pid_options );
        declare_reconfigurable_parameter( "left_velocity_feed_forward.k_s",
                                            std::ref( left_velocity_feed_forward_k_s_ ),
                                            "Left velocity feed-forward static friction gain", pid_options );
        declare_reconfigurable_parameter( "right_velocity_feed_forward.k_v",
                                            std::ref( right_velocity_feed_forward_k_v_ ),
                                            "Right velocity feed-forward velocity gain", pid_options );
        declare_reconfigurable_parameter( "right_velocity_feed_forward.k_s",
                                            std::ref( right_velocity_feed_forward_k_s_ ),
                                            "Right velocity feed-forward static friction gain", pid_options );
        declare_reconfigurable_parameter( "left_velocity_feed_forward.k_s_rotational",
                                            std::ref( left_velocity_feed_forward_k_s_rotational_ ),
                                            "Left velocity feed-forward rotational static friction gain",
                                            pid_options );
        declare_reconfigurable_parameter( "right_velocity_feed_forward.k_s_rotational",
                                            std::ref( right_velocity_feed_forward_k_s_rotational_ ),
                                            "Right velocity feed-forward rotational static friction gain",
                                            pid_options );
        */

        if ( debug_ && !debug_pub_ ) {
            debug_pub_ = get_node()->create_publisher<athena_motor_interface::msg::DebugData>( "~/debug_data", 1 );
        }
    }

    void AthenaHardwareInterface::onReboot( const std_srvs::srv::Trigger::Request::SharedPtr,
                                    const std_srvs::srv::Trigger::Response::SharedPtr response )
    {
        RCLCPP_INFO( get_logger(), "Rebooting motor controller..." );
        cross_talker_->sendObject( TeensyRebootCommand{} );
        response->success = true;
    }

    void AthenaHardwareInterface::updateSettings()
    {
        if ( !cross_talker_ )
            return;

        UpdateSettings settings;
        settings.enable_debug = debug_;
        settings.disable_acceleration_limiting = disable_acceleration_limiting_;
        cross_talker_->sendObject( settings );
    }

    std::vector<hardware_interface::StateInterface> AthenaHardwareInterface::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;
        for (size_t i = 0; i < info_.joints.size(); ++i) {
            state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_positions_[i]);
            state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocities_[i]);
            state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_states_torque_[i]);
            state_interfaces.emplace_back(info_.joints[i].name, "velocity_high", &hw_states_velocity_high_[i]);
            state_interfaces.emplace_back(info_.joints[i].name, "velocity_low", &hw_states_velocity_low_[i]);
            state_interfaces.emplace_back(info_.joints[i].name, "acceleration", &hw_states_acceleration_[i]);
            state_interfaces.emplace_back(info_.joints[i].name, "temperature", &hw_states_temperature_[i]);
            state_interfaces.emplace_back(info_.joints[i].name, "mode", &hw_states_mode_[i]);
            state_interfaces.emplace_back(info_.joints[i].name, "error", &hw_states_error_[i]);
        }
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> AthenaHardwareInterface::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;
        for (size_t i = 0; i < info_.joints.size(); ++i) {
            command_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_velocities_[i]);
            command_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_commands_torque_[i]);
        }
        return command_interfaces;
    }


}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(athena_hardware_interface::AthenaHardwareInterface, hardware_interface::SystemInterface)