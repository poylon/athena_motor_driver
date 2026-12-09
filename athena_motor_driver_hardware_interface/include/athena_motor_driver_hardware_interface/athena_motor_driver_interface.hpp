#ifndef ATHENA_MOTOR_DRIVER_HARDWARE_INTERFACE_ATHENA_MOTOR_DRIVER_HARDWARE_INTERFACE_H
#define ATHENA_MOTOR_DRIVER_HARDWARE_INTERFACE_ATHENA_MOTOR_DRIVER_HARDWARE_INTERFACE_H


#include "hardware_interface/actuator_interface.hpp"
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>
#include <athena_motor_interface/athena_motor_interfaces.h>
#include <athena_motor_interface/msg/debug_data.hpp>
#include <athena_motor_interface/msg/full_motor_status.hpp>
#include "crosstalk_lib_serial_wrapper.hpp"
#include <athena_motor_interface/athena_motor_interfaces.h>
#include <athena_motor_interface/msg/torque_command.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <libserial/SerialPort.h>
#include <athena_motor_interface/msg/debug_data.hpp>
#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include <hector_ros2_utils/node.hpp>
#include "hardware_interface/system_interface.hpp"


namespace athena_hardware_interface{
    class AthenaHardwareInterface: public hardware_interface::SystemInterface{
        public:
            AthenaHardwareInterface();
            hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override;
            hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
            hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
            hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
            hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
            hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;
            std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
            std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

        private:
            void onReboot( const std_srvs::srv::Trigger::Request::SharedPtr request,
                            const std_srvs::srv::Trigger::Response::SharedPtr response );

            void update();
            void updateSettings();
            void declareMicroControllerParameters();
            void loadFloatParam(const std::string &name, float &target);
            void loadIntParam(const std::string &name, int &target);
            void loadStringParam(const std::string &name, std::string &target);
            void loadBoolParam(const std::string &name, bool &target);

            rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reboot_service_;
            rclcpp::Publisher<athena_motor_interface::msg::DebugData>::SharedPtr debug_pub_;

            rclcpp::TimerBase::SharedPtr timer_;
            // Serial communication
            std::chrono::steady_clock::time_point last_setup_attempt_;
            std::unique_ptr<LibSerial::SerialPort> serial_;
            using CrossTalker = crosstalk::CrossTalker<4096, 2048>;
            std::unique_ptr<CrossTalker> cross_talker_;
            std::string port_name_ = "/dev/tty_drive_motor_controller";
            int baud_rate_ = 115200;
            double wheel_radius_ = 0.07;
            PIDGains left_velocity_pid_gains_;
            PIDGains right_velocity_pid_gains_;
            PIDGains left_position_pid_gains_;
            PIDGains right_position_pid_gains_;
            // Feed-forward control parameters for velocity control
            float left_velocity_feed_forward_k_v_ = 0.0f;
            float left_velocity_feed_forward_k_s_ = 0.0f;
            float right_velocity_feed_forward_k_v_ = 0.0f;
            float right_velocity_feed_forward_k_s_ = 0.0f;
            float left_velocity_feed_forward_k_s_rotational_ = 0.0f;
            float right_velocity_feed_forward_k_s_rotational_ = 0.0f;
            bool pid_updated_ = false;
            bool debug_ = false;
            bool disable_acceleration_limiting_ = false;
            bool torque_mode_ = false;
            bool is_moving_ = false;
            bool invert_forward_direction_ = false;



            std::vector<double> hw_commands_velocities_;
            std::vector<double> hw_commands_torque_;

            std::vector<double> hw_states_positions_;
            std::vector<double> hw_states_velocities_;
            std::vector<double> hw_states_velocity_high_;
            std::vector<double> hw_states_velocity_low_;
            std::vector<double> hw_states_torque_;
            std::vector<double> hw_states_acceleration_;
            std::vector<double> hw_states_temperature_;
            std::vector<double> hw_states_mode_;
            std::vector<double> hw_states_error_;



    };  
}

#endif