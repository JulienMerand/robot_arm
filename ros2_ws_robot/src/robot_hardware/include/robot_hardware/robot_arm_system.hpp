// ros2_control hardware interface of the robot arm: talks to the Arduino Due
// firmware (arduino_code/robot_firmware) over a serial link.
//
// Every control cycle (100 Hz):
//   read()  : takes the latest MSG_STATE (joint positions/velocities from the
//             step counts) and MSG_ENCODERS frames sent by the firmware;
//   write() : sends the position + velocity commands of the controllers (MSG_SETPOINT).
//
// Interfaces (declared in the <ros2_control> tag, see robot_moveit_config):
//   - 6 arm joints, in order J1..J6, firmware order:
//       command: position, velocity
//       state:   position, velocity, and optional encoder_position (J1..J5)
//   - optional 7th joint, the gripper servo:
//       command: position; state: position (= last command, the servo has no feedback)
//   - optional GPIO "motors": command and state "enable" (1 = powered, 0 = released)
//
// Hardware parameters: port (/dev/ttyACM0), baud_rate (250000),
//   connect_timeout (5.0 s), state_timeout (0.5 s), zero_on_start (true).
#pragma once

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "robot_hardware/protocol.hpp"
#include "robot_hardware/serial_port.hpp"

namespace robot_hardware
{

class RobotArmSystem : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RobotArmSystem)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr size_t kArmJoints = 6;
  static constexpr size_t kEncoders = 5;

  // Read the serial port and handle every complete frame. Returns false on a port error.
  bool poll_serial();
  void handle_frame();
  bool send(uint8_t type, const void * payload, uint8_t len);
  bool send_setpoint(bool hold);
  // Wait until `count` new MSG_STATE frames arrived, at most timeout_s.
  bool wait_for_states(int count, double timeout_s);

  rclcpp::Logger logger_ = rclcpp::get_logger("RobotArmSystem");

  // Parameters
  std::string port_ = "/dev/ttyACM0";
  int baud_rate_ = 250000;
  double connect_timeout_ = 5.0;
  double state_timeout_ = 0.5;
  bool zero_on_start_ = true;

  // Interface storage
  std::array<double, kArmJoints> pos_state_{}, vel_state_{}, pos_cmd_{}, vel_cmd_{};
  std::array<double, kEncoders> encoder_state_;  // NaN until read, and while not answering
  std::array<bool, kArmJoints> has_encoder_interface_{};
  bool has_gripper_ = false;
  double gripper_cmd_ = 0.0, gripper_state_ = 0.0, gripper_vel_state_ = 0.0;
  bool has_gripper_velocity_state_ = false;
  bool has_motors_gpio_ = false;
  double motors_cmd_ = 1.0, motors_state_ = 1.0;

  // Link state
  SerialPort serial_;
  protocol::Parser parser_;
  unsigned long state_count_ = 0;
  uint8_t flags_ = 0;
  std::array<uint8_t, kEncoders> encoder_error_{};
  std::chrono::steady_clock::time_point last_state_time_;
  double sent_motors_ = 1.0;  // last MSG_ENABLE sent
  bool syncing_ = false;      // motors just powered: wait for the resynced position
  std::chrono::steady_clock::time_point last_saturation_warning_;
};

}  // namespace robot_hardware
