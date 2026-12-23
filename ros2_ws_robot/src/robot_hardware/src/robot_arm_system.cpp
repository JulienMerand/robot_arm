#include "robot_hardware/robot_arm_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace robot_hardware
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using Clock = std::chrono::steady_clock;

namespace
{
constexpr char kEncoderPosition[] = "encoder_position";
constexpr char kMotorsGpio[] = "motors";
constexpr char kEnable[] = "enable";
constexpr char kZero[] = "zero";
constexpr double kZeroEncodersTimeout = 2.0;   // s, for every encoder to answer
constexpr double kZeroPositionTimeout = 0.5;   // s, for the firmware to report the zero
constexpr double kZeroTolerance = 0.01;        // rad

bool has_interface(const std::vector<hardware_interface::InterfaceInfo> & list, const std::string & name)
{
  for (const auto & i : list) {
    if (i.name == name) {return true;}
  }
  return false;
}

double seconds_since(Clock::time_point t)
{
  return std::chrono::duration<double>(Clock::now() - t).count();
}
}  // namespace

CallbackReturn RobotArmSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  encoder_state_.fill(std::numeric_limits<double>::quiet_NaN());

  // Parameters
  try {
    const auto & p = info_.hardware_parameters;
    if (p.count("port")) {port_ = p.at("port");}
    if (p.count("baud_rate")) {baud_rate_ = std::stoi(p.at("baud_rate"));}
    if (p.count("connect_timeout")) {connect_timeout_ = std::stod(p.at("connect_timeout"));}
    if (p.count("state_timeout")) {state_timeout_ = std::stod(p.at("state_timeout"));}
    if (p.count("zero_on_start")) {zero_on_start_ = p.at("zero_on_start") == "true";}
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Bad hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  // Joints: J1..J6, then the gripper
  if (info_.joints.size() != kArmJoints && info_.joints.size() != kArmJoints + 1) {
    RCLCPP_ERROR(
      logger_, "Expected %zu arm joints (+ 1 gripper joint), got %zu joints", kArmJoints,
      info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < kArmJoints; i++) {
    const auto & joint = info_.joints[i];
    if (joint.command_interfaces.size() != 2 ||
      !has_interface(joint.command_interfaces, HW_IF_POSITION) ||
      !has_interface(joint.command_interfaces, HW_IF_VELOCITY))
    {
      RCLCPP_ERROR(logger_, "Joint '%s' needs the command interfaces position and velocity", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (!has_interface(joint.state_interfaces, HW_IF_POSITION) ||
      !has_interface(joint.state_interfaces, HW_IF_VELOCITY))
    {
      RCLCPP_ERROR(logger_, "Joint '%s' needs the state interfaces position and velocity", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    has_encoder_interface_[i] = has_interface(joint.state_interfaces, kEncoderPosition);
    if (has_encoder_interface_[i] && i >= kEncoders) {
      RCLCPP_ERROR(logger_, "Joint '%s' has no encoder", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  has_gripper_ = info_.joints.size() == kArmJoints + 1;
  if (has_gripper_) {
    const auto & joint = info_.joints[kArmJoints];
    if (joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != HW_IF_POSITION ||
      !has_interface(joint.state_interfaces, HW_IF_POSITION))
    {
      RCLCPP_ERROR(
        logger_, "Gripper joint '%s' needs a position command and a position state", joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    has_gripper_velocity_state_ = has_interface(joint.state_interfaces, HW_IF_VELOCITY);
    // The servo has no feedback: its state starts at the URDF initial value
    for (const auto & s : joint.state_interfaces) {
      if (s.name == HW_IF_POSITION && !s.initial_value.empty()) {
        gripper_state_ = std::stod(s.initial_value);
      }
    }
    gripper_cmd_ = std::numeric_limits<double>::quiet_NaN();
  }

  for (const auto & gpio : info_.gpios) {
    if (gpio.name == kMotorsGpio && has_interface(gpio.command_interfaces, kEnable) &&
      has_interface(gpio.state_interfaces, kEnable) && has_interface(gpio.command_interfaces, kZero) &&
      has_interface(gpio.state_interfaces, kZero))
    {
      has_motors_gpio_ = true;
    } else {
      RCLCPP_ERROR(logger_, "Unknown GPIO '%s' (only '%s' with commands and states '%s' and '%s')",
        gpio.name.c_str(), kMotorsGpio, kEnable, kZero);
      return CallbackReturn::ERROR;
    }
  }

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RobotArmSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (size_t i = 0; i < kArmJoints; i++) {
    const auto & name = info_.joints[i].name;
    interfaces.emplace_back(name, HW_IF_POSITION, &pos_state_[i]);
    interfaces.emplace_back(name, HW_IF_VELOCITY, &vel_state_[i]);
    if (has_encoder_interface_[i]) {
      interfaces.emplace_back(name, kEncoderPosition, &encoder_state_[i]);
    }
  }
  if (has_gripper_) {
    const auto & name = info_.joints[kArmJoints].name;
    interfaces.emplace_back(name, HW_IF_POSITION, &gripper_state_);
    if (has_gripper_velocity_state_) {
      interfaces.emplace_back(name, HW_IF_VELOCITY, &gripper_vel_state_);
    }
  }
  if (has_motors_gpio_) {
    interfaces.emplace_back(kMotorsGpio, kEnable, &motors_state_);
    interfaces.emplace_back(kMotorsGpio, kZero, &zero_state_);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> RobotArmSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (size_t i = 0; i < kArmJoints; i++) {
    const auto & name = info_.joints[i].name;
    interfaces.emplace_back(name, HW_IF_POSITION, &pos_cmd_[i]);
    interfaces.emplace_back(name, HW_IF_VELOCITY, &vel_cmd_[i]);
  }
  if (has_gripper_) {
    interfaces.emplace_back(info_.joints[kArmJoints].name, HW_IF_POSITION, &gripper_cmd_);
  }
  if (has_motors_gpio_) {
    interfaces.emplace_back(kMotorsGpio, kEnable, &motors_cmd_);
    interfaces.emplace_back(kMotorsGpio, kZero, &zero_cmd_);
  }
  return interfaces;
}

CallbackReturn RobotArmSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (!serial_.open(port_, baud_rate_)) {
    RCLCPP_ERROR(logger_, "%s", serial_.error().c_str());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "Opened %s at %d baud, waiting for the robot firmware...", port_.c_str(), baud_rate_);

  // Opening the Due's programming port resets the board: wait for it to boot
  if (!wait_for_states(1, connect_timeout_)) {
    RCLCPP_ERROR(
      logger_, "No state from the robot firmware on %s within %.1f s. Is robot_firmware flashed, "
      "and is the baud rate %d?", port_.c_str(), connect_timeout_, baud_rate_);
    serial_.close();
    return CallbackReturn::ERROR;
  }

  if (zero_on_start_) {
    // The robot is in its home pose: every joint at 0
    if (!send_zero() || !wait_for_states(2, 1.0)) {
      RCLCPP_ERROR(logger_, "The robot firmware did not answer after the position reset");
      serial_.close();
      return CallbackReturn::ERROR;
    }
  }

  motors_state_ = (flags_ & protocol::FLAG_ENABLED) ? 1.0 : 0.0;
  motors_cmd_ = motors_state_;
  sent_motors_ = motors_state_;
  hold_position();
  RCLCPP_INFO(logger_, "Robot firmware connected, motors %s", motors_state_ > 0.5 ? "powered" : "released");
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotArmSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  serial_.close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotArmSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // Start by holding the current position
  hold_position();
  zero_cmd_ = zero_state_ = 0.0;
  zero_asked_ = false;
  zero_step_ = Zero::IDLE;
  last_state_time_ = Clock::now();
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotArmSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Stop where the robot is. The motors stay powered so that the arm does not fall.
  send_setpoint(true);
  return CallbackReturn::SUCCESS;
}

return_type RobotArmSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces, const std::vector<std::string> & stop_interfaces)
{
  for (size_t i = 0; i < kArmJoints; i++) {
    const std::string key = info_.joints[i].name + "/" + HW_IF_POSITION;
    if (std::count(stop_interfaces.begin(), stop_interfaces.end(), key)) {joint_claimed_[i] = false;}
    if (std::count(start_interfaces.begin(), start_interfaces.end(), key)) {joint_claimed_[i] = true;}
  }
  return return_type::OK;
}

return_type RobotArmSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!poll_serial()) {
    RCLCPP_ERROR(logger_, "Serial port error: %s", serial_.error().c_str());
    return return_type::ERROR;
  }
  if (seconds_since(last_state_time_) > state_timeout_) {
    RCLCPP_ERROR(logger_, "No state from the robot firmware for %.2f s", seconds_since(last_state_time_));
    return return_type::ERROR;
  }
  return return_type::OK;
}

return_type RobotArmSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  // Power / release the motors
  if (has_motors_gpio_ && std::isfinite(motors_cmd_)) {
    double want = motors_cmd_ > 0.5 ? 1.0 : 0.0;
    if (want != sent_motors_) {
      uint8_t on = want > 0.5 ? 1 : 0;
      if (!send(protocol::MSG_ENABLE, &on, 1)) {return return_type::ERROR;}
      sent_motors_ = want;
      // When powered again, the firmware takes the joint positions back from the
      // encoders: send no setpoint until that position arrives (see handle_frame)
      syncing_ = on;
      encoder_fresh_.fill(false);
    }
  }

  // The servo has no feedback: its state is the last command
  if (has_gripper_ && std::isfinite(gripper_cmd_)) {
    gripper_state_ = gripper_cmd_;
  }

  if (has_motors_gpio_ && !update_zero()) {return return_type::ERROR;}

  if (syncing_ || zero_step_ != Zero::IDLE) {return return_type::OK;}
  bool released = sent_motors_ < 0.5;
  return send_setpoint(released) ? return_type::OK : return_type::ERROR;
}

bool RobotArmSystem::update_zero()
{
  const bool ask = std::isfinite(zero_cmd_) && zero_cmd_ > 0.5;
  if (!ask) {
    zero_asked_ = false;
    zero_state_ = 0.0;
  } else if (!zero_asked_) {
    zero_asked_ = true;  // one zero per request, refused or not
    if (std::count(joint_claimed_.begin(), joint_claimed_.end(), true)) {
      RCLCPP_ERROR(logger_, "Zero refused: a controller drives the arm, deactivate it first");
    } else if (sent_motors_ < 0.5) {
      RCLCPP_ERROR(logger_, "Zero refused: the motors are released");
    } else {
      zero_step_ = Zero::WAIT_ENCODERS;
      zero_time_ = Clock::now();
      encoder_fresh_.fill(false);
    }
  }

  if (zero_step_ == Zero::WAIT_ENCODERS && !syncing_) {
    // The firmware counts the rotation of an encoder between two good reads. If one
    // did not answer while the arm was moved by hand, it must be read once before the
    // zero: else this rotation is added after it, and the firmware moves the joint.
    // (An encoder that never answered takes its zero at its first read.)
    std::string missing;
    for (size_t i = 0; i < kEncoders; i++) {
      if (!encoder_fresh_[i] && std::isfinite(encoder_state_[i])) {missing += " J" + std::to_string(i + 1);}
    }
    if (missing.empty()) {
      if (!send_zero()) {return false;}
      zero_step_ = Zero::WAIT_POSITION;
      zero_time_ = Clock::now();
    } else if (seconds_since(zero_time_) > kZeroEncodersTimeout) {
      RCLCPP_ERROR(
        logger_, "Zero refused: no answer from the encoder of%s. Launch again to take the zero without it",
        missing.c_str());
      hold_position();
      zero_step_ = Zero::IDLE;
    }
  } else if (zero_step_ == Zero::WAIT_POSITION && seconds_since(zero_time_) > kZeroPositionTimeout) {
    RCLCPP_ERROR(logger_, "The robot firmware did not report the zero");
    hold_position();
    zero_step_ = Zero::IDLE;
  } else if (zero_step_ == Zero::WAIT_ENCODERS && seconds_since(zero_time_) > kZeroEncodersTimeout) {
    RCLCPP_ERROR(logger_, "Zero refused: the robot firmware did not power the motors");
    zero_step_ = Zero::IDLE;
  }
  return true;
}

bool RobotArmSystem::send_zero()
{
  const float zeros[kArmJoints] = {0, 0, 0, 0, 0, 0};
  return send(protocol::MSG_SET_POSITION, zeros, protocol::SET_POSITION_LEN);
}

void RobotArmSystem::hold_position()
{
  for (size_t i = 0; i < kArmJoints; i++) {
    pos_cmd_[i] = pos_state_[i];
    vel_cmd_[i] = 0.0;
  }
}

bool RobotArmSystem::send_setpoint(bool hold)
{
  float v[13];
  for (size_t i = 0; i < kArmJoints; i++) {
    double p = pos_cmd_[i];
    double vel = vel_cmd_[i];
    if (hold || !std::isfinite(p)) {p = pos_state_[i];}
    if (hold || !std::isfinite(vel)) {vel = 0.0;}
    v[i] = static_cast<float>(p);
    v[kArmJoints + i] = static_cast<float>(vel);
  }
  v[12] = (has_gripper_ && std::isfinite(gripper_cmd_)) ?
    static_cast<float>(gripper_cmd_) : std::numeric_limits<float>::quiet_NaN();
  return send(protocol::MSG_SETPOINT, v, protocol::SETPOINT_LEN);
}

bool RobotArmSystem::send(uint8_t type, const void * payload, uint8_t len)
{
  auto frame = protocol::encode(type, payload, len);
  if (!serial_.write_all(frame.data(), frame.size())) {
    RCLCPP_ERROR(logger_, "Serial port error: %s", serial_.error().c_str());
    return false;
  }
  return true;
}

bool RobotArmSystem::poll_serial()
{
  uint8_t buffer[1024];
  while (true) {
    long n = serial_.read_some(buffer, sizeof(buffer));
    if (n < 0) {return false;}
    if (n == 0) {return true;}
    for (long i = 0; i < n; i++) {
      if (parser_.feed(buffer[i])) {handle_frame();}
    }
  }
}

bool RobotArmSystem::wait_for_states(int count, double timeout_s)
{
  const unsigned long target = state_count_ + count;
  const auto start = Clock::now();
  while (seconds_since(start) < timeout_s) {
    if (!poll_serial()) {
      RCLCPP_ERROR(logger_, "Serial port error: %s", serial_.error().c_str());
      return false;
    }
    if (state_count_ >= target) {return true;}
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return false;
}

void RobotArmSystem::handle_frame()
{
  const uint8_t * p = parser_.payload;
  switch (parser_.type) {
    case protocol::MSG_STATE: {
      if (parser_.len != protocol::STATE_LEN) {return;}
      float v[12];
      std::memcpy(v, p, sizeof(v));
      for (size_t i = 0; i < kArmJoints; i++) {
        pos_state_[i] = v[i];
        vel_state_[i] = v[kArmJoints + i];
      }
      flags_ = p[sizeof(v)];
      motors_state_ = (flags_ & protocol::FLAG_ENABLED) ? 1.0 : 0.0;
      state_count_++;
      last_state_time_ = Clock::now();

      if (syncing_ && (flags_ & protocol::FLAG_ENABLED)) {
        // Hold the position the firmware took from the encoders
        hold_position();
        syncing_ = false;
      }
      if (zero_step_ == Zero::WAIT_POSITION &&
        std::all_of(
          pos_state_.begin(), pos_state_.end(), [](double p) {return std::abs(p) < kZeroTolerance;}))
      {
        pos_cmd_.fill(0.0);
        vel_cmd_.fill(0.0);
        zero_step_ = Zero::IDLE;
        zero_state_ = zero_asked_ ? 1.0 : 0.0;
        RCLCPP_INFO(logger_, "Zero taken: every joint is at 0 here");
      }
      if ((flags_ & protocol::FLAG_SATURATED) && seconds_since(last_saturation_warning_) > 2.0) {
        RCLCPP_WARN(
          logger_, "A motor reached its speed limit (MAX_STEP_RATE in the firmware): "
          "the robot is behind the trajectory. Slow the trajectory down.");
        last_saturation_warning_ = Clock::now();
      }
      break;
    }
    case protocol::MSG_ENCODERS: {
      if (parser_.len != protocol::ENCODERS_LEN) {return;}
      float v[kEncoders];
      std::memcpy(v, p, sizeof(v));
      for (size_t i = 0; i < kEncoders; i++) {
        encoder_error_[i] = p[sizeof(v) + i];
        // Not answering: keep the last angle it gave (NaN until its first answer)
        if (encoder_error_[i] == 0) {
          encoder_state_[i] = v[i];
          if (motors_state_ > 0.5 && !syncing_) {encoder_fresh_[i] = true;}
        }
      }
      break;
    }
    case protocol::MSG_LOG: {
      if (parser_.len < 1) {return;}
      std::string text(reinterpret_cast<const char *>(p + 1), parser_.len - 1);
      switch (p[0]) {
        case protocol::LOG_ERROR: RCLCPP_ERROR(logger_, "[firmware] %s", text.c_str()); break;
        case protocol::LOG_WARN: RCLCPP_WARN(logger_, "[firmware] %s", text.c_str()); break;
        default: RCLCPP_INFO(logger_, "[firmware] %s", text.c_str()); break;
      }
      break;
    }
    default:
      break;
  }
}

}  // namespace robot_hardware

PLUGINLIB_EXPORT_CLASS(robot_hardware::RobotArmSystem, hardware_interface::SystemInterface)
