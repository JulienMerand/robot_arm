// Serial protocol between the PC (robot_hardware) and this firmware.
// Keep in sync with ros2_ws_robot/src/robot_hardware/include/robot_hardware/protocol.hpp
//
// Frame: 0xAA 0x55 | type | len | payload[len] | crc8(type, len, payload)
// Numbers are little-endian, floats are IEEE 754 32-bit (same on the Due and on a PC).
// Angles are in rad, velocities in rad/s, joints in order J1..J6.
#pragma once
#include <stdint.h>

namespace proto {

const uint8_t SYNC0 = 0xAA;
const uint8_t SYNC1 = 0x55;
const uint8_t MAX_PAYLOAD = 64;

// PC -> robot
const uint8_t MSG_SETPOINT = 0x01;      // float pos[6], float vel[6], float gripper (NaN = no command)
const uint8_t MSG_ENABLE = 0x02;        // uint8 on (1 = motors powered, 0 = released)
const uint8_t MSG_SET_POSITION = 0x03;  // float pos[6]: the robot is at these angles now

// robot -> PC
const uint8_t MSG_STATE = 0x81;         // float pos[6], float vel[6], uint8 flags  (from the step counts)
const uint8_t MSG_ENCODERS = 0x82;      // float pos[5], uint8 error[5]  (J1..J5, error 0 = OK)
const uint8_t MSG_LOG = 0x83;           // uint8 level (0 info, 1 warn, 2 error), char text[]

const uint8_t SETPOINT_LEN = 13 * 4;
const uint8_t SET_POSITION_LEN = 6 * 4;
const uint8_t STATE_LEN = 12 * 4 + 1;
const uint8_t ENCODERS_LEN = 5 * 4 + 5;

// MSG_STATE flags
const uint8_t FLAG_ENABLED = 0x01;      // motors powered
const uint8_t FLAG_WATCHDOG = 0x02;     // setpoints stopped coming: the robot stopped
const uint8_t FLAG_SATURATED = 0x04;    // a motor reached its speed limit since the last STATE

const uint8_t LOG_INFO = 0;
const uint8_t LOG_WARN = 1;
const uint8_t LOG_ERROR = 2;

// CRC-8, polynomial 0x07
inline uint8_t crc8(uint8_t crc, uint8_t byte) {
  crc ^= byte;
  for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  return crc;
}

inline uint8_t frameCrc(uint8_t type, uint8_t len, const uint8_t* payload) {
  uint8_t crc = crc8(crc8(0, type), len);
  for (uint8_t i = 0; i < len; i++) crc = crc8(crc, payload[i]);
  return crc;
}

// Feed it the received bytes one by one: feed() returns true when a valid frame
// is complete, then type, len and payload hold it. Bad frames are dropped.
class Parser {
 public:
  uint8_t type = 0;
  uint8_t len = 0;
  uint8_t payload[MAX_PAYLOAD];

  bool feed(uint8_t b) {
    switch (state_) {
      case 0: if (b == SYNC0) state_ = 1; break;
      case 1: state_ = (b == SYNC1) ? 2 : (b == SYNC0 ? 1 : 0); break;
      case 2: type = b; state_ = 3; break;
      case 3:
        len = b;
        idx_ = 0;
        state_ = (len > MAX_PAYLOAD) ? 0 : (len > 0 ? 4 : 5);
        break;
      case 4:
        payload[idx_++] = b;
        if (idx_ == len) state_ = 5;
        break;
      case 5:
        state_ = 0;
        return b == frameCrc(type, len, payload);
    }
    return false;
  }

 private:
  uint8_t state_ = 0;
  uint8_t idx_ = 0;
};

}  // namespace proto
