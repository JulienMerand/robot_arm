// Serial protocol between this hardware interface and the Arduino firmware.
// Keep in sync with arduino_code/robot_firmware/protocol.h
//
// Frame: 0xAA 0x55 | type | len | payload[len] | crc8(type, len, payload)
// Numbers are little-endian, floats are IEEE 754 32-bit (same on the Due and on a PC).
// Angles are in rad, velocities in rad/s, joints in order J1..J6.
#pragma once

#include <cstdint>
#include <cstring>
#include <vector>

namespace robot_hardware::protocol
{

constexpr uint8_t SYNC0 = 0xAA;
constexpr uint8_t SYNC1 = 0x55;
constexpr uint8_t MAX_PAYLOAD = 64;

// PC -> robot
constexpr uint8_t MSG_SETPOINT = 0x01;      // float pos[6], float vel[6], float gripper (NaN = no command)
constexpr uint8_t MSG_ENABLE = 0x02;        // uint8 on (1 = motors powered, 0 = released)
constexpr uint8_t MSG_SET_POSITION = 0x03;  // float pos[6]: the robot is at these angles now

// robot -> PC
constexpr uint8_t MSG_STATE = 0x81;         // float pos[6], float vel[6], uint8 flags  (from the step counts)
constexpr uint8_t MSG_ENCODERS = 0x82;      // float pos[5], uint8 error[5]  (J1..J5, error 0 = OK)
constexpr uint8_t MSG_LOG = 0x83;           // uint8 level (0 info, 1 warn, 2 error), char text[]

constexpr uint8_t SETPOINT_LEN = 13 * 4;
constexpr uint8_t SET_POSITION_LEN = 6 * 4;
constexpr uint8_t STATE_LEN = 12 * 4 + 1;
constexpr uint8_t ENCODERS_LEN = 5 * 4 + 5;

// MSG_STATE flags
constexpr uint8_t FLAG_ENABLED = 0x01;      // motors powered
constexpr uint8_t FLAG_WATCHDOG = 0x02;     // setpoints stopped coming: the robot stopped
constexpr uint8_t FLAG_SATURATED = 0x04;    // a motor reached its speed limit since the last STATE

constexpr uint8_t LOG_INFO = 0;
constexpr uint8_t LOG_WARN = 1;
constexpr uint8_t LOG_ERROR = 2;

// CRC-8, polynomial 0x07
inline uint8_t crc8(uint8_t crc, uint8_t byte)
{
  crc ^= byte;
  for (int i = 0; i < 8; i++) {
    crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
  }
  return crc;
}

inline uint8_t frame_crc(uint8_t type, uint8_t len, const uint8_t * payload)
{
  uint8_t crc = crc8(crc8(0, type), len);
  for (uint8_t i = 0; i < len; i++) {
    crc = crc8(crc, payload[i]);
  }
  return crc;
}

// Bytes of a complete frame
inline std::vector<uint8_t> encode(uint8_t type, const void * payload, uint8_t len)
{
  std::vector<uint8_t> frame(len + 5);
  frame[0] = SYNC0;
  frame[1] = SYNC1;
  frame[2] = type;
  frame[3] = len;
  if (len > 0) {
    std::memcpy(frame.data() + 4, payload, len);
  }
  frame[4 + len] = frame_crc(type, len, frame.data() + 4);
  return frame;
}

// Feed it the received bytes one by one: feed() returns true when a valid frame
// is complete, then type, len and payload hold it. Bad frames are dropped.
class Parser
{
public:
  uint8_t type = 0;
  uint8_t len = 0;
  uint8_t payload[MAX_PAYLOAD] = {};
  unsigned long bad_frames = 0;

  bool feed(uint8_t b)
  {
    switch (state_) {
      case 0:
        if (b == SYNC0) {state_ = 1;}
        break;
      case 1:
        state_ = (b == SYNC1) ? 2 : (b == SYNC0 ? 1 : 0);
        break;
      case 2:
        type = b;
        state_ = 3;
        break;
      case 3:
        len = b;
        idx_ = 0;
        state_ = (len > MAX_PAYLOAD) ? 0 : (len > 0 ? 4 : 5);
        break;
      case 4:
        payload[idx_++] = b;
        if (idx_ == len) {state_ = 5;}
        break;
      case 5:
        state_ = 0;
        if (b == frame_crc(type, len, payload)) {return true;}
        bad_frames++;
        break;
    }
    return false;
  }

private:
  int state_ = 0;
  uint8_t idx_ = 0;
};

}  // namespace robot_hardware::protocol
