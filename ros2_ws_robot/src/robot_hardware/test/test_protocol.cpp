#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

#include "robot_hardware/protocol.hpp"

using namespace robot_hardware::protocol;

TEST(Protocol, RoundTrip)
{
  float v[13];
  for (int i = 0; i < 13; i++) {v[i] = 0.1f * i - 0.3f;}
  auto frame = encode(MSG_SETPOINT, v, SETPOINT_LEN);
  ASSERT_EQ(frame.size(), SETPOINT_LEN + 5u);

  Parser parser;
  int complete = 0;
  for (uint8_t b : frame) {complete += parser.feed(b);}
  ASSERT_EQ(complete, 1);
  EXPECT_EQ(parser.type, MSG_SETPOINT);
  ASSERT_EQ(parser.len, SETPOINT_LEN);
  float out[13];
  std::memcpy(out, parser.payload, sizeof(out));
  for (int i = 0; i < 13; i++) {EXPECT_FLOAT_EQ(out[i], v[i]);}
}

TEST(Protocol, ResyncsAfterGarbageAndDropsBadCrc)
{
  uint8_t on = 1;
  auto good = encode(MSG_ENABLE, &on, 1);
  auto bad = good;
  bad.back() ^= 0xFF;

  std::vector<uint8_t> stream = {0x00, 0xAA, 0x12, 0xAA};  // noise, including a lone sync byte
  stream.insert(stream.end(), bad.begin(), bad.end());
  stream.insert(stream.end(), good.begin(), good.end());

  Parser parser;
  int complete = 0;
  for (uint8_t b : stream) {complete += parser.feed(b);}
  EXPECT_EQ(complete, 1);
  EXPECT_EQ(parser.type, MSG_ENABLE);
  EXPECT_EQ(parser.payload[0], 1);
  EXPECT_GE(parser.bad_frames, 1u);
}

TEST(Protocol, Crc8KnownValue)
{
  // CRC-8 (poly 0x07, init 0) of "123456789" is 0xF4
  const char * s = "123456789";
  uint8_t crc = 0;
  for (int i = 0; i < 9; i++) {crc = crc8(crc, static_cast<uint8_t>(s[i]));}
  EXPECT_EQ(crc, 0xF4);
}
