#pragma once
#include <Arduino.h>
struct HostTwi { volatile uint32_t TWI_CR; volatile uint32_t TWI_RHR; };
extern HostTwi hostTwi;
#define WIRE_INTERFACE (&hostTwi)
#define TWI_CR_SWRST 1
struct HostWire {
  uint8_t addr = 0; std::vector<uint8_t> txBuf; std::deque<uint8_t> rxBuf;
  void begin() {}
  void end() {}
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t a) { addr = a; txBuf.clear(); }
  size_t write(uint8_t b) { txBuf.push_back(b); return 1; }
  uint8_t endTransmission();
  uint8_t requestFrom(uint8_t a, uint8_t n);
  int available() { return (int)rxBuf.size(); }
  int read() { int b = rxBuf.front(); rxBuf.pop_front(); return b; }
};
extern HostWire Wire;
