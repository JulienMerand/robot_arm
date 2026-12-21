// Host stand-in for the Arduino core: just what robot_firmware uses.
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <deque>
#include <vector>
#include <type_traits>
#define LOW 0
#define HIGH 1
#define INPUT 0
#define OUTPUT 1
#define LED_BUILTIN 13
#define SDA 20
#define SCL 21
template <class A, class B> typename std::common_type<A, B>::type min(A a, B b) { return a < b ? a : b; }
template <class A, class B> typename std::common_type<A, B>::type max(A a, B b) { return a > b ? a : b; }
template <class T, class L, class H> T constrain(T x, L lo, H hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float radians(float d) { return d * 0.017453292519943295f; }
inline float degrees(float r) { return r * 57.29577951308232f; }
unsigned long micros();
unsigned long millis();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return HIGH; }
inline void noInterrupts() {}
inline void interrupts() {}
struct HostSerial {
  std::deque<uint8_t> rx;
  std::vector<uint8_t> tx;
  void begin(unsigned long) {}
  int available() { return (int)rx.size(); }
  int read() { int b = rx.front(); rx.pop_front(); return b; }
  size_t write(uint8_t b) { tx.push_back(b); return 1; }
  size_t write(const uint8_t* p, size_t n) { tx.insert(tx.end(), p, p + n); return n; }
};
extern HostSerial Serial;
