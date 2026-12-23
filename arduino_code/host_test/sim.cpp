// Host test of robot_firmware: the firmware's own code (robot_firmware.ino,
// encoders.cpp, config.h) runs on the PC against simulated hardware: motors that
// can skip steps, AS5600 encoders behind the mux (with a 2 ms lag), the step
// generator, and a PC sending setpoints every 10 ms. Run ./run.sh.
// The firmware's globals are not reset between scenarios (a real boot does).
#include <Arduino.h>
#include <Wire.h>
#include <functional>
#include <string>
#include "config.h"
#include "protocol.h"
#include "stepgen.h"
void setup();
void loop();

HostSerial Serial;
HostTwi hostTwi;
HostWire Wire;

namespace sim {
uint64_t t = 0;                      // us
double rate[NUM_MOTORS], frac[NUM_MOTORS];
int32_t counter[NUM_MOTORS];         // the firmware's step count
int64_t emitted[NUM_MOTORS];         // steps really sent to the driver
double slip[NUM_JOINTS];             // joint deg lost by skipping
int dead = -1;                       // encoder that does not answer
int flaky = -1;                      // encoder that answers every other read
bool flakyFails = false;
int noise = 0;                       // encoder noise: up to +- this many counts (0.088 deg)
uint8_t muxMask = 0;
std::deque<std::pair<uint64_t, std::array<double, NUM_JOINTS>>> history;

double actual(int j) { int m = JOINT_MOTOR[j]; return emitted[m] / STEPS_PER_DEG[m] + slip[j]; }
std::array<double, NUM_JOINTS> actualAll() { std::array<double, NUM_JOINTS> a; for (int j = 0; j < NUM_JOINTS; j++) a[j] = actual(j); return a; }

void advance(uint64_t us) {
  for (uint64_t k = 0; k < us; k += 40) {
    for (int m = 0; m < NUM_MOTORS; m++) {
      frac[m] += rate[m] * 40e-6;
      while (frac[m] >= 1) { frac[m] -= 1; emitted[m]++; counter[m]++; }
      while (frac[m] <= -1) { frac[m] += 1; emitted[m]--; counter[m]--; }
    }
    t += 40;
    if (history.empty() || t - history.back().first >= 200) history.push_back({t, actualAll()});
    while (history.size() > 100) history.pop_front();
  }
}
// What the AS5600 outputs now: the angle 2 ms ago (its filter)
double sensed(int j) {
  for (auto it = history.rbegin(); it != history.rend(); ++it)
    if (t - it->first >= 2000) return it->second[j];
  return actual(j);
}
}  // namespace sim

unsigned long micros() { return (unsigned long)sim::t; }
unsigned long millis() { return (unsigned long)(sim::t / 1000); }
void delay(unsigned long ms) { sim::advance(ms * 1000); }
void delayMicroseconds(unsigned int us) { sim::advance(us); }

void stepgenBegin() {}
void stepgenSetRate(uint8_t m, float r) {
  const float maxRate = STEP_ISR_HZ / 3.0f;
  sim::rate[m] = fmaxf(-maxRate, fminf(maxRate, r));
}
int32_t stepgenPosition(uint8_t m) { return sim::counter[m]; }
void stepgenSetPosition(uint8_t m, int32_t s) { sim::counter[m] = s; }
void stepgenAddPosition(uint8_t m, int32_t s) { sim::counter[m] += s; }

uint8_t HostWire::endTransmission() {
  sim::advance(300);  // ~3 bytes at 50 kHz
  if (addr == TCA9548A_ADDRESS) { sim::muxMask = txBuf.empty() ? 0 : txBuf[0]; return 0; }
  if (addr != AS5600_ADDRESS) return 2;
  for (int i = 0; i < NUM_ENCODERS; i++)
    if (sim::muxMask == (1 << ENCODER_CHANNEL[i])) {
      if (i == sim::flaky) { sim::flakyFails = !sim::flakyFails; if (sim::flakyFails) return 2; }
      return i == sim::dead ? 2 : 0;
    }
  return 2;
}
uint8_t HostWire::requestFrom(uint8_t a, uint8_t n) {
  sim::advance(500);
  int enc = -1;
  for (int i = 0; i < NUM_ENCODERS; i++) if (sim::muxMask == (1 << ENCODER_CHANNEL[i])) enc = i;
  if (a != AS5600_ADDRESS || enc < 0 || enc == sim::dead) return 0;
  // firmware: raw = DIRECTION * angle and joint = travel / GEAR (+ zero offset)
  double angle = fmod(ENCODER_DIRECTION[enc] * sim::sensed(enc) * ENCODER_GEAR[enc], 360.0);
  if (angle < 0) angle += 360;
  int jitter = sim::noise ? rand() % (2 * sim::noise + 1) - sim::noise : 0;
  uint16_t v = (uint16_t)(lround(angle / 360.0 * 4096) + jitter) & 0x0FFF;
  rxBuf = {(uint8_t)(v >> 8), (uint8_t)(v & 0xFF)};
  return n;
}

uint8_t crc8(const uint8_t* p, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) { c ^= p[i]; for (int b = 0; b < 8; b++) c = c & 0x80 ? (c << 1) ^ 7 : c << 1; }
  return c;
}
void sendSetpoint(const double* posDeg, const double* velDeg) {
  float v[13];
  for (int j = 0; j < 6; j++) { v[j] = radians(posDeg[j]); v[6 + j] = radians(velDeg[j]); }
  v[12] = NAN;
  uint8_t f[4 + 52 + 1] = {0xAA, 0x55, 0x01, 52};
  memcpy(f + 4, v, 52);
  f[56] = crc8(f + 2, 54);
  Serial.rx.insert(Serial.rx.end(), f, f + 57);
}
void sendEnable(bool on) {
  uint8_t f[6] = {0xAA, 0x55, 0x02, 1, (uint8_t)(on ? 1 : 0), 0};
  f[5] = crc8(f + 2, 3);
  Serial.rx.insert(Serial.rx.end(), f, f + 6);
}
std::vector<std::string> logs;
std::vector<std::array<float, 6>> states;  // positions sent in MSG_STATE, deg
void collectLogs() {
  auto& tx = Serial.tx;
  size_t i = 0;
  while (i + 4 < tx.size()) {
    if (tx[i] == 0xAA && tx[i + 1] == 0x55) {
      uint8_t type = tx[i + 2], len = tx[i + 3];
      if (i + 5 + len > tx.size()) break;
      if (type == 0x81) {
        float v[12]; memcpy(v, &tx[i + 4], sizeof v);
        std::array<float, 6> d; for (int j = 0; j < 6; j++) d[j] = degrees(v[j]);
        states.push_back(d);
      }
      if (type == 0x83) {
        char buf[80]; snprintf(buf, sizeof buf, "[%6.3f s] %.*s", sim::t / 1e6, len - 1, (const char*)&tx[i + 5]);
        logs.push_back(buf);
      }
      i += 5 + len;
    } else i++;
  }
  tx.erase(tx.begin(), tx.begin() + i);
}

struct Slip { double t; int joint; double motorDeg; };
struct Result { std::vector<std::string> logs; double maxTrackErr[6]; double finalErr[6]; };

// Run the firmware for `seconds`. setpoint(t, pos, vel) in joint deg; slips are
// skips of the motors (motor-shaft degrees) at given times.
Result run(double seconds, std::function<void(double, double*, double*)> setpoint,
           std::vector<Slip> slips, int deadEncoder = -1, double trackFrom = 0.5,
           int flakyEncoder = -1, std::function<void(double)> event = nullptr) {
  sim::t = 0; sim::history.clear(); sim::dead = deadEncoder; sim::flaky = flakyEncoder;
  for (int m = 0; m < NUM_MOTORS; m++) { sim::rate[m] = sim::frac[m] = 0; sim::counter[m] = 0; sim::emitted[m] = 0; }
  for (int j = 0; j < NUM_JOINTS; j++) sim::slip[j] = 0;
  Serial.rx.clear(); Serial.tx.clear(); logs.clear(); states.clear();
  Result r{};
  setup();
  uint64_t nextSp = 0;
  while (sim::t < seconds * 1e6) {
    double now = sim::t / 1e6;
    if (sim::t >= nextSp) {
      double p[6] = {0}, v[6] = {0};
      setpoint(now, p, v);
      sendSetpoint(p, v);
      nextSp += 10000;
      if (now > trackFrom)
        for (int j = 0; j < 6; j++) r.maxTrackErr[j] = fmax(r.maxTrackErr[j], fabs(sim::actual(j) - p[j]));
    }
    for (auto& s : slips) if (s.t >= 0 && now >= s.t) {
      // one skip: the rotor falls back by motorDeg of shaft, the step count does not know
      sim::slip[s.joint] += s.motorDeg / (s.joint < NUM_ENCODERS ? ENCODER_GEAR[s.joint] : 1.0);
      s.t = -1;
    }
    if (event) event(now);
    loop();
    sim::advance(40);
    collectLogs();
  }
  double p[6] = {0}, v[6] = {0};
  setpoint(sim::t / 1e6, p, v);
  for (int j = 0; j < 6; j++) r.finalErr[j] = sim::actual(j) - p[j];
  r.logs = logs;
  return r;
}

int failures = 0;
void check(bool ok, const char* what) { printf("  %s %s\n", ok ? "PASS" : "FAIL", what); if (!ok) failures++; }
void show(const Result& r) {
  for (auto& l : r.logs) printf("    log %s\n", l.c_str());
  printf("    final error (deg):"); for (int j = 0; j < 6; j++) printf(" J%d %+.3f", j + 1, r.finalErr[j]); printf("\n");
}
int count(const Result& r, const char* text) { int n = 0; for (auto& l : r.logs) if (l.find(text) != std::string::npos) n++; return n; }

int main() {
  auto hold = [](double, double* p, double* v) {};
  // Fast moves, near the speed limits: J1 75 deg/s, J3 100 deg/s, J4 120 deg/s, J5 60 deg/s; stop at 5 s
  auto fast = [](double t, double* p, double* v) {
    double w = 2.5, s = t < 5.0 ? t : 5.0;
    double amp[6] = {30, 10, 40, 48, 24, 20};
    for (int j = 0; j < 6; j++) { p[j] = amp[j] * sin(w * s); v[j] = t < 5.0 ? amp[j] * w * cos(w * s) : 0; }
  };

  printf("A. Holding still, J4 skips twice (payload): 2 x 4 full steps = 2 x 7.2 deg\n");
  Result a = run(3.0, hold, {{1.0, 3, -7.2}, {1.1, 3, -7.2}});
  show(a);
  check(count(a, "J4 missed steps") >= 1, "J4 correction reported");
  check(count(a, "missed steps") == count(a, "J4 missed steps"), "no other joint corrected");
  check(fabs(a.finalErr[3]) < 0.3, "J4 back at its setpoint");

  printf("B. Fast moves without any skip\n");
  Result b = run(6.0, fast, {});
  show(b);
  check(count(b, "missed steps") == 0, "no false correction");
  printf("    max tracking error (deg):"); for (int j = 0; j < 6; j++) printf(" %.2f", b.maxTrackErr[j]); printf("\n");

  printf("C. Fast moves, J3 skips at full speed, J1 and J2 skip later; stop at 5 s\n");
  Result c = run(7.0, fast, {{1.26, 2, 7.2}, {3.0, 0, -7.2}, {3.5, 1, 14.4}});
  show(c);
  check(count(c, "J3 missed steps") >= 1 && count(c, "J1 missed steps") >= 1 && count(c, "J2 missed steps") >= 1,
        "J1, J2 and J3 corrections reported");
  bool back = true; for (int j = 0; j < 5; j++) back = back && fabs(c.finalErr[j]) < 0.1;
  check(back, "every joint with an encoder back at its setpoint");

  printf("D. J5 encoder not answering, J5 skips\n");
  Result d = run(3.0, hold, {{1.0, 4, 7.2}}, 4);
  show(d);
  check(count(d, "Encoder J5 not responding") == 1, "dead encoder reported once");
  check(count(d, "missed steps") == 0, "no correction without the encoder");

  printf("E. Holding still, J4 keeps slipping under its payload: a skip every 0.25 s for 2 s\n");
  std::vector<Slip> drift;
  for (double t = 1.0; t < 3.0; t += 0.25) drift.push_back({t, 3, -7.2});
  Result e = run(5.0, hold, drift);
  show(e);
  check(count(e, "J4 missed steps") >= 2 && count(e, "J4 missed steps") <= 3, "warnings grouped, at most one per second");
  check(fabs(e.finalErr[3]) < 0.3, "J4 back at its setpoint after the drift");

  printf("F. Motors released, J5 moved 40 deg by hand, its encoder answering every other read; then hold\n");
  // The PC: release at 0.5 s, hold at 3.5 s; after hold the trajectory controller
  // holds the position reported at that moment (as motors.py restarts it)
  static double holdPos[6]; static bool held = false; static size_t stateAtHold = 0;
  held = false;
  auto pc = [](double t, double* p, double* v) { if (held) for (int j = 0; j < 6; j++) p[j] = holdPos[j]; };
  auto events = [](double t) {
    static int stage; static double last; if (t == 0) { stage = 0; last = 0; }
    if (stage == 0 && t >= 0.5) { sendEnable(false); stage = 1; }
    // the hand turns J5 at 20 deg/s from 1 s to 3 s
    double from = fmax(last, 1.0), to = fmin(t, 3.0);
    if (stage == 1 && to > from) sim::slip[4] += 20.0 * (to - from);
    last = t;
    if (stage == 1 && t >= 3.5) {
      sendEnable(true); stage = 2;
      for (int j = 0; j < 6; j++) holdPos[j] = states.back()[j];
      stateAtHold = states.size(); held = true;
    }
  };
  Result f = run(5.0, pc, {}, -1, 0.5, 4, events);
  show(f);
  double maxJump = 0, released = 0;
  for (size_t k = 1; k < stateAtHold; k++) maxJump = fmax(maxJump, fabs(states[k][4] - states[k - 1][4]));
  released = states[stateAtHold - 1][4];
  printf("    J5 reported while released: largest change between two states %.2f deg, last %.2f deg (real %.2f)\n",
         maxJump, released, sim::actual(4));
  check(maxJump < 3.0, "no jump while the encoder drops out");
  check(fabs(released - 40.0) < 2.0, "the reported J5 follows the hand");
  check(fabs(f.finalErr[4]) < 1.0 && fabs(sim::actual(4) - 40.0) < 2.0, "after hold, J5 stays where the hand left it");
  check(count(f, "missed steps") == 0, "no missed-step correction");

  // A 2 s move that starts and stops smoothly, then hold: the trajectory controller
  // keeps sending the last point with a zero velocity. The targets are between two steps.
  auto smooth = [](double t, double* p, double* v) {
    double amp[6] = {20.013, 15.02, 25.05, 20.1, 18.03, 20.1}, T = 2, u = t < T ? t / T : 1;
    for (int j = 0; j < 6; j++) {
      p[j] = amp[j] * u * u * u * (10 - 15 * u + 6 * u * u);
      v[j] = t < T ? amp[j] * 30 * u * u * (1 - u) * (1 - u) / T : 0;
    }
  };
  // Steps sent to each motor, and how far the joint goes past its target, from `from` on
  static long steps[NUM_MOTORS]; static int64_t lastEmitted[NUM_MOTORS]; static double from;
  auto countSteps = [](double t) {
    for (int m = 0; m < NUM_MOTORS; m++) {
      if (t < from) steps[m] = 0;
      else steps[m] += llabs(sim::emitted[m] - lastEmitted[m]);
      lastEmitted[m] = sim::emitted[m];
    }
  };
  auto showSteps = []() { printf("    steps of each motor at rest:"); for (long n : steps) printf(" %ld", n); printf("\n"); };

  printf("G. End of a trajectory: rest from 0.5 s after it, noisy encoders\n");
  sim::noise = 1; from = 2.5;
  Result g = run(13.0, smooth, {}, -1, 0.0, -1, countSteps);
  show(g); showSteps();
  bool still = true; for (long n : steps) still = still && n == 0;
  check(still, "no motor steps once the trajectory is over");
  // What the encoder itself can be wrong by: its zero, noise and resolution (0.2 deg of motor)
  auto encoderErr = [](int j) { return j < NUM_ENCODERS ? 0.2 / ENCODER_GEAR[j] : 0.001; };
  auto onTarget = [&](const Result& r) {
    bool ok = true;
    for (int j = 0; j < 6; j++) ok = ok && fabs(r.finalErr[j]) < 1.0 / fabs(STEPS_PER_DEG[JOINT_MOTOR[j]]) + encoderErr(j);
    return ok;
  };
  check(onTarget(g), "every joint within one step of its target");

  printf("H. Same move, J2..J4 lag by 1.5 deg of motor shaft from 1 s on (load, too small for a skip)\n");
  from = 5.0;
  Result h = run(13.0, smooth, {{1.0, 1, -1.5}, {1.0, 2, -1.5}, {1.0, 3, -1.5}}, -1, 0.0, -1, countSteps);
  show(h); showSteps();
  check(count(h, "missed steps") == 0, "not taken for missed steps");
  check(onTarget(h), "the encoders bring the joints back within one step");
  still = true; for (long n : steps) still = still && n <= 2;
  check(still, "no oscillation around the target");
  bool reported = true; for (int j = 0; j < 6; j++) reported = reported && fabs(states.back()[j] - sim::actual(j)) < encoderErr(j);
  check(reported, "MSG_STATE gives the real joint positions");
  sim::noise = 0;

  printf("I. J3 set 8 deg away from its target (98 full steps): no overshoot\n");
  auto step = [](double t, double* p, double* v) { p[2] = t < 0.5 ? 0 : 8.0; };
  static double top; top = 0;
  Result i = run(4.0, step, {}, -1, 0.5, -1, [](double t) { if (t == 0) top = 0; top = fmax(top, sim::actual(2)); });
  show(i);
  printf("    highest J3 %.2f deg\n", top);
  check(top < 8.0 + 1.0 / fabs(STEPS_PER_DEG[JOINT_MOTOR[2]]), "J3 does not go past its target");

  printf("%s\n", failures ? "SOME CHECKS FAILED" : "ALL CHECKS PASSED");
  return failures != 0;
}
