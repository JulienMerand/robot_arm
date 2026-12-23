// Robot arm firmware (Arduino Due), driven by the ros2_control hardware interface
// robot_hardware/RobotArmSystem over a serial link (see protocol.h).
//
// Every 10 ms the PC sends a setpoint: the position and velocity of each joint
// at that instant, as computed by the joint trajectory controller. The firmware:
//   - follows it: motor speed = setpoint velocity + KP_POS * position error,
//     updated at 500 Hz, with speed and acceleration limits. The position is the
//     step count corrected by the encoder (ENCODER_GAIN, config.h);
//   - makes the step pulses in a timer interrupt (stepgen), so they never stop
//     while the loop talks to the PC or reads the encoders;
//   - sends these joint positions every 10 ms (MSG_STATE) and the raw encoder
//     measures every 40 ms (MSG_ENCODERS);
//   - decelerates to a stop if the setpoints stop coming (WATCHDOG_US);
//   - sets the step count to the encoder at once when a motor missed steps
//     (missed-step supervisor, config.h).
//
// While the motors are released, MSG_STATE gives the encoder angles of J1..J5
// (the arm is moved by hand); the step counts are set to them when powered again.
//
// At boot the step counts are 0: the robot must be in its home pose.
// LED on = setpoints are coming in.

#include <Servo.h>
#include <stdarg.h>
#include "config.h"
#include "protocol.h"
#include "stepgen.h"
#include "encoders.h"

// Latest setpoint, in joint degrees
float spPos[NUM_JOINTS];
float spVel[NUM_JOINTS];
unsigned long spTimeUs = 0;
bool haveSetpoint = false;

bool motorsOn = true;
float rate[NUM_MOTORS];        // commanded speed of each motor, steps/s
bool saturated = false;        // a motor reached its speed limit since the last STATE
bool settled[NUM_MOTORS];      // at rest on the step nearest to its target

// Encoder - step count, filtered, joint degrees (0 for J6, which has no encoder)
float encoderCorrection[NUM_JOINTS];

Servo gripper;
int gripperDeg = -1;           // -1 = not attached yet

proto::Parser parser;

unsigned long lastControlUs = 0;
unsigned long lastStateUs = 0;
unsigned long lastEncoderUs = 0;

// ---------- Link ----------

void sendFrame(uint8_t type, const void* payload, uint8_t len) {
  uint8_t header[4] = {proto::SYNC0, proto::SYNC1, type, len};
  uint8_t crc = proto::frameCrc(type, len, (const uint8_t*)payload);
  LINK.write(header, 4);
  LINK.write((const uint8_t*)payload, len);
  LINK.write(crc);
}

void sendLog(uint8_t level, const char* fmt, ...) {
  uint8_t buf[proto::MAX_PAYLOAD];
  buf[0] = level;
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf((char*)buf + 1, sizeof(buf) - 1, fmt, args);
  va_end(args);
  if (n < 0) return;
  if (n > (int)sizeof(buf) - 2) n = sizeof(buf) - 2;
  sendFrame(proto::MSG_LOG, buf, n + 1);
}

// ---------- Joints ----------

float jointDegFromSteps(uint8_t j) {
  uint8_t m = JOINT_MOTOR[j];
  return stepgenPosition(m) / STEPS_PER_DEG[m];
}

// Position used by the control loop: step count corrected by the encoder
float jointDeg(uint8_t j) {
  return jointDegFromSteps(j) + encoderCorrection[j];
}

void stepJointDegs(float* deg) {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) deg[j] = jointDegFromSteps(j);
}

// The joint is at this angle now
void setStepsFromJointDeg(uint8_t j, float deg) {
  encoderCorrection[j] = 0;
  for (uint8_t m = 0; m < NUM_MOTORS; m++) {
    if (MOTOR_JOINT[m] == j) stepgenSetPosition(m, lroundf(deg * STEPS_PER_DEG[m]));
  }
}

// The arm may have been moved by hand while the motors were released:
// take the step counts back from the encoders (the last angle each one gave,
// if it is not answering right now).
void resyncFromEncoders() {
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    if (!encoderSeen(i)) {
      sendLog(proto::LOG_WARN, "J%d: no encoder, position kept from the steps", i + 1);
      continue;
    }
    float moved = encoderJointDeg(i) - jointDeg(i);
    setStepsFromJointDeg(i, encoderJointDeg(i));
    long tenths = lroundf(moved * 10);  // no %f in the Due's printf
    if (labs(tenths) > 5) {
      sendLog(proto::LOG_INFO, "J%d moved by %s%ld.%ld deg while released", i + 1,
              tenths < 0 ? "-" : "", labs(tenths) / 10, labs(tenths) % 10);
    }
  }
  float deg[NUM_JOINTS];
  stepJointDegs(deg);
  encodersRebase(deg);
}

// ---------- Encoder feedback and missed-step supervisor ----------

uint8_t overCount[NUM_ENCODERS];        // reads in a row over the threshold
uint16_t corrections[NUM_ENCODERS];     // corrections not reported yet
float correctedDeg[NUM_ENCODERS];       // their sum, joint degrees
unsigned long reportMs[NUM_ENCODERS];   // last report

void supervisorReset() {
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) overCount[i] = 0;
}

// Encoder i was just read, while the steps went from stepBefore to stepAfter
// (joint degrees): compare it with the middle. The read takes ~3 ms and the
// AS5600 output lags by ~2 ms, so the threshold grows by the distance moved
// during the read. A fast motor that skips is caught when it slows down: lost
// steps do not come back.
// Below the threshold, the difference goes smoothly into encoderCorrection.
void useEncoder(uint8_t i, float stepBefore, float stepAfter) {
  if (!motorsOn || !encoderValid(i)) {  // the correction stays as it is
    overCount[i] = 0;
    return;
  }
  float err = encoderJointDeg(i) - 0.5f * (stepBefore + stepAfter);  // joint degrees
  float moved = fabsf(stepAfter - stepBefore);
  if (MISSED_STEP_MOTOR_DEG[i] <= 0 || fabsf(err) < MISSED_STEP_MOTOR_DEG[i] / ENCODER_GEAR[i] + moved) {
    overCount[i] = 0;
    // While moving, the instant of the measure is only known within about half of the
    // read: a difference that this explains is not an error of the step count.
    float left = err - encoderCorrection[i];
    float unsure = 0.5f * moved;
    if (left > unsure) encoderCorrection[i] += ENCODER_GAIN[i] * (left - unsure);
    else if (left < -unsure) encoderCorrection[i] += ENCODER_GAIN[i] * (left + unsure);
    return;
  }
  if (++overCount[i] < MISSED_STEP_READS) return;
  overCount[i] = 0;
  // The motor is err away from its step count: shift the count (both motors of J2).
  // The control loop then brings the joint back to the setpoint.
  for (uint8_t m = 0; m < NUM_MOTORS; m++) {
    if (MOTOR_JOINT[m] == i) stepgenAddPosition(m, lroundf(err * STEPS_PER_DEG[m]));
  }
  encoderCorrection[i] = 0;  // the step count is right again
  encodersShiftSteps(i, err);
  corrections[i]++;
  correctedDeg[i] += err;
}

// Report the corrections, at most once per MISSED_STEP_REPORT_MS per joint
void reportMissedSteps() {
  unsigned long nowMs = millis();
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    if (corrections[i] == 0 || nowMs - reportMs[i] < MISSED_STEP_REPORT_MS) continue;
    long tenths = lroundf(correctedDeg[i] * 10);  // no %f in the Due's printf
    sendLog(proto::LOG_WARN, "J%d missed steps: corrected %s%ld.%ld deg (%u times)", i + 1,
            tenths < 0 ? "-" : "", labs(tenths) / 10, labs(tenths) % 10, corrections[i]);
    corrections[i] = 0;
    correctedDeg[i] = 0;
    reportMs[i] = nowMs;
  }
}

void setMotorsOn(bool on) {
  if (on && !motorsOn) resyncFromEncoders();
  supervisorReset();
  for (uint8_t m = 0; m < NUM_MOTORS; m++) {
    digitalWrite(ENA_PIN[m], on ? MOTOR_ON_LEVEL : !MOTOR_ON_LEVEL);
    rate[m] = 0;
    settled[m] = false;
    stepgenSetRate(m, 0);
  }
  haveSetpoint = false;  // wait for a setpoint made after this change
  motorsOn = on;
}

// ---------- Messages from the PC ----------

void handleFrame() {
  const uint8_t* p = parser.payload;
  switch (parser.type) {
    case proto::MSG_SETPOINT: {
      if (parser.len != proto::SETPOINT_LEN) return;
      float v[13];
      memcpy(v, p, sizeof(v));
      for (uint8_t i = 0; i < 12; i++) {
        if (!isfinite(v[i])) return;
      }
      for (uint8_t j = 0; j < NUM_JOINTS; j++) {
        spPos[j] = degrees(v[j]);
        spVel[j] = degrees(v[NUM_JOINTS + j]);
      }
      spTimeUs = micros();
      haveSetpoint = true;
      if (isfinite(v[12])) {
        int deg = constrain(lroundf(degrees(v[12]) + 180.0f), 0, 180);
        if (gripperDeg < 0) gripper.attach(PIN_GRIPPER);
        if (deg != gripperDeg) gripper.write(deg);
        gripperDeg = deg;
      }
      break;
    }
    case proto::MSG_ENABLE:
      if (parser.len != 1) return;
      setMotorsOn(p[0] != 0);
      sendLog(proto::LOG_INFO, motorsOn ? "Motors powered" : "Motors released");
      break;
    case proto::MSG_SET_POSITION: {
      if (parser.len != proto::SET_POSITION_LEN) return;
      float v[NUM_JOINTS];
      memcpy(v, p, sizeof(v));
      float deg[NUM_JOINTS];
      for (uint8_t j = 0; j < NUM_JOINTS; j++) {
        if (!isfinite(v[j])) return;
        deg[j] = degrees(v[j]);
      }
      for (uint8_t j = 0; j < NUM_JOINTS; j++) setStepsFromJointDeg(j, deg[j]);
      encodersSetJoint(deg);
      supervisorReset();
      haveSetpoint = false;
      break;
    }
  }
}

// ---------- Control ----------

// Set the speed of every motor from the latest setpoint
void controlUpdate(float dt) {
  if (!motorsOn) return;
  unsigned long ageUs = micros() - spTimeUs;
  bool fresh = haveSetpoint && ageUs < WATCHDOG_US;
  float ext = min(ageUs * 1e-6f, MAX_EXTRAPOLATION_S);

  for (uint8_t m = 0; m < NUM_MOTORS; m++) {
    float want = 0;  // no fresh setpoint: decelerate to a stop
    if (fresh) {
      uint8_t j = MOTOR_JOINT[m];
      float vel = spVel[j] * STEPS_PER_DEG[m];
      float target = (spPos[j] + spVel[j] * ext - encoderCorrection[j]) * STEPS_PER_DEG[m];
      float err = target - stepgenPosition(m);
      // At rest, stop on the nearest step instead of hunting around the target
      bool resting = fabsf(vel) < 1.0f;  // less than 1 step/s
      settled[m] = resting && fabsf(err) <= (settled[m] ? UNSETTLE_STEPS : SETTLE_STEPS);
      want = settled[m] ? 0 : vel + KP_POS * err;
    }
    if (fabsf(want) > MAX_STEP_RATE[m]) {
      want = copysignf(MAX_STEP_RATE[m], want);
      saturated = true;
    }
    float dv = MAX_STEP_ACCEL[m] * dt;
    want = constrain(want, rate[m] - dv, rate[m] + dv);
    rate[m] = want;
    stepgenSetRate(m, want);
  }
}

void sendState() {
  uint8_t buf[proto::STATE_LEN];
  float v[12];
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    uint8_t m = JOINT_MOTOR[j];
    v[j] = radians(jointDeg(j));
    v[NUM_JOINTS + j] = radians(rate[m] / STEPS_PER_DEG[m]);
    // Released, the arm is moved by hand and the step counts do not change:
    // report the encoder angle instead, so RViz follows the arm: the last angle
    // it gave while it is not answering, so a flaky encoder does not make the arm
    // jump. (Encoder i is on joint i; J6 has none.)
    if (!motorsOn && j < NUM_ENCODERS && encoderSeen(j)) {
      v[j] = radians(encoderJointDeg(j));
    }
  }
  memcpy(buf, v, sizeof(v));
  uint8_t flags = 0;
  if (motorsOn) flags |= proto::FLAG_ENABLED;
  if (motorsOn && haveSetpoint && micros() - spTimeUs >= WATCHDOG_US) flags |= proto::FLAG_WATCHDOG;
  if (saturated) flags |= proto::FLAG_SATURATED;
  buf[sizeof(v)] = flags;
  saturated = false;
  sendFrame(proto::MSG_STATE, buf, sizeof(buf));
}

// Read the next encoder; after a full round, send MSG_ENCODERS and report the
// encoders that stopped answering or came back (after 25 good reads, ~1 s, so a
// loose cable does not flood the log).
void encoderUpdate() {
  static bool reportedLost[NUM_ENCODERS] = {false};
  static uint8_t goodReads[NUM_ENCODERS] = {0};

  float deg[NUM_JOINTS];
  stepJointDegs(deg);
  bool roundDone = encodersUpdate(deg, motorsOn);
  uint8_t read = encodersLastRead();
  useEncoder(read, deg[read], jointDegFromSteps(read));
  if (!roundDone) return;
  reportMissedSteps();

  uint8_t buf[proto::ENCODERS_LEN];
  float v[NUM_ENCODERS];
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    v[i] = radians(encoderJointDeg(i));
    buf[sizeof(v) + i] = encoderError(i);
    if (encoderError(i) != ENC_OK) {
      goodReads[i] = 0;
      if (!reportedLost[i]) {
        sendLog(proto::LOG_ERROR, "Encoder J%d not responding (code %d)", i + 1, encoderError(i));
        reportedLost[i] = true;
      }
    } else if (reportedLost[i] && ++goodReads[i] >= 25) {
      sendLog(proto::LOG_INFO, "Encoder J%d back", i + 1);
      reportedLost[i] = false;
    }
  }
  memcpy(buf, v, sizeof(v));
  sendFrame(proto::MSG_ENCODERS, buf, sizeof(buf));
}

// ---------- Setup / loop ----------

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  LINK.begin(LINK_BAUD);

  // Motors powered at boot, holding the home pose (as the micro-ROS firmware did)
  for (uint8_t m = 0; m < NUM_MOTORS; m++) {
    pinMode(ENA_PIN[m], OUTPUT);
    digitalWrite(ENA_PIN[m], MOTOR_ON_LEVEL);
    rate[m] = 0;
    settled[m] = false;
  }
  for (uint8_t j = 0; j < NUM_JOINTS; j++) encoderCorrection[j] = 0;
  stepgenBegin();
  encodersBegin();

  lastControlUs = lastStateUs = lastEncoderUs = micros();
  sendLog(proto::LOG_INFO, "robot_firmware ready");
}

void loop() {
  while (LINK.available()) {
    if (parser.feed(LINK.read())) handleFrame();
  }

  unsigned long now = micros();
  if (now - lastControlUs >= CONTROL_PERIOD_US) {
    float dt = min((now - lastControlUs) * 1e-6f, 0.02f);
    lastControlUs = now;
    controlUpdate(dt);
  }

  if (now - lastStateUs >= STATE_PERIOD_US) {
    lastStateUs = now;
    sendState();
    digitalWrite(LED_BUILTIN, haveSetpoint && now - spTimeUs < WATCHDOG_US ? HIGH : LOW);
  }

  if (now - lastEncoderUs >= ENCODER_PERIOD_US) {
    lastEncoderUs = now;
    encoderUpdate();
  }
}
