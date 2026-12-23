// AS5600 magnetic encoders on the motor shafts of J1..J5, read through a
// TCA9548A I2C multiplexer. They correct the position given by the step counts
// (see "Encoder feedback" in config.h).
#pragma once
#include <Arduino.h>
#include "config.h"

// Error codes, sent in MSG_ENCODERS:
//   0 = OK
//   2 = encoder did not answer (NACK or timeout on the Due)
//   3, 4 = encoder stopped answering in the middle of the transfer
//   6 = encoder sent fewer bytes than asked
//   7 = multiplexer did not answer, even after a bus recovery
//   8 = I2C bus stuck: SDA held low even after a bus recovery (short, or a
//       device that cannot be released; see MUX_RESET_PIN)
#define ENC_OK 0
#define ENC_SHORT_READ 6
#define ENC_MUX_ERROR 7
#define ENC_BUS_STUCK 8

void encodersBegin();

// Read the next encoder (one per call, in turn). stepJointDeg = joint angles from
// the step counts. With usePrior, the motor rotation since the last read is taken
// from the steps, so a fast motor can turn more than 180 deg between two reads
// without losing a turn; without it (motors released), the shortest rotation is used.
// Returns true when the last encoder of the round was read.
bool encodersUpdate(const float* stepJointDeg, bool usePrior);

float encoderJointDeg(uint8_t i);   // joint angle measured by encoder i
uint8_t encoderError(uint8_t i);    // result of its last read
bool encoderValid(uint8_t i);       // has a zero and its last read was good
// Has answered at least once: encoderJointDeg is then the last angle it gave, kept
// while it does not answer (a flaky cable must not make the arm jump in RViz)
bool encoderSeen(uint8_t i);

// The joints are at these angles now (the step counts are set to them too).
void encodersSetJoint(const float* jointDeg);
// The step counts were changed to these joint angles (encoders unchanged).
void encodersRebase(const float* stepJointDeg);

// Missed-step supervisor
uint8_t encodersLastRead();                // index of the encoder read by the last encodersUpdate
void encodersShiftSteps(uint8_t i, float deg);  // the step count of joint i was shifted by deg
