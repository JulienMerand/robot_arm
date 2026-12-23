// Robot configuration: pins, gear ratios, limits and timings.
#pragma once
#include <Arduino.h>

// ---------- Serial link to the PC (robot_hardware) ----------
// Serial = Programming port (/dev/ttyACM0), through the 16U2 USB chip.
// 250000 is exact on both chips: the SAM3X divider is 84 MHz / 16 / 21 and the 16U2's
// 16 MHz / 8 / 8. Not 230400: the SAM3X truncates its divider (238636 baud, +3.6 %)
// and the 16U2 runs at 222222 (-3.5 %), so the bytes arrive corrupted.
// Keep LINK_BAUD equal to the "baud_rate" parameter of robot_hardware.
#define LINK Serial
#define LINK_BAUD 250000

// ---------- Timing ----------
#define STEP_ISR_HZ         25000UL   // step generator tick (40 us)
#define CONTROL_PERIOD_US   2000UL    // speed update, 500 Hz
#define STATE_PERIOD_US     10000UL   // MSG_STATE, 100 Hz
#define ENCODER_PERIOD_US   8000UL    // one encoder per call: the 5 are read every 40 ms
#define WATCHDOG_US         200000UL  // no setpoint for this long: decelerate to a stop
#define MAX_EXTRAPOLATION_S 0.05f     // follow a setpoint's velocity for at most 50 ms

// ---------- Tracking ----------
// Speed = setpoint velocity + KP_POS * position error, where the position is the
// step count corrected by the encoder (see "Encoder feedback" below).
// 10 /s: an error of 1 step adds 10 steps/s, an error is halved in ~70 ms.
// Too high, the joint comes back on its target faster than MAX_STEP_ACCEL lets it brake,
// and goes past it: this starts at errors of about 2 * MAX_STEP_ACCEL / KP_POS^2 steps
// (120 on J3, 400 elsewhere; at 20 /s it was 30 on J3).
#define KP_POS 10.0f

// A target is almost never exactly on a step: without a dead band, a joint at rest
// keeps stepping back and forth around it, whatever KP_POS is. When the setpoint
// velocity is 0, a joint within SETTLE_STEPS of its target stops there, and moves
// again only when it is more than UNSETTLE_STEPS away. Keep SETTLE_STEPS >= 0.5 (the
// nearest step can be that far) and UNSETTLE_STEPS well above it (encoder noise).
#define SETTLE_STEPS   0.5f
#define UNSETTLE_STEPS 1.0f

// ---------- Motors ----------
#define NUM_JOINTS 6
#define NUM_MOTORS 7            // J2 is driven by two motors (2A and 2B)
#define MOTOR_ON_LEVEL LOW      // ENA level that powers the drivers (holding torque)

// Motor order: J1, J2A, J2B, J3, J4, J5, J6
const uint8_t STEP_PIN[NUM_MOTORS] = {40, 51, 46, 36, 32, 29, 24};
const uint8_t DIR_PIN[NUM_MOTORS]  = {39, 50, 45, 35, 31, 28, 23};
const uint8_t ENA_PIN[NUM_MOTORS]  = {38, 49, 44, 34, 30, 27, 22};
const uint8_t MOTOR_JOINT[NUM_MOTORS] = {0, 1, 1, 2, 3, 4, 5};
// The motor whose step count gives the joint position
const uint8_t JOINT_MOTOR[NUM_JOINTS] = {0, 1, 3, 4, 5, 6};

// Steps per joint degree, sign included: gear ratio * microsteps / 1.8 deg.
// The J3 driver is in full steps. Same values as ang2step() in the micro-ROS firmware.
const float STEPS_PER_DEG[NUM_MOTORS] = {
  -10.25f * 8 / 1.8f,   // J1
    5.45f * 8 / 1.8f,   // J2A
   -5.45f * 8 / 1.8f,   // J2B
   22.0f      / 1.8f,   // J3 (full steps)
   -1.0f  * 8 / 1.8f,   // J4
   -4.4f  * 8 / 1.8f,   // J5
   -1.0f  * 8 / 1.8f,   // J6
};

// Safety limits per motor. MoveIt trajectories should stay below them: when the speed
// limit is reached, the STATE flag FLAG_SATURATED is set and the joint falls behind.
// For reference, 4000 steps/s is 88 deg/s on J1 and 165 deg/s on J2; 1500 steps/s is
// 123 deg/s on J3. The micro-ROS firmware never went above 22.5 deg/s (J3: 180 deg/s).
const float MAX_STEP_RATE[NUM_MOTORS]  = {4000, 4000, 4000, 1500, 4000, 4000, 4000};      // steps/s
const float MAX_STEP_ACCEL[NUM_MOTORS] = {20000, 20000, 20000, 6000, 20000, 20000, 20000}; // steps/s^2

// ---------- Gripper ----------
#define PIN_GRIPPER 52   // servo angle (deg) = gripper joint angle (rad) converted to deg + 180

// ---------- Encoders: AS5600 behind a TCA9548A I2C multiplexer ----------
#define NUM_ENCODERS 5             // J1..J5 (J6 has none)
#define TCA9548A_ADDRESS 0x70
#define AS5600_ADDRESS 0x36
#define I2C_CLOCK 50000
// Due pin wired to the TCA9548A RESET pin, or -1 if it is not wired.
#define MUX_RESET_PIN -1
const uint8_t ENCODER_CHANNEL[NUM_ENCODERS]  = {1, 2, 6, 3, 4};
const float ENCODER_DIRECTION[NUM_ENCODERS]  = {-1, 1, 1, 1, -1};
const float ENCODER_GEAR[NUM_ENCODERS]       = {10.25f, 5.45f, 22.0f, 1.0f, 4.4f};

// ---------- Encoder feedback ----------
// The control loop follows position = step count + correction. At each read of an
// encoder (every 40 ms), the correction moves by ENCODER_GAIN of what is left between
// the encoder and that position: 0.2 = settled in about 0.5 s. The step count gives
// the fast, smooth part of the position; the encoder removes its error (a motor
// lagging under load). The raw encoder angle is not used directly in the loop: it is
// too old (up to 40 ms) and would make the joint oscillate.
// 0 = steps only for this joint (the missed-step supervisor still works). J6 has no
// encoder. J4 has no gearbox, so an encoder error goes to the joint undivided: lower
// its gain first if J4 moves less evenly than before.
const float ENCODER_GAIN[NUM_ENCODERS] = {0.2f, 0.2f, 0.2f, 0.2f, 0.2f};

// ---------- Missed-step supervisor ----------
// A motor that skips (too much load, speed or a collision) loses its position without
// the step count knowing it. This is too large for the smooth correction above.
// A stepper skips 4 full steps (7.2 deg of motor shaft) at a time, and lags by at
// most 1 full step (1.8 deg) under load without skipping. When an encoder and the
// step count disagree by more than MISSED_STEP_MOTOR_DEG of motor shaft on
// MISSED_STEP_READS reads in a row (one read of each encoder every 40 ms), the
// step count of the joint is set to the encoder at once: the motor then goes back on the
// trajectory, and a warning is sent (at most one per MISSED_STEP_REPORT_MS per joint).
// 0 disables the supervisor for a joint.
const float MISSED_STEP_MOTOR_DEG[NUM_ENCODERS] = {5, 5, 5, 5, 5};
#define MISSED_STEP_READS     2
#define MISSED_STEP_REPORT_MS 1000UL
