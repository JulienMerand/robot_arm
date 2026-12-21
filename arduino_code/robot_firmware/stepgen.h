// Step pulse generator running in a timer interrupt (TC6, STEP_ISR_HZ).
// The main loop only sets a speed per motor; the pulses never stop because the
// loop is busy (serial, encoders).
#pragma once
#include <Arduino.h>
#include "config.h"

void stepgenBegin();                                 // pins + timer interrupt
void stepgenSetRate(uint8_t motor, float stepsPerSec);  // signed: > 0 = positive steps
int32_t stepgenPosition(uint8_t motor);              // step count
void stepgenSetPosition(uint8_t motor, int32_t steps);
void stepgenAddPosition(uint8_t motor, int32_t steps);  // shift the step count
