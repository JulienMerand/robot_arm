#include "stepgen.h"

// One phase accumulator per motor: each tick adds `increment`, and a step is due
// every time it overflows (2^32 = one step). A STEP pulse lasts one tick (40 us),
// and STEP stays low for at least one tick before the next pulse.
// DIR is changed one tick before the step that needs it (drivers need a few us).
// Positive steps set DIR high, as AccelStepper did.
struct Motor {
  Pio* stepPort;
  uint32_t stepMask;
  Pio* dirPort;
  uint32_t dirMask;
  volatile uint32_t increment;  // phase per tick
  volatile bool forward;        // wanted direction
  uint32_t phase;
  bool dirForward;              // direction on the DIR pin now
  bool pulseHigh;
  bool pending;                 // a step is due but could not be sent yet
  volatile int32_t position;
};

static Motor motors[NUM_MOTORS];

void TC6_Handler() {
  TC_GetStatus(TC2, 0);  // acknowledge the interrupt
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    Motor& m = motors[i];
    bool justLow = false;
    if (m.pulseHigh) {
      m.stepPort->PIO_CODR = m.stepMask;
      m.pulseHigh = false;
      justLow = true;
    }
    uint32_t before = m.phase;
    m.phase += m.increment;
    if (m.phase < before) m.pending = true;
    if (!m.pending || justLow) continue;
    if (m.dirForward != m.forward) {
      m.dirForward = m.forward;
      if (m.dirForward) m.dirPort->PIO_SODR = m.dirMask;
      else m.dirPort->PIO_CODR = m.dirMask;
      continue;  // step on a later tick
    }
    m.stepPort->PIO_SODR = m.stepMask;
    m.pulseHigh = true;
    m.pending = false;
    m.position += m.dirForward ? 1 : -1;
  }
}

void stepgenBegin() {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    Motor& m = motors[i];
    pinMode(STEP_PIN[i], OUTPUT);
    pinMode(DIR_PIN[i], OUTPUT);
    digitalWrite(STEP_PIN[i], LOW);
    digitalWrite(DIR_PIN[i], HIGH);
    m.stepPort = g_APinDescription[STEP_PIN[i]].pPort;
    m.stepMask = g_APinDescription[STEP_PIN[i]].ulPin;
    m.dirPort = g_APinDescription[DIR_PIN[i]].pPort;
    m.dirMask = g_APinDescription[DIR_PIN[i]].ulPin;
    m.increment = 0;
    m.forward = true;
    m.phase = 0;
    m.dirForward = true;
    m.pulseHigh = false;
    m.pending = false;
    m.position = 0;
  }

  // TC2 channel 0 (= TC6). The Servo library uses TC4.
  pmc_set_writeprotect(false);
  pmc_enable_periph_clk(ID_TC6);
  TC_Configure(TC2, 0, TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC | TC_CMR_TCCLKS_TIMER_CLOCK1);  // MCK/2 = 42 MHz
  TC_SetRC(TC2, 0, VARIANT_MCK / 2 / STEP_ISR_HZ);
  TC2->TC_CHANNEL[0].TC_IER = TC_IER_CPCS;
  TC2->TC_CHANNEL[0].TC_IDR = ~TC_IER_CPCS;
  NVIC_SetPriority(TC6_IRQn, 0);  // before everything else: pulses must stay regular
  NVIC_EnableIRQ(TC6_IRQn);
  TC_Start(TC2, 0);
}

void stepgenSetRate(uint8_t i, float rate) {
  float r = fabsf(rate);
  const float maxRate = STEP_ISR_HZ / 3.0f;  // one tick high, at least one low, one for DIR
  if (r > maxRate) r = maxRate;
  uint32_t inc = (uint32_t)(r * (4294967296.0f / STEP_ISR_HZ));
  noInterrupts();
  motors[i].increment = inc;
  if (rate > 0) motors[i].forward = true;
  else if (rate < 0) motors[i].forward = false;  // at 0, keep the last direction
  interrupts();
}

int32_t stepgenPosition(uint8_t i) {
  return motors[i].position;  // 32-bit aligned read: atomic on the Cortex-M3
}

void stepgenSetPosition(uint8_t i, int32_t steps) {
  noInterrupts();
  motors[i].position = steps;
  interrupts();
}

void stepgenAddPosition(uint8_t i, int32_t steps) {
  noInterrupts();  // the interrupt may step this motor between the read and the write
  motors[i].position += steps;
  interrupts();
}
