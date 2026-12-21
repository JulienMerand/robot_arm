#include "encoders.h"
#include <Wire.h>

static float lastRaw[NUM_ENCODERS];        // last good reading, deg (direction applied)
static float motorTravel[NUM_ENCODERS];    // motor rotation since the zero, deg (many turns)
static float offsetDeg[NUM_ENCODERS];      // joint angle when motorTravel was 0
static float stepAtLast[NUM_ENCODERS];     // joint angle from the steps at the last good read
static bool hasZero[NUM_ENCODERS];
static uint8_t error[NUM_ENCODERS];
static uint8_t next = 0;

// Select an I2C channel on the multiplexer. Returns ENC_OK or ENC_MUX_ERROR.
static uint8_t selectMuxChannel(uint8_t channel) {
  if (channel > 7) return ENC_MUX_ERROR;
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(1 << channel);
  return Wire.endTransmission() == 0 ? ENC_OK : ENC_MUX_ERROR;
}

// Disconnect every encoder from the bus, so that one of them picking up noise
// (e.g. from the motor cables) while it is not being read cannot disturb the others.
static void deselectMux() {
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(0);
  Wire.endTransmission();
}

// Bring the I2C bus back after a failed transfer.
// On the Due, a transfer that times out leaves the TWI peripheral in the middle
// of it, without a STOP: every later transfer then fails, on every channel.
// This resets the peripheral, clocks SCL until any device holding SDA lets it go,
// sends a STOP, and restarts Wire.
// Returns false if SDA is still held low (short, or a device that does not let go).
static bool recoverI2CBus() {
  WIRE_INTERFACE->TWI_CR = TWI_CR_SWRST;  // software reset of the TWI peripheral
  (void)WIRE_INTERFACE->TWI_RHR;
  Wire.end();

#if MUX_RESET_PIN >= 0
  // Reset the mux: every channel is deselected, so a broken encoder is cut off
  pinMode(MUX_RESET_PIN, OUTPUT);
  digitalWrite(MUX_RESET_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(MUX_RESET_PIN, HIGH);
  delayMicroseconds(10);
#endif

  // SDA and SCL as GPIOs. The Due has pull-ups on pins 20/21, so a released line goes high.
  pinMode(SDA, INPUT);
  pinMode(SCL, OUTPUT);
  digitalWrite(SCL, HIGH);
  delayMicroseconds(10);
  // Up to 9 clocks: a device stuck in the middle of a byte finishes it and releases SDA
  for (int i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    digitalWrite(SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL, HIGH);
    delayMicroseconds(10);
  }
  // STOP condition: SDA goes from low to high while SCL is high
  pinMode(SDA, OUTPUT);
  digitalWrite(SDA, LOW);
  delayMicroseconds(10);
  pinMode(SDA, INPUT);
  delayMicroseconds(10);
  bool busFree = (digitalRead(SDA) == HIGH);

  Wire.begin();  // gives the pins back to the TWI peripheral
  Wire.setClock(I2C_CLOCK);
  return busFree;
}

// Read the raw angle (deg, 0..360) of the encoder on the selected mux channel.
// Returns ENC_OK, or an error code leaving angle untouched.
static uint8_t readAS5600Angle(float& angle) {
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(0x0C);  // RAW ANGLE (11:8), 0x0D (7:0) follows
  uint8_t err = Wire.endTransmission();
  if (err != 0) return err;  // encoder absent: don't call requestFrom on it
  if (Wire.requestFrom(AS5600_ADDRESS, 2) != 2) {
    while (Wire.available()) Wire.read();  // drop a partial answer
    return ENC_SHORT_READ;
  }
  uint16_t highbyte = Wire.read() & 0x0F;
  uint16_t lowbyte = Wire.read();
  angle = ((highbyte << 8) | lowbyte) * 0.087890625f;  // 360/4096
  return ENC_OK;
}

// Read encoder i. Returns ENC_OK and its angle (direction applied), or an error code.
static uint8_t readEncoder(uint8_t i, float& raw) {
  float angle = 0;
  uint8_t err = selectMuxChannel(ENCODER_CHANNEL[i]);
  // The mux usually fails because the previous transfer left the bus stuck: recover and retry once
  if (err != ENC_OK && recoverI2CBus()) err = selectMuxChannel(ENCODER_CHANNEL[i]);
  if (err == ENC_OK) {
    delay(2);
    err = readAS5600Angle(angle);
  }
  // Don't let a failing encoder leave the bus stuck for the next ones
  if (err != ENC_OK && !recoverI2CBus()) err = ENC_BUS_STUCK;
  deselectMux();
  raw = ENCODER_DIRECTION[i] * angle;
  return err;
}

void encodersBegin() {
  Wire.begin();
  Wire.setClock(I2C_CLOCK);
  // The zero of each encoder is taken at its first good read, where the step
  // counts are (0 at boot: the robot must be in its home pose).
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    hasZero[i] = false;
    error[i] = ENC_OK;
    motorTravel[i] = 0;
  }
}

static uint8_t lastRead = 0;

bool encodersUpdate(const float* stepJointDeg, bool usePrior) {
  uint8_t i = next;
  lastRead = i;
  next = (next + 1) % NUM_ENCODERS;

  float raw;
  error[i] = readEncoder(i, raw);
  if (error[i] == ENC_OK) {
    if (!hasZero[i]) {
      lastRaw[i] = raw;
      motorTravel[i] = 0;
      offsetDeg[i] = stepJointDeg[i];
      hasZero[i] = true;
    } else {
      // Rotation since the last read, among raw delta + k * 360: the one closest to
      // the rotation the steps predict (or the shortest one without steps)
      float delta = raw - lastRaw[i];
      float predicted = usePrior ? (stepJointDeg[i] - stepAtLast[i]) * ENCODER_GEAR[i] : 0.0f;
      delta += 360.0f * roundf((predicted - delta) / 360.0f);
      motorTravel[i] += delta;
      lastRaw[i] = raw;
    }
    stepAtLast[i] = stepJointDeg[i];
  }
  return next == 0;
}

float encoderJointDeg(uint8_t i) {
  return motorTravel[i] / ENCODER_GEAR[i] + offsetDeg[i];
}

uint8_t encoderError(uint8_t i) {
  return error[i];
}

bool encoderValid(uint8_t i) {
  return hasZero[i] && error[i] == ENC_OK;
}

bool encoderSeen(uint8_t i) {
  return hasZero[i];
}

void encodersSetJoint(const float* jointDeg) {
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) {
    offsetDeg[i] = jointDeg[i] - motorTravel[i] / ENCODER_GEAR[i];
    stepAtLast[i] = jointDeg[i];
  }
}

void encodersRebase(const float* stepJointDeg) {
  for (uint8_t i = 0; i < NUM_ENCODERS; i++) stepAtLast[i] = stepJointDeg[i];
}

uint8_t encodersLastRead() {
  return lastRead;
}

// Keep the rotation predicted from the steps for the next read right
void encodersShiftSteps(uint8_t i, float deg) {
  stepAtLast[i] += deg;
}
