#include "global_variables.h"
#include "encoder.h"

void setup_encoders() {
  // Initialize I2C
  Wire.begin();
  Wire.setClock(50000);

  float lastReadings[5][10] = {{0}};  // Declare an array to store the last 10 readings
  int readIndex = 0;
  int numReadings = 0;
  bool stable = false;    // Variables to track stable condition
  float tolerance = 0.5;  // degrees
  float* currentAngles = nullptr;
  unsigned long startTime = millis();

  // Loop until stable values are detected, or give up after 2 s so that a
  // broken encoder cannot block the boot
  while (!stable && millis() - startTime < 2000) {
    // Get current sensor values
    currentAngles = readAngles();
    // Store current readings in the array
    for (int i = 0; i < 5; i++) {
      lastReadings[i][readIndex] = currentAngles[i];
    }
    // Increment the read index and wrap around to 0 after 10 readings
    readIndex = (readIndex + 1) % 10;
    if (numReadings < 10) numReadings++;
    // Check if the last 10 readings of each working joint are the same (or within a tolerance)
    stable = (numReadings == 10);
    for (int i = 0; i < 5 && stable; i++) {
      if (encoderError[i] != ENC_OK) continue;  // Don't wait for a failing encoder
      for (int j = 1; j < 10; j++) {
        if (abs(lastReadings[i][j] - lastReadings[i][j - 1]) > tolerance) {
          stable = false;
          break;
        }
      }
    }
    delay(5);  // Small delay between readings for stability
  }

  // Take the zero of every joint that answered.
  // A joint that failed takes its zero at its first good read.
  for (int i = 0; i < 5; i++) {
    hasStart[i] = false;
    if (encoderError[i] == ENC_OK) setJointZero(i, currentAngles[i]);
  }
}

// The current encoder reading becomes the 0.0 of joint i
void setJointZero(int i, float encoderAngle) {
  lastEncoderAngles[i] = encoderAngle;
  motorTravel[i] = 0;
  hasStart[i] = true;
}

// Function to select I2C channel on the multiplexer. Returns ENC_OK or ENC_MUX_ERROR.
uint8_t selectMuxChannel(uint8_t channel) {
  if (channel > 7) return ENC_MUX_ERROR;  // Mux has 8 channels (0-7)
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(1 << channel); // Select the channel by sending a bitmask
  return Wire.endTransmission() == 0 ? ENC_OK : ENC_MUX_ERROR;
}

// Disconnect every encoder from the bus, so that one of them picking up noise
// (e.g. from the motor cables) while it is not being read cannot disturb the others.
void deselectMux() {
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
bool recoverI2CBus() {
  WIRE_INTERFACE->TWI_CR = TWI_CR_SWRST;  // Software reset of the TWI peripheral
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

  Wire.begin();  // Gives the pins back to the TWI peripheral
  Wire.setClock(50000);
  return busFree;
}

// Read the angle (deg) from the encoder on the selected mux channel.
// Returns ENC_OK, or an error code (see encoder.h) leaving angle untouched.
uint8_t readAS5600Angle(float &angle) {
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(0x0C);                           // RAW ANGLE (11:8), 0x0D (7:0) follows
  uint8_t err = Wire.endTransmission();
  if (err != 0) {
    return err;                               // Encoder absent: don't call requestFrom on it
  }
  if (Wire.requestFrom(AS5600_ADDRESS, 2) != 2) {
    while (Wire.available()) Wire.read();     // Drop a partial answer
    return ENC_SHORT_READ;
  }
  uint16_t highbyte = Wire.read() & 0x0F;
  uint16_t lowbyte = Wire.read();
  angle = ((highbyte << 8) | lowbyte) * 0.087890625;  // 360/4096
  return ENC_OK;
}

// Return an array containing the angles from all 5 encoders.
// encoderError[i] says if joint i was read this time; if not, angles[i] keeps its last good value.
float* readAngles() {
  static float angles[5];
  const uint8_t channels[5] = {1, 2, 6, 3, 4};  // Multiplexer channels for each encoder
  const float directions[5] = {-1, 1, 1, 1, -1};
  for (int i = 0; i < 5; i++) {
    float angle;
    uint8_t err = selectMuxChannel(channels[i]);
    // The mux usually fails because the previous transfer left the bus stuck: recover and retry once
    if (err != ENC_OK && recoverI2CBus()) err = selectMuxChannel(channels[i]);
    if (err == ENC_OK) {
      delay(2);                                 // Reduced delay for quicker retrieval
      err = readAS5600Angle(angle);
    }
    // Don't let a failing encoder leave the bus stuck for the next ones
    if (err != ENC_OK && !recoverI2CBus()) err = ENC_BUS_STUCK;
    encoderError[i] = err;
    if (err == ENC_OK) {
      angles[i] = directions[i] * angle;
    }
  }
  deselectMux();
  return angles;
}

// Return the 5 joint angles (deg, rounded to 0.1 deg), relative to their zero.
// A joint whose encoder failed keeps its last good value (see encoderError).
// The motor shaft must turn less than 180 deg between two calls, or a turn is lost.
float* getRealJointValues() {

  static float realJointValues[5];
  // Get the current encoder angles
  float* currentAngles = readAngles();
  for (int i = 0; i < 5; i++) {
    if (encoderError[i] != ENC_OK) continue;  // Read failed: keep the last good value
    if (!hasStart[i]) {                       // First good read of a joint that failed at boot
      setJointZero(i, currentAngles[i]);
    }
    // Shortest rotation since the last read, in (-180, 180]: crossing 0/360 is not a jump
    float delta = currentAngles[i] - lastEncoderAngles[i];
    if (delta > 180) delta -= 360;
    else if (delta <= -180) delta += 360;
    motorTravel[i] += delta;
    lastEncoderAngles[i] = currentAngles[i];
    // Joint angle with the gear ratio, rounded to 0.1 deg
    realJointValues[i] = round(motorTravel[i] / gearRatio[i] * 10.0) / 10.0;
  }
  return realJointValues;
}

// Generate a Gaussian noise
float generateNoise(float range) {
    return ((float)random(-100, 100) / 100.0) * range;
}

// Simulate the encoders by adding a Gaussian Noise
float* getSimulatedJointValues(const float* referenceAngles) {
    static float simulatedJointValues[6];
    const float NOISE_RANGE = 2.0; // 2 degrees noise range

    // Add noise to desired angles
    for (size_t i = 0; i < 6; i++) {
        simulatedJointValues[i] = referenceAngles[i] + generateNoise(NOISE_RANGE);
    }

    return simulatedJointValues;
}

// Reset the current physical position as the new 0.0 point
void reset_encoders() {
  float* currentAngles = readAngles();
  
  for (int i = 0; i < 5; i++) {
    // A failing encoder takes its new zero at its next good read
    hasStart[i] = false;
    if (encoderError[i] == ENC_OK) setJointZero(i, currentAngles[i]);
  }
}