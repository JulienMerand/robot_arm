#include "global_variables.h"
#include "encoder.h"

void setup_encoders() {
  // Initialize I2C
  Wire.begin();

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
      if (!encoderOk[i]) continue;  // Don't wait for a failing encoder
      for (int j = 1; j < 10; j++) {
        if (abs(lastReadings[i][j] - lastReadings[i][j - 1]) > tolerance) {
          stable = false;
          break;
        }
      }
    }
    delay(5);  // Small delay between readings for stability
  }

  // Store the start angle of every joint that answered.
  // A joint that failed gets its start angle at its first good read.
  for (int i = 0; i < 5; i++) {
    if (encoderOk[i]) {
      startJointValues[i] = currentAngles[i];
      hasStart[i] = true;
    }
  }
}

// Function to select I2C channel on the multiplexer. Returns false if the mux did not answer.
bool selectMuxChannel(uint8_t channel) {
  if (channel > 7) return false;  // Mux has 8 channels (0-7)
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(1 << channel); // Select the channel by sending a bitmask
  return Wire.endTransmission() == 0;
}

// Read the angle (deg) from the encoder on the selected mux channel.
// Returns false, leaving angle untouched, if the encoder did not answer.
bool readAS5600Angle(float &angle) {
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(0x0C);                           // RAW ANGLE (11:8), 0x0D (7:0) follows
  if (Wire.endTransmission() != 0) {
    return false;                             // Encoder absent: don't call requestFrom on it
  }
  if (Wire.requestFrom(AS5600_ADDRESS, 2) != 2) {
    while (Wire.available()) Wire.read();     // Drop a partial answer
    return false;
  }
  uint16_t highbyte = Wire.read() & 0x0F;
  uint16_t lowbyte = Wire.read();
  angle = ((highbyte << 8) | lowbyte) * 0.087890625;  // 360/4096
  return true;
}

// Return an array containing the angles from all 5 encoders.
// encoderOk[i] says if joint i was read this time; if not, angles[i] keeps its last good value.
float* readAngles() {
  static float angles[5];
  const uint8_t channels[5] = {1, 2, 6, 3, 4};  // Multiplexer channels for each encoder
  const float directions[5] = {-1, 1, 1, 1, -1};
  for (int i = 0; i < 5; i++) {
    float angle;
    encoderOk[i] = selectMuxChannel(channels[i]);
    if (encoderOk[i]) {
      delay(2);                                 // Reduced delay for quicker retrieval
      encoderOk[i] = readAS5600Angle(angle);
    }
    if (encoderOk[i]) {
      angles[i] = directions[i] * angle;
    }
  }
  return angles;
}

// Get the quadrant in which the angle is
int getQuadrant(float angle) {
  if(angle >= 0 && angle <= 90) return 1;
  else if(angle > 90 && angle <= 180) return 2;
  else if(angle > 180 && angle <= 270) return 3;
  else if(angle > 270 && angle < 360) return 4;
  return 0;  // Default value if out of range
}

// Update the array realJointValues[] with the joint angles using the specified gear ratio
float* getRealJointValues() {

  static float realJointValues[5];
  static float currentJointValues[5];
  // Get the current joint angles
  float* currentAngles = readAngles();
  for (int i = 0; i < 5; i++) {
    if (!encoderOk[i]) continue;              // Read failed: keep the last good value
    if (!hasStart[i]) {                       // First good read of a joint that failed at boot
      startJointValues[i] = currentAngles[i];
      hasStart[i] = true;
    }
    currentJointValues[i] = currentAngles[i] - startJointValues[i];
    if (currentJointValues[i] < 0) {        // Normalization
      currentJointValues[i] += 360;
    }
    int currentQuadrant = getQuadrant(currentJointValues[i]);
    if (currentQuadrant != previousQuadrants[i]) { // If quadrant changed
      if (currentQuadrant == 1 && previousQuadrants[i] == 4) numberOfTurns[i]++;
      if (currentQuadrant == 4 && previousQuadrants[i] == 1) numberOfTurns[i]--;
      previousQuadrants[i] = currentQuadrant;
    }
    // Calculate the real joint values with gear ratio and rounded to 0.1 deg
    realJointValues[i] = round(((numberOfTurns[i] * 360) + currentJointValues[i]) / gearRatio[i] * 10.0) / 10.0;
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