#include "global_variables.h"
#include "encoder.h"

void setup_encoders() {
  // Initialize I2C
  Wire.begin();

  #define NUM_VAL 20
  float lastReadings[5][NUM_VAL] = {{0}};  // Declare an array to store the last num_val readings
  int readIndex = 0;
  bool stable = false;    // Variables to track stable condition
  float tolerance = 0.09;

  // Loop until stable values are detected
  while (!stable) {
    // Get current sensor values
    float* currentAngles = readAngles();
    // Store current readings in the array
    for (int i = 0; i < 5; i++) {
      lastReadings[i][readIndex] = currentAngles[i];
    }
    // Increment the read index and wrap around to 0 after num_val readings
    readIndex = (readIndex + 1) % NUM_VAL;
    // Check if the last num_val readings for each joint are the same (or within a tolerance)
    stable = true;
    for (int i = 0; i < 5; i++) {
      for (int j = 1; j < NUM_VAL; j++) {
        // Check if all num_val values are equal within a small tolerance (e.g., 0.5)
        if (abs(lastReadings[i][j] - lastReadings[i][j - 1]) > tolerance) {
          stable = false;
          break;
        }
      }
      if (!stable) break;
    }
    // If stable, store the current values as the starting values
    if (stable) {
      for (int i = 0; i < 5; i++) {
        startJointValues[i] = currentAngles[i];
      }
    }
    delay(2000 / NUM_VAL);  // Small delay between readings for stability
  }
}

// Function to select I2C channel on the multiplexer
void selectMuxChannel(uint8_t channel) {
  if (channel > 7) return;  // Mux has 8 channels (0-7)
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(1 << channel); // Select the channel by sending a bitmask
  Wire.endTransmission();
}

// Read the angle (deg) from the selected encoder on the multiplexer
float readAS5600Angle() {
  // Request the two bytes for the angle (low byte 0x0C, high byte 0x0D)
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(0x0D);                                     //figure 21 - register map: Raw angle (7:0)
  Wire.endTransmission();                               //end transmission
  Wire.requestFrom(AS5600_ADDRESS, 1);                            //request from the sensor
  while (Wire.available() == 0);                        //wait until it becomes available
  lowbyte = Wire.read();                                //Reading the data after the request
  // ----- read high-order bits 11:8
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(0x0C);                                     //figure 21 - register map: Raw angle (11:8)
  Wire.endTransmission();
  Wire.requestFrom(AS5600_ADDRESS, 1);
  while (Wire.available() == 0);
  highbyte = Wire.read();
  // ----- combine bytes
  highbyte = highbyte << 8;                             // shift highbyte to left
  rawAngle = highbyte | lowbyte;                        // combine bytes to get 12-bit value 11:0
  return rawAngle * 0.087890625;                        // 360/4096
}

// Return a array containing the angles from all 5 encoder
float* readAngles() {
  static float angles[5];
  uint8_t channels[5] = {1, 2, 6, 3, 4};  // Multiplexer channels for each encoder
  for (int i = 0; i < 5; i++) {
    selectMuxChannel(channels[i]);
    delay(2);                            // Reduced delay for quicker retrieval
    angles[i] = readAS5600Angle();       // Read angle from the encoder
  }
  angles[0] *= -1;
  angles[4] *= -1;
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