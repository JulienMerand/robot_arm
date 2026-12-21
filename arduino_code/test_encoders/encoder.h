#ifndef ENCODER_H
#define ENCODER_H

#include <Wire.h>

// Multiplexer I2C address
#define TCA9548A_ADDRESS 0x70

// AS5600 I2C address
#define AS5600_ADDRESS 0x36


// ###################
// VARIABLES
// ###################

float gearRatio[5] = {10.25, 5.45, 22.0, 1.0, 4.4};
float startJointValues[5];
bool encoderOk[5] = {false, false, false, false, false};  // Did the last read of this joint succeed?
bool hasStart[5] = {false, false, false, false, false};   // Is the start angle of this joint known?
int previousQuadrants[5] = {0, 0, 0, 0, 0};
int numberOfTurns[5] = {0, 0, 0, 0, 0};

// ###################
// FUNCTIONS
// ###################
void setup_encoders();
bool selectMuxChannel(uint8_t);
bool readAS5600Angle(float&);
float* readAngles();
int getQuadrant(float);
float* getRealJointValues();
float generateNoise(float);
float* getSimulatedJointValues(const float*);

#endif