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

int lowbyte;
word highbyte;
int rawAngle;
float degAngle;

float gearRatio[5] = {10.25, 5.45, 22.0, 1.0, 4.4};
float startJointValues[5];
int previousQuadrants[5] = {0, 0, 0, 0, 0};
int numberOfTurns[5] = {0, 0, 0, 0, 0};

// ###################
// FUNCTIONS
// ###################
void setup_encoders();
void selectMuxChannel(uint8_t);
float readAS5600Angle();
float* readAngles();
int getQuadrant(float);
float* getRealJointValues();
float generateNoise(float);
float* getSimulatedJointValues(const float*);

#endif