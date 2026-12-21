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

// Due pin wired to the TCA9548A RESET pin, or -1 if it is not wired.
// Without it, an encoder that shorts SDA cannot be cut off the bus (code 8 below).
#define MUX_RESET_PIN -1

float gearRatio[5] = {10.25, 5.45, 22.0, 1.0, 4.4};
float lastEncoderAngles[5];               // Last good raw encoder reading (deg, 0..360)
float motorTravel[5] = {0, 0, 0, 0, 0};   // Motor shaft rotation since the zero (deg, any sign, many turns)

// Result of the last read of each encoder, published on real_robot/encoder_states:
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
uint8_t encoderError[5] = {ENC_OK, ENC_OK, ENC_OK, ENC_OK, ENC_OK};
bool hasStart[5] = {false, false, false, false, false};  // Is the zero of this joint known?

// ###################
// FUNCTIONS
// ###################
void setup_encoders();
void reset_encoders();
void setJointZero(int, float);
uint8_t selectMuxChannel(uint8_t);
void deselectMux();
bool recoverI2CBus();
uint8_t readAS5600Angle(float&);
float* readAngles();
float* getRealJointValues();
float generateNoise(float);
float* getSimulatedJointValues(const float*);

#endif