#ifndef PID_H
#define PID_H

// ###################
// VARIABLES
// ###################

// PID constants
float Kp = 1.5;
float Ki = 0.2;
float Kd = 0.0;

// ###################
// FUNCTIONS
// ###################

// PID
float* pid(const float*, const float*, float*, float*, float);

#endif