#ifndef PID_H
#define PID_H

// ###################
// VARIABLES
// ###################

#define MAX_OUTPUT 50.0  // Define your maximum output limit

// PID constants
float Kp[6] = {2.0,   1.0,   1.0,   1.8,   1.0,   1.0};
float Ki[6] = {1.5,   0.0,   0.0,   4.0,   0.0,   0.0};
float Kd[6] = {0.001,   0.0,   0.0,   0.001, 0.0,   0.0};

// ###################
// FUNCTIONS
// ###################

// PID
float* pid(const float*, const float*, float*, float*, float);

#endif