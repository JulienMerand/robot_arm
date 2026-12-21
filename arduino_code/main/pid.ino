#include "global_variables.h"
#include "pid.h"

float* pid(const float* desiredAngles, const float* actualAngles, float* integral, float* prev_error, float dt = 0.1) {
  
  // Static array to hold the corrected steps
  static float correctedAngles[6];

  for (size_t joint = 0; joint < 6; joint++) {
    
    // Error
    float error = desiredAngles[joint] - actualAngles[joint];

    // PID: Integral
    integral[joint] += error * dt;

    // PID: Derivative
    float derivative = (error - prev_error[joint]) / dt;

    // PID: Output
    float pid_output = (Kp * error + Ki * integral[joint] + Kd * derivative);

    // Corrected angles
    correctedAngles[joint] = actualAngles[joint] + pid_output;

    // update the previous error for next derivative
    prev_error[joint] = error;

  }

  return correctedAngles;

}