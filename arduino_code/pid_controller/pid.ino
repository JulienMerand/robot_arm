#include "global_variables.h"
#include "pid.h"

float* pid(const float* desiredAngles, const float* actualAngles, float* integral, float* prev_error, float dt = 0.1) {
  
  // Static array to hold the corrected steps
  static float correctedAngles[6];

  for (size_t joint = 0; joint < 6; joint++) {
    
    // Error
    float error = desiredAngles[joint] - actualAngles[joint];

    // PID: Proportional
    float proportional = error;

    // PID: Integral
    integral[joint] += error * dt;

    // PID: Derivative
    float derivative = (error - prev_error[joint]) / dt;

    // PID: Output
    float pid_output = (Kp[joint] * proportional + Ki[joint] * integral[joint] + Kd[joint] * derivative);

    // Saturation: Clamp the pid_output between -MAX_OUTPUT and MAX_OUTPUT
    if (pid_output > MAX_OUTPUT) {
        pid_output = MAX_OUTPUT;
    } else if (pid_output < -MAX_OUTPUT) {
        pid_output = -MAX_OUTPUT;
    }

    // Corrected angles
    correctedAngles[joint] = actualAngles[joint] + pid_output;

    // update the previous error for next derivative
    prev_error[joint] = error;

  }

  return correctedAngles;

}