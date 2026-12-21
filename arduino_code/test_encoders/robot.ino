#include "global_variables.h"
#include "robot.h"
// #include "encoder.h"
// #include "pid.h"
// #include "ros.h"

void setup_steppers() {
  // Broche de contrôle d'activation du moteur
  stepper[0].setEnablePin(ENA_1);
  stepper[1].setEnablePin(ENA_2A);
  stepper[2].setEnablePin(ENA_2B);
  stepper[3].setEnablePin(ENA_3);
  stepper[4].setEnablePin(ENA_4);
  stepper[5].setEnablePin(ENA_5);
  stepper[6].setEnablePin(ENA_6);

  // Activation des moteurs
  for(int i=0; i<7; i++){
    stepper[i].disableOutputs();
  }
  // Multistepper group
  for(int i=0; i<7; i++){
    steppers.addStepper(stepper[i]);
  }
  // Update the speed and acceleration of the steppers
  // updateMotorSpeed(100, 30);
  // Attach the griper to the corresponding pin
  gripper.attach(PIN_GRIPPER);
}

// // Converts a list of angles (in degrees or radians) to step counts for 7 motors.
// int* ang2step(float* Ang) {
//   // Constants
//   const int MicroStep = 8;  // Microstepping factor
//   const float DegPerStep = 1.8 / MicroStep;  // Degrees per step with microstepping
//   const float GearRatio[6] = {10.25, 5.45, 22.0, 1.0, 4.4, 1.0};  // Gear ratios for each motor
//   // Static array to hold step counts (must be static for returning the pointer)
//   static int steps[7];
//   // Calculate steps for each motor
//   steps[0] = int(-1 * Ang[0] * GearRatio[0] / DegPerStep);
//   steps[1] = int( 1 * Ang[1] * GearRatio[1] / DegPerStep);
//   steps[2] = int(-1 * Ang[1] * GearRatio[1] / DegPerStep);
//   steps[3] = int( 1 * Ang[2] * GearRatio[2] / 1.8);  // No microstepping for this motor
//   steps[4] = int(-1 * Ang[3] * GearRatio[3] / DegPerStep);
//   steps[5] = int(-1 * Ang[4] * GearRatio[4] / DegPerStep);
//   steps[6] = int(-1 * Ang[5] * GearRatio[5] / DegPerStep);

//   return steps;
// }

// // Update the speed and acceleration of the steppers
// void updateMotorSpeed(float speed, float accel) {
//   stepper[0].setMaxSpeed(speed*10.25);
//   stepper[0].setAcceleration(accel*10.25);
//   stepper[1].setMaxSpeed(speed*5.45);
//   stepper[1].setAcceleration(accel*5.45);
//   stepper[2].setMaxSpeed(speed*5.45);
//   stepper[2].setAcceleration(accel*5.45);
//   stepper[3].setMaxSpeed(speed*22);
//   stepper[3].setAcceleration(accel*22);
//   stepper[4].setMaxSpeed(speed);
//   stepper[4].setAcceleration(accel);
//   stepper[5].setMaxSpeed(speed*4.4);
//   stepper[5].setAcceleration(accel*4.4);
//   stepper[6].setMaxSpeed(speed);
//   stepper[6].setAcceleration(accel);
// }

// // Move the gripper
// void moveGripper() {
//   for (int i=1; i < num_gripper_pos; i++) {
//     gripper.write(*traj_gripper[i]);
//   }
// }

// // Move the robot
// void moveRobot() {
  
//   // Initialize PID parameters
//   float integral[6] = {0.0};
//   float prev_error[6] = {0.0};
//   int prevSteps[7] = {0};

//   // For each trajectory steps
//   for (int i=1; i < num_rows; i++) {
    
//     // Combined array to be published {desired; measured; corrected}
//     float combinedArray[3*6];

//     // Desired joint angles at this time step
//     float desiredAngles[6];
//     for (size_t joint = 0; joint < 6; joint++) {
//       desiredAngles[joint] = traj_robot[i][joint];
//     }

//     // Fill up combinedArray
//     for (int i = 0; i < 6; i++) {
//         combinedArray[i] = desiredAngles[i];
//     }

//     // Measure the Joint Angles 
//     float* measuredJointValues = getRealJointValues();
//     // float* measuredJointValues = getSimulatedJointValues(desiredAngles);
//     // Create a complete 6 joint array
//     float completeMeasuredAngles[6];
//     for (int j = 0; j < 5; j++) {
//         completeMeasuredAngles[j] = measuredJointValues[j];  // Copy measured joint values
//     }
//     completeMeasuredAngles[5] = desiredAngles[5];

//     // Fill up combinedArray
//     for (int i = 0; i < 6; i++) {
//         combinedArray[6 + i] = completeMeasuredAngles[i];
//     }

//     // Apply PID
//     float* correctedAngles = pid(desiredAngles, completeMeasuredAngles, integral, prev_error);

//     // Fill up combinedArray    
//     for (int i = 0; i < 6; i++) {
//         combinedArray[2*6 + i] = correctedAngles[i];
//     }
//     // Publish combinedArray
//     publishJoints(combinedArray, 18);

//     // Convert into steps
//     // int* correctedSteps = ang2step(correctedAngles);
//     int* correctedSteps = ang2step(desiredAngles);

//     // Speed in steps/second, at this time step
//     int max_step_diff = 0;
//     for (size_t motor = 0; motor < 7; motor++) {
//       int step_diff = abs(correctedSteps[motor] - prevSteps[motor]);
//       if (step_diff > max_step_diff) {
//           max_step_diff = step_diff;
//       }
//     }
//     float scaled_speed = (max_step_diff / 0.1) * 0.1;
//     float speed = scaled_speed < MAX_SPEED ? scaled_speed : MAX_SPEED;
//     updateMotorSpeed(speed, 30);

//     // Move steppers synchronously
//     steppers.moveTo((long*)correctedSteps);
//     steppers.runSpeedToPosition();

//     // Update prevSteps
//     for (int motor = 0; motor < 7; motor++) {
//       prevSteps[motor] = correctedSteps[motor];
//     }
    
//   }

// }


// Enable or disable motor holding torque
void setMotorsEnable(bool state) {
  for (int i = 0; i < 7; i++) {
    if (state) {
      stepper[i].disableOutputs();  // Send current to block motors
    } else {
      stepper[i].enableOutputs(); // Cut current to release motors
    }
  }
}