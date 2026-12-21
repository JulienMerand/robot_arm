// #include <Wire.h>
// #include "global_variables.h"
#include "encoder.h" //[cite: 11]
#include "robot.h"   // Required to control the steppers[cite: 17]

void setup() {
  Serial.begin(115200);
  while (!Serial); 

  // 1. Initialize and release the steppers so they can be moved by hand
  setup_steppers();         // Initialize pins[cite: 18]
  setMotorsEnable(false);   // Explicitly release the motors[cite: 18]

  // 2. Initialize the encoders
  setup_encoders(); //[cite: 12]

  // 3. Send a legend header for the Serial Plotter 
  Serial.println("Joint1,Joint2,Joint3,Joint4,Joint5");
}

void loop() {
  // Fetch the real joint values[cite: 12]
  float* joint_values = getRealJointValues(); 

  // Print the values separated ONLY by commas for the Serial Plotter.
  // A joint whose encoder did not answer this time is printed as ERR.
  for (int i = 0; i < 5; i++) {
    if (encoderOk[i]) {
      Serial.print(joint_values[i], 2);
    } else {
      Serial.print("ERR");
    }
    
    if (i < 4) {
      Serial.print(","); // Comma separator
    }
  }
  
  // A newline tells the plotter to draw the next frame
  Serial.println(); 

  // Wait 50ms for a smooth 20Hz trace
  delay(50);
}