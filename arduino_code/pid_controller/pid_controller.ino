// Run on terminal : 
// MicroXRCEAgent serial --dev /dev/ttyACM0 -b 115200

#include "global_variables.h"
#include "robot.h"
#include "encoder.h"

void error_loop() {
  while (true) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(200);
  }
}

void allocate_memory() {
  // Allocate memory for traj_robot
  for (size_t i = 0; i < (MAX_SIZE + 5) / 6; i++) {
    traj_robot[i] = (float_t*)malloc(6 * sizeof(float_t));
    if (traj_robot[i] == nullptr) {
      error_loop();  // Handle allocation failure
    }
  }
}

void hardcode_traj_robot() {
    
    // Fill the array
    float_t data[] = {0.0, 0.0, -0.0, -0.0, -0.0, -0.0, -0.3, 0.0, -0.0, -0.0, -0.0, -0.0, -1.1, 0.0, -0.0, -0.0, -0.0, -0.0, -2.6, 0.0, -0.0, -0.0, -0.0, -0.0, -4.6, 0.0, -0.0, -0.0, -0.0, -0.0, -7.2, 0.0, -0.0, -0.0, -0.0, -0.0, -10.3, 0.0, -0.0, -0.0, -0.0, -0.0, -14.0, 0.0, -0.0, -0.0, -0.0, -0.0, -18.3, -0.0, -0.0, -0.0, -0.0, -0.0, -23.2, -0.0, -0.0, -0.0, -0.0, -0.0, -28.6, -0.0, 0.0, -0.0, -0.0, -0.0, -34.3, -0.0, 0.0, -0.0, -0.0, -0.0, -39.5, -0.0, 0.0, -0.0, -0.0, -0.0, -44.0, -0.0, 0.0, -0.0, -0.0, -0.0, -48.0, -0.0, 0.0, -0.0, -0.0, -0.0, -51.4, -0.0, 0.0, -0.0, -0.0, -0.0, -54.3, -0.0, 0.0, -0.0, -0.0, 0.0, -56.5, -0.0, 0.0, -0.0, -0.0, 0.0, -58.2, -0.0, 0.0, -0.0, -0.0, 0.0, -59.4, -0.0, 0.0, -0.0, -0.0, 0.0, -59.9, -0.0, 0.0, -0.0, -0.0, 0.0, -60.0, -0.0, 0.0, -0.0, -0.0, 0.0};
    num_rows = num_rows = sizeof(data) / sizeof(data[0]) / 6; // Number of rows based on your dataset size (258 elements / 6)

    for (size_t i = 0; i < num_rows; ++i) {
        for (size_t j = 0; j < 6; ++j) {
            traj_robot[i][j] = data[i * 6 + j];
        }
    }
}

// ------ SETUP ------
void setup() {
  Serial.begin(115200);

  // Blink LED
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  for (int i=0; i<4; i++) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(200);
  }

  // ------ STEPPERS ------
  setup_steppers();
  Serial.println("OK: Setup - Steppers");

  // ------ ENCODER ------
  setup_encoders();
  Serial.println("OK: Setup - Encoders");

  // ------ MEMORY ------
  allocate_memory();
  Serial.println("OK: Setup - Memory");

  Serial.println("OK: Setup succeded");
  digitalWrite(LED_BUILTIN, LOW);

}

// ----- LOOP ------
void loop() {

  if (Serial.available() > 0) {

    String input = Serial.readStringUntil('\n');
    // Trim any extra whitespace from the input string
    input.trim();
    // Check if the input string is exactly "go"
    if (input.equalsIgnoreCase("go")) {
      // Serial.println("GO");
      stepper[0].disableOutputs();

      hardcode_traj_robot();
      delay(200);
      // Move robot
      moveRobot();

      delay(3000);
      stepper[0].enableOutputs();
  
    }
    
  }
  
}
