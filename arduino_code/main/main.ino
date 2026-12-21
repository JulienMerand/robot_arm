// Run on terminal : 
// MicroXRCEAgent serial --dev /dev/ttyACM0 -b 115200

#include "global_variables.h"
#include "robot.h"
#include "ros.h"
#include "encoder.h"

unsigned long last_publish_time = 0;
bool cb_enable_called = false;
bool target_motor_state = false;
bool cb_reset_called = false;

// Tell /real_robot/status when an encoder is lost or back.
// "Back" is only sent after 10 good reads in a row (1 s), so a loose cable
// does not flood the topic.
void reportEncoderChanges() {
  static bool reportedLost[5] = {false, false, false, false, false};
  static uint8_t goodReads[5] = {0, 0, 0, 0, 0};
  char text[64];
  for (int i = 0; i < 5; i++) {
    if (encoderError[i] != ENC_OK) {
      goodReads[i] = 0;
      if (!reportedLost[i]) {
        snprintf(text, sizeof(text), "ERROR: Encoder J%d not responding (code %d)", i + 1, encoderError[i]);
        publishStatus(text);
        reportedLost[i] = true;
      }
    } else if (reportedLost[i] && ++goodReads[i] >= 10) {
      snprintf(text, sizeof(text), "OK: Encoder J%d back", i + 1);
      publishStatus(text);
      reportedLost[i] = false;
    }
  }
}

// Read the encoders, then publish real_robot/encoder_states and the 6 joint
// values on real_robot/measured/joints. A joint whose encoder failed keeps its
// last good value; encoder_states, sent first, says which ones are stale.
// Returns the 6 joint values (J6 has no encoder: its last commanded angle).
float* publishMeasuredJoints() {
  static float joints[6];
  float* measured = getRealJointValues();
  for (int j = 0; j < 5; j++) {
    joints[j] = measured[j];
  }
  joints[5] = commandedJ6;
  publishEncoderStates(encoderError, 5);
  publishJoints(joints, 6);
  reportEncoderChanges();
  return joints;
}

void allocate_memory() {
  // Allocate memory for traj_robot
  for (size_t i = 0; i < (MAX_SIZE + 5) / 6; i++) {
    traj_robot[i] = (float_t*)malloc(6 * sizeof(float_t));
    if (traj_robot[i] == nullptr) {
      error_loop();  // Not connected yet: the fast blinking LED tells the error  // Handle allocation failure
    }
  }

  // Allocate memory for traj_gripper
  for (size_t i = 0; i < MAX_SIZE / 2; i++) {
    traj_gripper[i] = (int32_t*)malloc(sizeof(int32_t));
    if (traj_gripper[i] == nullptr) {
      error_loop();  // Not connected yet: the fast blinking LED tells the error  // Handle allocation failure
    }
  }
}

// Callback for the enable_motors topic
void callback_enable_motors(const void* msgin) {
  const std_msgs__msg__Bool* msg = (const std_msgs__msg__Bool*)msgin;
  target_motor_state = msg->data; // true = block, false = release
  cb_enable_called = true;
}

// Callback for the reset topic
void callback_reset_robot(const void* msgin) {
  // Empty messages contain no data, so we just set the flag
  cb_reset_called = true; 
}

void callback_gripper_traj(const void* msgin) {
  
  publishStatus("OK: Data received");

  const std_msgs__msg__Int32MultiArray* msg = (const std_msgs__msg__Int32MultiArray*)msgin;
  
  // Determine the size of the incoming data
  num_gripper_pos = msg->data.size; // Total number of elements in the array

  // Reuse the same buffer for traj_steps
  for (size_t i = 0; i < num_gripper_pos; i++) {
    memset(traj_gripper[i], 0, sizeof(float_t));
  }
  
  // Fill the traj_gripper array
  for (size_t i = 0; i < num_gripper_pos; i++) {
    *traj_gripper[i] = msg->data.data[i];
  }

  cb_gripper_called = true;
}

void callback_robot_traj(const void* msgin) {

  publishStatus("OK: Data received");

  const std_msgs__msg__Float32MultiArray* msg = (const std_msgs__msg__Float32MultiArray*)msgin;

  // Determine the size of the incoming data
  size_t total_size = msg->data.size; // Total number of elements in the array
  num_rows = total_size / 6;          // Calculate the number of rows

  // Reuse the same buffer for traj_robot
  for (size_t i = 0; i < num_rows; i++) {
    memset(traj_robot[i], 0, 6 * sizeof(float_t));
  }
  
  // Fill the traj_robot array
  for (size_t i = 0; i < num_rows; i++) {
    for (size_t j = 0; j < 6; j++) {
      traj_robot[i][j] = msg->data.data[i * 6 + j];
    }
  }

  cb_robot_called = true;
}

// ------ SETUP ------
void setup() {
  
  // Blink LED
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  for (int i=0; i<4; i++) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(200);
  }

  // Micro ROS transports. The agent does not need to be running yet:
  // loop() waits for it (LED on) and reconnects if it goes away.
  set_microros_transports();

  // ------ ROS MESSAGES ------
  setup_ros_messages();

  // ------ STEPPERS ------
  setup_steppers();

  // ------ ENCODER ------
  setup_encoders();

  // ------ MEMORY ------
  allocate_memory();
}

// ----- LOOP ------
void loop() {

  // Wait for the agent, then spin the executor (callbacks run here)
  if (!updateAgentConnection()) {
    return;
  }

  if (cb_reset_called) {
    reset_encoders();
    reset_steppers();
    cb_robot_called = false;
    cb_gripper_called = false;
    
    publishStatus("OK: Robot fully reset to 0.0");
    cb_reset_called = false;
  }

  // Toggle motor power
  if(cb_enable_called){
    setMotorsEnable(target_motor_state);
    if(target_motor_state) {
      publishStatus("OK: Motors BLOCKED");
    } else {
      publishStatus("OK: Motors RELEASED");
    }
    cb_enable_called = false;
  }

  // Move gripper
  if(cb_gripper_called){
    moveGripper();
    publishStatus("OK: Robot moved");
    cb_gripper_called = false;
  }

  // Move robot
  if(cb_robot_called){
    moveRobot();
    publishStatus("OK: Robot moved");
    cb_robot_called = false;
  }

  // --- Continuously publish joint values ---
  if (millis() - last_publish_time >= PUBLISH_INTERVAL_MS) {
    publishMeasuredJoints();
    last_publish_time = millis();
  }
}



