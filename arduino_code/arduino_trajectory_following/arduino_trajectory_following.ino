// Run on terminal : 
// MicroXRCEAgent serial --dev /dev/ttyACM0 -b 115200

#include "define.h"

#include <micro_ros_arduino.h>
#include <micro_ros_utilities/type_utilities.h>
#include <micro_ros_utilities/string_utilities.h>

#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/string.h>
#include <rosidl_runtime_c/string_functions.h>

#define MAX_SIZE 500

// ROS
rcl_publisher_t publisher;
rcl_subscription_t subscriber_robot;
rcl_subscription_t subscriber_gripper;
std_msgs__msg__String msg_pub;
std_msgs__msg__Int32MultiArray msg_robot;
std_msgs__msg__Int32MultiArray msg_gripper;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

// STEPPER
bool cb_robot_called = false;
bool gripper_moveable = false;
int32_t* traj_steps[MAX_SIZE] = {nullptr}; // Global pointer for the 2D array
int32_t* traj_gripper[MAX_SIZE] = {nullptr};
size_t num_rows = 0; 
size_t num_gripper_pos = 0;


// ENCODER
int lowbyte;
word highbyte;
int rawAngle;
float degAngle;

float gearRatio[5] = {10.25, 5.45, 22.0, 1.0, 4.4};
float startJointValues[5];
float currentJointValues[5];
int previousQuadrants[5] = {0, 0, 0, 0, 0};
int numberOfTurns[5] = {0, 0, 0, 0, 0};
float realJointValues[5];

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

// ------ STEPPER ------

void updateMotorSpeed(float speed, float accel) {
  // Update the speed and acceleration of the steppers
  stepper[0].setMaxSpeed(speed*10.25);
  stepper[0].setAcceleration(accel*10.25);
  stepper[1].setMaxSpeed(speed*5.45);
  stepper[1].setAcceleration(accel*5.45);
  stepper[2].setMaxSpeed(speed*5.45);
  stepper[2].setAcceleration(accel*5.45);
  stepper[3].setMaxSpeed(speed*22);
  stepper[3].setAcceleration(accel*22);
  stepper[4].setMaxSpeed(speed);
  stepper[4].setAcceleration(accel);
  stepper[5].setMaxSpeed(speed*4.4);
  stepper[5].setAcceleration(accel*4.4);
  stepper[6].setMaxSpeed(speed);
  stepper[6].setAcceleration(accel);
}

// ------ ENCODER ------

// Function to select I2C channel on the multiplexer
void selectMuxChannel(uint8_t channel) {
  if (channel > 7) return;  // Mux has 8 channels (0-7)
  Wire.beginTransmission(TCA9548A_ADDRESS);
  Wire.write(1 << channel); // Select the channel by sending a bitmask
  Wire.endTransmission();
}

// Read the angle (deg) from the selected encoder on the multiplexer
float readAS5600Angle() {
  // Request the two bytes for the angle (low byte 0x0C, high byte 0x0D)
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(0x0D);                                     //figure 21 - register map: Raw angle (7:0)
  Wire.endTransmission();                               //end transmission
  Wire.requestFrom(AS5600_ADDRESS, 1);                            //request from the sensor
  while (Wire.available() == 0);                        //wait until it becomes available
  lowbyte = Wire.read();                                //Reading the data after the request
  // ----- read high-order bits 11:8
  Wire.beginTransmission(AS5600_ADDRESS);
  Wire.write(0x0C);                                     //figure 21 - register map: Raw angle (11:8)
  Wire.endTransmission();
  Wire.requestFrom(AS5600_ADDRESS, 1);
  while (Wire.available() == 0);
  highbyte = Wire.read();
  // ----- combine bytes
  highbyte = highbyte << 8;                             // shift highbyte to left
  rawAngle = highbyte | lowbyte;                        // combine bytes to get 12-bit value 11:0
  return rawAngle * 0.087890625;                        // 360/4096
}

// Return a array containing the angles from all 5 encoder
float* readAngles() {
  static float angles[5];
  uint8_t channels[5] = {1, 2, 6, 3, 4};  // Multiplexer channels for each encoder
  for (int i = 0; i < 5; i++) {
    selectMuxChannel(channels[i]);
    delay(2);                            // Reduced delay for quicker retrieval
    angles[i] = readAS5600Angle();       // Read angle from the encoder
  }
  return angles;
}

// Get the quadrant in which the angle is
int getQuadrant(float angle) {
  if(angle >= 0 && angle <= 90) return 1;
  else if(angle > 90 && angle <= 180) return 2;
  else if(angle > 180 && angle <= 270) return 3;
  else if(angle > 270 && angle < 360) return 4;
  return 0;  // Default value if out of range
}

// Update the array realJointValues[] with the joint angles using the specified gear ratio
void updateRealJointValues() {
  // Get the current joint angles
  float* currentAngles = readAngles();
  for (int i = 0; i < 5; i++) {
    currentJointValues[i] = currentAngles[i] - startJointValues[i];
    if (currentJointValues[i] < 0) {        // Normalization
      currentJointValues[i] += 360;
    }
    int currentQuadrant = getQuadrant(currentJointValues[i]);
    if (currentQuadrant != previousQuadrants[i]) { // If quadrant changed
      if (currentQuadrant == 1 && previousQuadrants[i] == 4) numberOfTurns[i]++;
      if (currentQuadrant == 4 && previousQuadrants[i] == 1) numberOfTurns[i]--;
      previousQuadrants[i] = currentQuadrant;
    }
    // Calculate the real joint values with gear ratio
    realJointValues[i] = ((numberOfTurns[i] * 360) + currentJointValues[i]) / gearRatio[i];
  }
}

// ------ ROS ------
void publishStatus(char* status) {
  rosidl_runtime_c__String__assign(&msg_pub.data, status);
  RCSOFTCHECK(rcl_publish(&publisher, &msg_pub, NULL));

  // Publish an int
  // char buffer[20]; // Buffer to store the string representation
  // itoa(*traj_gripper[i], buffer, 10); // Convert int to string in base 10
  // publishStatus(buffer);

}

void error_loop(){
  while(1){
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(200);
  }
}

void callback_gripper_traj(const void* msgin) {
  
  publishStatus("OK: Data received");

  const std_msgs__msg__Int32MultiArray* msg = (const std_msgs__msg__Int32MultiArray*)msgin;
  
  // Determine the size of the incoming data
  num_gripper_pos = msg->data.size; // Total number of elements in the array

  // Reuse the same buffer for traj_steps
  for (size_t i = 0; i < num_gripper_pos; i++) {
    memset(traj_gripper[i], 0, sizeof(int32_t));
  }
  
  // Fill the traj_gripper array
  for (size_t i = 0; i < num_gripper_pos; i++) {
    *traj_gripper[i] = msg->data.data[i];
  }

  gripper_moveable = true;
}

void callback_robot_traj(const void* msgin) {

  publishStatus("OK: Data received");

  const std_msgs__msg__Int32MultiArray* msg = (const std_msgs__msg__Int32MultiArray*)msgin;

  // Determine the size of the incoming data
  size_t total_size = msg->data.size; // Total number of elements in the array
  num_rows = total_size / 7;          // Calculate the number of rows

  // Reuse the same buffer for traj_steps
  for (size_t i = 0; i < num_rows; i++) {
    memset(traj_steps[i], 0, 7 * sizeof(int32_t));
  }
  
  // Fill the traj_steps array
  for (size_t i = 0; i < num_rows; i++) {
    for (size_t j = 0; j < 7; j++) {
      traj_steps[i][j] = msg->data.data[i * 7 + j];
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

  // Micro ROS transport
  set_microros_transports();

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
  updateMotorSpeed(50, 30);

  gripper.attach(PIN_GRIPPER);

  // ------ ENCODER ------
  // delay(50);
  // // Initialize I2C
  // Wire.begin();
  // // Initialize startValues with initial joint positions
  // float* initialAngles = readAngles();
  // for (int i = 0; i < 5; i++) {
  //   startJointValues[i] = initialAngles[i];
  // }

  // ------ ROS ------
  allocator = rcl_get_default_allocator();
  //create init_options
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  // create node
  RCCHECK(rclc_node_init_default(&node, "real_robot", "", &support));
  // create subscriber for robot traj
  RCCHECK(rclc_subscription_init_default(
    &subscriber_robot,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
    "real_robot/traj"
  ));
  // create subscriber for gripper traj
  RCCHECK(rclc_subscription_init_default(
    &subscriber_gripper,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
    "real_robot/gripper"
  ));
  // create publisher for the status
  RCCHECK(rclc_publisher_init_default(
    &publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
    "real_robot/status"
  ));
  // create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_robot, &msg_robot, &callback_robot_traj, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_gripper, &msg_gripper, &callback_gripper_traj, ON_NEW_DATA));

  // Assign memory for the string message
  static micro_ros_utilities_memory_conf_t conf_pub = {0};
  conf_pub.max_string_capacity = 50; // Set based on expected string length
  micro_ros_utilities_create_message_memory(
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
      &msg_pub,
      conf_pub);
  // Assign memory for the subscribers
  static micro_ros_utilities_memory_conf_t conf_sub_r = {0};
  conf_sub_r.max_ros2_type_sequence_capacity = MAX_SIZE;
  conf_sub_r.max_basic_type_sequence_capacity = MAX_SIZE;
  bool success1 = micro_ros_utilities_create_message_memory(
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
    &msg_robot,
    conf_sub_r
  );
  if (!(success1)) {
    publishStatus("ERROR: Memory usage error (robot)");
    error_loop();
  }
  static micro_ros_utilities_memory_conf_t conf_sub_g = {0};
  conf_sub_g.max_ros2_type_sequence_capacity = (int)(MAX_SIZE / 2);
  conf_sub_g.max_basic_type_sequence_capacity = (int)(MAX_SIZE / 2);
  bool success2 = micro_ros_utilities_create_message_memory(
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
    &msg_gripper,
    conf_sub_g
  );

  if (!(success2)) {
    publishStatus("ERROR: Memory usage error (gripper)");
    error_loop();
  }

  // Allocate memory for traj_steps
  for (size_t i = 0; i < (MAX_SIZE + 6) / 7; i++) {
    traj_steps[i] = (int32_t*)malloc(7 * sizeof(int32_t));
    if (traj_steps[i] == nullptr) {
      publishStatus("ERROR: Memory allocation error (traj_steps)");
      error_loop();  // Handle allocation failure
    }
  }

  // Allocate memory for traj_gripper
  for (size_t i = 0; i < MAX_SIZE / 2; i++) {
    traj_gripper[i] = (int32_t*)malloc(sizeof(int32_t));
    if (traj_gripper[i] == nullptr) {
      publishStatus("ERROR: Memory allocation error (traj_gripper)");
      error_loop();  // Handle allocation failure
    }
  }

  publishStatus("OK: Setup succeded");

  digitalWrite(LED_BUILTIN, LOW);
}

// ----- LOOP ------
void loop() {
  // Move gripper
  if(gripper_moveable){
    moveGripper();
    publishStatus("OK: Robot moved");
    gripper_moveable = false;
  }
  // Move robot
  if(cb_robot_called){
    moveRobot();
    publishStatus("OK: Robot moved");
    cb_robot_called = false;
  }
  // Spin executor
  RCCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
}

void moveGripper() {
  for (int i=1; i < num_gripper_pos; i++) {
    gripper.write(*traj_gripper[i]);
  }
}

void moveRobot() {

  // For each trajectory steps
  for (int i=1; i < num_rows; i++) {
    
    // Loop through each motor to find the maximum step difference
    int max_step_diff = 0;
    for (size_t motor = 0; motor < 7; motor++) {
      int step_diff = abs(traj_steps[i][motor] - traj_steps[i-1][motor]);
      if (step_diff > max_step_diff) {
          max_step_diff = step_diff;
      }
    }

    // Speed in steps/second, each step is 0.1 seconds apart
    float scaled_speed = (max_step_diff / 0.1) * 0.1;
    float speed = scaled_speed < MAX_SPEED ? scaled_speed : MAX_SPEED;
    updateMotorSpeed(speed, 30);

    // Measure the Joint Angles 
    // updateRealJointValues();

    // Move steppers to the target positions synchronously
    steppers.moveTo((long *)traj_steps[i]);
    // Run the steppers to the target positions
    bool ret = steppers.runSpeedToPosition();

  }

}

