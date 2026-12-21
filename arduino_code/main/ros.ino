#include "global_variables.h"
#include "ros.h"

// States of the link with the micro-ROS agent
enum AgentState {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};
AgentState agentState = WAITING_AGENT;

// Create the node, publishers, subscribers and executor.
// Returns false as soon as one of them fails (agent gone, ...).
bool create_entities() {
  // Start from zero-initialized handles, so destroy_entities() is safe
  // even if the creation stopped half way.
  node = rcl_get_zero_initialized_node();
  subscriber_robot = rcl_get_zero_initialized_subscription();
  subscriber_gripper = rcl_get_zero_initialized_subscription();
  subscriber_enable = rcl_get_zero_initialized_subscription();
  subscriber_reset = rcl_get_zero_initialized_subscription();
  publisher_status = rcl_get_zero_initialized_publisher();
  publisher_joints = rcl_get_zero_initialized_publisher();
  publisher_pid = rcl_get_zero_initialized_publisher();
  publisher_encoder_states = rcl_get_zero_initialized_publisher();
  executor = rclc_executor_get_zero_initialized_executor();

  allocator = rcl_get_default_allocator();
  //create init_options
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  // create node
  RCCHECK(rclc_node_init_default(&node, "real_robot", "", &support));
  
  // create subscriber for robot traj
  RCCHECK(rclc_subscription_init_default(
    &subscriber_robot,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "real_robot/traj"
  ));
  // create subscriber for gripper traj
  RCCHECK(rclc_subscription_init_default(
    &subscriber_gripper,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
    "real_robot/gripper"
  ));
  // create subscriber for enabling/disabling motors
  RCCHECK(rclc_subscription_init_default(
    &subscriber_enable,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
    "real_robot/enable_motors"
  ));
  RCCHECK(rclc_subscription_init_default(
    &subscriber_reset,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Empty),
    "real_robot/reset"
  ));

  // create publisher for the status
  RCCHECK(rclc_publisher_init_default(
    &publisher_status,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
    "real_robot/status"
  ));
  // create publisher for the joints values
  RCCHECK(rclc_publisher_init_default(
    &publisher_joints,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "real_robot/measured/joints"
  ));
  // create publisher for the PID values {desired; measured; corrected}, during moves only
  RCCHECK(rclc_publisher_init_default(
    &publisher_pid,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "real_robot/debug/pid"
  ));
  // create publisher for the encoder states (one error code per encoder, 0 = OK)
  RCCHECK(rclc_publisher_init_default(
    &publisher_encoder_states,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
    "real_robot/encoder_states"
  ));

  // create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 6, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_robot, &msg_robot, &callback_robot_traj, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_gripper, &msg_gripper, &callback_gripper_traj, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_enable, &msg_enable, &callback_enable_motors, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber_reset, &msg_reset, &callback_reset_robot, ON_NEW_DATA));

  return true;
}

// Free everything create_entities() made. The agent may already be gone,
// so do not wait for its answer.
void destroy_entities() {
  rmw_context_t* rmw_context = rcl_context_get_rmw_context(&support.context);
  if (rmw_context != NULL) {
    (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  }

  rcl_publisher_fini(&publisher_status, &node);
  rcl_publisher_fini(&publisher_joints, &node);
  rcl_publisher_fini(&publisher_pid, &node);
  rcl_publisher_fini(&publisher_encoder_states, &node);
  rcl_subscription_fini(&subscriber_robot, &node);
  rcl_subscription_fini(&subscriber_gripper, &node);
  rcl_subscription_fini(&subscriber_enable, &node);
  rcl_subscription_fini(&subscriber_reset, &node);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

// Run X at most once every MS milliseconds (one timer per call site)
#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static unsigned long last_run = 0; \
  if (millis() - last_run >= (MS)) { X; last_run = millis(); } \
} while (0)

// Wait for the agent, connect, spin, and reconnect if the agent goes away.
// Call it every loop(). Returns true while connected to the agent.
// LED on = waiting for the agent, LED off = connected.
bool updateAgentConnection() {
  switch (agentState) {
    case WAITING_AGENT:
      digitalWrite(LED_BUILTIN, HIGH);
      EXECUTE_EVERY_N_MS(500,
        agentState = (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) ? AGENT_AVAILABLE : WAITING_AGENT);
      break;

    case AGENT_AVAILABLE:
      if (create_entities()) {
        agentState = AGENT_CONNECTED;
        digitalWrite(LED_BUILTIN, LOW);
        publishStatus("OK: Connected to agent");
      } else {
        destroy_entities();
        agentState = WAITING_AGENT;
      }
      break;

    case AGENT_CONNECTED:
      // 3 tries so a single lost ping does not drop the connection
      EXECUTE_EVERY_N_MS(1000,
        agentState = (rmw_uros_ping_agent(100, 3) == RMW_RET_OK) ? AGENT_CONNECTED : AGENT_DISCONNECTED);
      if (agentState == AGENT_CONNECTED) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
      }
      break;

    case AGENT_DISCONNECTED:
      destroy_entities();
      agentState = WAITING_AGENT;
      break;
  }
  return agentState == AGENT_CONNECTED;
}

// Allocate the memory of the messages. Done once at boot: the messages are
// kept across reconnections.
void setup_ros_messages() {
  bool success;
  // Status
  static micro_ros_utilities_memory_conf_t conf_pub_status = {0};
  conf_pub_status.max_string_capacity = (int)(MAX_SIZE / 5); // Set based on expected string length
  success = micro_ros_utilities_create_message_memory(
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
      &msg_status,
      conf_pub_status);
  if (!(success)) {
    error_loop();  // Not connected yet: the fast blinking LED tells the error
  }
  // Joints
  static micro_ros_utilities_memory_conf_t conf_pub_joints = {0};
  conf_pub_joints.max_ros2_type_sequence_capacity = (int)(MAX_SIZE / 5);
  conf_pub_joints.max_basic_type_sequence_capacity = (int)(MAX_SIZE / 5);
  success = micro_ros_utilities_create_message_memory(
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
      &msg_joints,
      conf_pub_joints);
  if (!(success)) {
    error_loop();  // Not connected yet: the fast blinking LED tells the error
  }
  // Encoder states: fixed size, a static buffer is enough
  static int32_t encoder_states_buffer[5];
  msg_encoder_states.data.data = encoder_states_buffer;
  msg_encoder_states.data.capacity = 5;
  msg_encoder_states.data.size = 0;
  // Traj
  static micro_ros_utilities_memory_conf_t conf_sub_r = {0};
  conf_sub_r.max_ros2_type_sequence_capacity = MAX_SIZE;
  conf_sub_r.max_basic_type_sequence_capacity = MAX_SIZE;
  success = micro_ros_utilities_create_message_memory(
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    &msg_robot,
    conf_sub_r
  );
  if (!(success)) {
    error_loop();  // Not connected yet: the fast blinking LED tells the error
  }
  // Gripper
  static micro_ros_utilities_memory_conf_t conf_sub_g = {0};
  conf_sub_g.max_ros2_type_sequence_capacity = (int)(MAX_SIZE / 2);
  conf_sub_g.max_basic_type_sequence_capacity = (int)(MAX_SIZE / 2);
  success = micro_ros_utilities_create_message_memory(
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
    &msg_gripper,
    conf_sub_g
  );
  if (!(success)) {
    error_loop();  // Not connected yet: the fast blinking LED tells the error
  }
}

// Publish the status on the topic /real_robot/status
void publishStatus(char* status) {
  rosidl_runtime_c__String__assign(&msg_status.data, status);
  RCSOFTCHECK(rcl_publish(&publisher_status, &msg_status, NULL));

  // Publish an int
  // char buffer[20]; // Buffer to store the string representation
  // itoa(*traj_gripper[i], buffer, 10); // Convert int to string in base 10
  // publishStatus(buffer);

}

// Publish an array of floats. msg_joints is used as the buffer for every
// Float32MultiArray we send: rcl_publish copies it right away.
void publishFloats(rcl_publisher_t* publisher, float* values, size_t size) {
  if (size > msg_joints.data.capacity) size = msg_joints.data.capacity;
  for (size_t i = 0; i < size; i++) {
    msg_joints.data.data[i] = (float_t)(values[i]);
  }
  msg_joints.data.size = size;
  RCSOFTCHECK(rcl_publish(publisher, &msg_joints, NULL));
}

// Publish the 6 measured joint values on the topic /real_robot/measured/joints
void publishJoints(float* measuredJointValues, size_t size) {
  publishFloats(&publisher_joints, measuredJointValues, size);
}

// Publish {desired; measured; corrected} (18 values) on the topic /real_robot/debug/pid
void publishPid(float* combinedArray, size_t size) {
  publishFloats(&publisher_pid, combinedArray, size);
}

// Publish one code per encoder on the topic /real_robot/encoder_states
// (0 = OK, otherwise the error code described in encoder.h)
void publishEncoderStates(const uint8_t* states, size_t size) {
  if (size > msg_encoder_states.data.capacity) size = msg_encoder_states.data.capacity;
  for (size_t i = 0; i < size; i++) {
    msg_encoder_states.data.data[i] = states[i];
  }
  msg_encoder_states.data.size = size;
  RCSOFTCHECK(rcl_publish(&publisher_encoder_states, &msg_encoder_states, NULL));
}

// Error loop: make the internal LED blink
void error_loop() {
  while(1){
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(200);
  }
}