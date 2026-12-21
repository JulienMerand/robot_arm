#ifndef ROS_H
#define ROS_H

#include <micro_ros_arduino.h>
#include <micro_ros_utilities/type_utilities.h>
#include <micro_ros_utilities/string_utilities.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/empty.h>
#include <rosidl_runtime_c/string_functions.h>
#include <std_msgs/msg/bool.h>
#include <rmw_microros/rmw_microros.h>

// ###################
// VARIABLES
// ###################
rcl_publisher_t publisher_status;
rcl_publisher_t publisher_joints;
rcl_publisher_t publisher_pid;
rcl_publisher_t publisher_encoder_states;
rcl_subscription_t subscriber_robot;
rcl_subscription_t subscriber_gripper;
rcl_subscription_t subscriber_enable;
rcl_subscription_t subscriber_reset;
std_msgs__msg__Bool msg_enable;
std_msgs__msg__String msg_status;
std_msgs__msg__Float32MultiArray msg_joints;
std_msgs__msg__Int32MultiArray msg_encoder_states;
std_msgs__msg__Float32MultiArray msg_robot;
std_msgs__msg__Int32MultiArray msg_gripper;
std_msgs__msg__Empty msg_reset;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

// ###################
// FUNCTIONS
// ###################
// Used while creating the ROS entities: give up and return false on failure,
// the connection is then retried once the agent answers again.
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){return false;}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void setup_ros_messages();
bool create_entities();
void destroy_entities();
bool updateAgentConnection();
void publishStatus(char*);
void publishJoints(float*, size_t);
void publishPid(float*, size_t);
void publishEncoderStates(const uint8_t*, size_t);
void callback_enable_motors(const void* msgin);
void callback_reset_robot(const void* msgin);
void error_loop();

#endif