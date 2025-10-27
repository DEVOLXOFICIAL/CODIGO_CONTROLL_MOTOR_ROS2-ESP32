#include <micro_ros_arduino.h>

#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/float64_multi_array.h>
#include <std_msgs/msg/int64_multi_array.h>
#include <std_msgs/msg/multi_array_dimension.h>

#include <AccelStepper.h>
#include <MultiStepper.h>

#include "rosidl_runtime_c/string_functions.h"


#if !defined(ESP32) && !defined(TARGET_PORTENTA_H7_M7) && !defined(ARDUINO_NANO_RP2040_CONNECT) && !defined(ARDUINO_WIO_TERMINAL)
#error This example is only avaible for Arduino Portenta, Arduino Nano RP2040 Connect, ESP32 Dev module and Wio Terminal
#endif

rcl_subscription_t subscriber;
std_msgs__msg__Float64MultiArray msg_in;

rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_timer_t timer;

#define LED_PIN 13


// Joint 1
#define E1_STEP_PIN 12
#define E1_DIR_PIN 14
#define E1_ENABLE_PIN 32

AccelStepper joint1(1,E1_STEP_PIN, E1_DIR_PIN);


MultiStepper steppers;

int joint_step[1];
int joint_status = 0;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

void error_loop(){
while(1){
digitalWrite(LED_PIN, !digitalRead(LED_PIN));
delay(200);
}
}


void subscription_callback(const void *msgin){
const std_msgs__msg__Float64MultiArray *msg = (const std_msgs__msg__Float64MultiArray *)msgin;


double velocidade1 = msg->data.data[0];
double velocidade2 = msg->data.data[1];
double velocidade3 = msg->data.data[2];
// Serial.println(velocidade1);
// Serial.println(velocidade2);
// Serial.println(velocidade3);

joint_status = 1;
joint_step[0] = radiansToDegrees(velocidade1);

if (joint_status == 1) // If command callback (arm_cb) is being called, execute stepper command
{
long positions[5]; // Array of desired stepper positions must be long
positions[0] = joint_step[0]; // negated since the real robot rotates in the opposite direction as ROS

steppers.moveTo(positions);
Serial.println(positions[0]);
steppers.runSpeedToPosition(); // Blocks until all are in position
}
digitalWrite(13, HIGH-digitalRead(13)); //toggle led
joint_status = 0;

}

void setup() {
Serial.begin(115200);
Serial.println("Setup Started!");
Serial.println("Wifi init!");
//set_microros_wifi_transports("Greatek-CFD714", "VVEEgzrdAT", "192.168.1.102", 8888);
set_microros_transports(); //comunicação serial
Serial.println("Serial connected!");
//Serial.println("Wifi connected!");

pinMode(LED_PIN, OUTPUT);
digitalWrite(LED_PIN, HIGH);

delay(2000);

joint_status = 1;

allocator = rcl_get_default_allocator();

//create init_options
RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

// create node
RCCHECK(rclc_node_init_default(&node, "micro_ros_arduino_node", "", &support));

// create subscriber
RCCHECK(rclc_subscription_init_default(
&subscriber,
&node,
ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
"joint_states_multiarray"));

// Init the memory of your array in order to provide it to the executor.
// If a message from ROS comes and it is bigger than this, it will be ignored, so ensure that capacities here are big enought.
msg_in.data.capacity = 3;
msg_in.data.size = 0;
msg_in.data.data = (double*) malloc(msg_in.data.capacity * sizeof(double));

msg_in.layout.dim.capacity = 3;
msg_in.layout.dim.size = 0;
msg_in.layout.dim.data = (std_msgs__msg__MultiArrayDimension*) malloc(msg_in.layout.dim.capacity * sizeof(std_msgs__msg__MultiArrayDimension));

for(size_t i = 0; i < msg_in.layout.dim.capacity; i++){
msg_in.layout.dim.data[i].label.capacity = 3;
msg_in.layout.dim.data[i].label.size = 0;
msg_in.layout.dim.data[i].label.data = (char*) malloc(msg_in.layout.dim.data[i].label.capacity * sizeof(char));
}


// ENSURE HERE THAT ALL THE MEMBERS ARE INIT RECURSIVELY, I HAVE JUST COPIED YOUR CODE

// create executor
RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &msg_in, &subscription_callback, ON_NEW_DATA));

// Assigning value to other members

joint1.setMaxSpeed(1500);
steppers.addStepper(joint1);

}

double radiansToDegrees(float position_radians)
{

position_radians = position_radians + 1.6;

return position_radians * 57.2958;

}

void loop() {
delay(10);
RCCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
}
