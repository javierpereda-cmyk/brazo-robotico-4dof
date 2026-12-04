/*
 * robot_arm_microros_gripper.ino
 * ───────────────────────────────
 * Versión simple + PINZA (5to servo)
 *
 * CAMBIOS respecto a robot_arm_microros_simple.ino:
 *   - 5to servo en pin 19 para la pinza (open/close)
 *   - subscription_callback: si llegan 5 valores, el 5to controla la pinza
 *   - El 5to servo NO tiene pot de feedback (no lo necesita para open/close)
 *   - rclc_executor_init: sigue con 2 entidades (timer + 1 suscriptor)
 *
 * /joint_command recibe Float32MultiArray con:
 *   data[0..3] = ángulos servo en grados (0-180) — joints 1-4
 *   data[4]    = ángulo pinza en grados (0-180)   — OPCIONAL
 *                 0   = abierta al máximo
 *                 180 = cerrada al máximo
 *                 Ajusta GRIPPER_OPEN / GRIPPER_CLOSE según tu servo
 *
 * CALIBRA tu pinza: conecta solo el servo de pinza y prueba con Serial:
 *   servos[4].write(30);   → ¿abre completamente?
 *   servos[4].write(150);  → ¿cierra bien?
 */

#include <micro_ros_arduino.h>
#include <ESP32Servo.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/float32_multi_array.h>

// ── Joints 1-4 (sin cambios respecto a tu versión simple) ─────────────────────
#define NUM_JOINTS 4

// Fuera de todas las funciones (global):
static int last_cmd[5] = {90, 90, 90, 90, 80};  // 80 = tu GRIPPER_OPEN

const int SERVO_PINS[NUM_JOINTS] = {27, 26, 25, 18};
const int POT_PINS[NUM_JOINTS]   = {32, 35, 34,  4};

const float CAL_M[NUM_JOINTS] = { 312.20f, 339.02f, 355.30f, 512.97f};
const float CAL_B[NUM_JOINTS] = { -11.25f, -20.44f,  -5.64f, -41.86f};

// ── Servo de pinza ─────────────────────────────────────────────────────────────
// ⚠️  Ajusta GRIPPER_PIN al pin real disponible en tu board.
//     Pines seguros en ESP32 DevKit: 19, 21, 22, 23
//     Evita 0, 1, 3 (UART), 34-39 (solo entrada).
#define GRIPPER_PIN   19
#define GRIPPER_OPEN  80    // grados → pinza abierta  (ajusta con tu servo)
#define GRIPPER_CLOSE 0   // grados → pinza cerrada  (ajusta con tu servo)

// ── micro-ROS ─────────────────────────────────────────────────────────────────
rcl_publisher_t   publisher;
rcl_subscription_t subscriber;
sensor_msgs__msg__JointState      joint_state_msg;
std_msgs__msg__Float32MultiArray  command_msg;
rclc_executor_t executor;
rclc_support_t  support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

Servo servos[NUM_JOINTS];
Servo gripper_servo;

static char names[NUM_JOINTS][8] = {"joint1","joint2","joint3","joint4"};
static rosidl_runtime_c__String joint_name_array[NUM_JOINTS];
static double pos_data[NUM_JOINTS];
static double vel_data[NUM_JOINTS] = {0,0,0,0};
static double eff_data[NUM_JOINTS] = {0,0,0,0};
// cmd_data tiene 5 slots: 4 joints + 1 gripper
static float  cmd_data[5] = {90,90,90,90, (float)GRIPPER_OPEN};

#define RCCHECK(fn)     { rcl_ret_t rc=(fn); if(rc!=RCL_RET_OK) error_loop(); }
#define RCSOFTCHECK(fn) { rcl_ret_t rc=(fn); (void)rc; }

void error_loop() {
  while(1) { digitalWrite(2, !digitalRead(2)); delay(100); }
}

// ── Timer: leer pots y publicar /joint_states ──────────────────────────────────
void timer_callback(rcl_timer_t * t, int64_t last_call_time) {
  (void)last_call_time;
  if (t == NULL) return;

  for (int i = 0; i < NUM_JOINTS; i++) {
    int adc  = analogRead(POT_PINS[i]);
    float x  = adc / 4095.0f;
    float deg = CAL_M[i] * x + CAL_B[i];
    deg = constrain(deg, 0.0f, 180.0f);
    pos_data[i] = (double)(deg * M_PI / 180.0f);
  }

  int64_t time_ns = rmw_uros_epoch_nanos();
  joint_state_msg.header.stamp.sec     = (int32_t)(time_ns / 1000000000LL);
  joint_state_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);
  RCSOFTCHECK(rcl_publish(&publisher, &joint_state_msg, NULL));
}

// ── Subscription: recibir /joint_command ────────────────────────────────────────
void subscription_callback(const void * msgin) {
  const std_msgs__msg__Float32MultiArray * msg =
    (const std_msgs__msg__Float32MultiArray *)msgin;

  // Joints 1-4 (siempre)
  int count = (int)msg->data.size;
  for (int i = 0; i < NUM_JOINTS && i < count; i++) {
    int deg = (int)constrain(msg->data.data[i], 0.0f, 180.0f);
    servos[i].write(deg);
  }

  // Joint 5: pinza (solo si se envía el 5to valor)
  if (count >= 5) {
    int gdeg = (int)constrain(msg->data.data[4], 0.0f, 180.0f);
    // ← Solo mover si el cambio es mayor a 3°
    if (abs(gdeg - last_cmd[4]) > 3) {
        gripper_servo.write(gdeg);
        last_cmd[4] = gdeg;
    }
}
}

void setup() {
  pinMode(2, OUTPUT);
  digitalWrite(2, HIGH);
  analogReadResolution(12);

  // Joints 1-4 (sin cambios)
  servos[0].attach(SERVO_PINS[0], 500, 2500);
  servos[1].attach(SERVO_PINS[1], 500, 2500);
  servos[2].attach(SERVO_PINS[2], 500, 2200);
  servos[3].attach(SERVO_PINS[3], 500, 2200);

  // Pinza — rango 500-2500µs es genérico; ajusta si no cubre rango completo
  gripper_servo.attach(GRIPPER_PIN, 500, 2500);

  for (int i = 0; i < NUM_JOINTS; i++) servos[i].write(90);
  gripper_servo.write(GRIPPER_OPEN);   // arranca abierta
  delay(800);

  set_microros_transports();
  delay(2000);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "robot_arm_node", "", &support));

  RCCHECK(rclc_publisher_init_default(
    &publisher, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "/joint_states"));

  RCCHECK(rclc_subscription_init_default(
    &subscriber, &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "/joint_command"));

  // joint_states setup (solo 4 joints de feedback)
  for (int i = 0; i < NUM_JOINTS; i++) {
    joint_name_array[i].data     = names[i];
    joint_name_array[i].size     = strlen(names[i]);
    joint_name_array[i].capacity = strlen(names[i]) + 1;
  }
  joint_state_msg.name.data     = joint_name_array;
  joint_state_msg.name.size     = NUM_JOINTS;
  joint_state_msg.name.capacity = NUM_JOINTS;
  joint_state_msg.position.data     = pos_data;
  joint_state_msg.position.size     = joint_state_msg.position.capacity = NUM_JOINTS;
  joint_state_msg.velocity.data     = vel_data;
  joint_state_msg.velocity.size     = joint_state_msg.velocity.capacity = NUM_JOINTS;
  joint_state_msg.effort.data       = eff_data;
  joint_state_msg.effort.size       = joint_state_msg.effort.capacity   = NUM_JOINTS;
  joint_state_msg.header.frame_id.data     = (char*)"base_link";
  joint_state_msg.header.frame_id.size     = strlen("base_link");
  joint_state_msg.header.frame_id.capacity = strlen("base_link") + 1;

  // command_msg con capacidad para 5 (4 joints + gripper)
  command_msg.data.data     = cmd_data;
  command_msg.data.size     = 5;
  command_msg.data.capacity = 5;

  rmw_uros_sync_session(1000);

  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50), timer_callback));
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &subscriber, &command_msg, &subscription_callback, ON_NEW_DATA));

  digitalWrite(2, LOW);
}

void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
  vTaskDelay(1);
}