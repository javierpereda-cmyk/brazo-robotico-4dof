#!/usr/bin/env python3
"""
sim_robot.py — Simulador del brazo robótico (sin hardware)
===========================================================
Reemplaza al Arduino/ESP32 para probar pick_and_place y RViz
sin tener el robot físico.

CÓMO FUNCIONA:
  • Escucha /joint_command (mismos grados 0-180 que el Arduino)
  • Simula el movimiento de los servos con respuesta de primer orden
    (τ=0.10s ≈ velocidad real del MG995 a 5.57V)
  • Publica /joint_states en el mismo formato que el Arduino real
  • nodo_cinematica lo lee y actualiza RViz normalmente

TERMINALES (sin robot):
  T1: ros2 launch robot_arm_pkg robot_arm_microros.launch.py
  T2: ros2 run robot_arm_pkg nodo_cinematica
  T3: ros2 run robot_arm_pkg sim_robot            ← este nodo (reemplaza Arduino)
  T4: ros2 run robot_arm_pkg pick_ultimate

NOTA: NO correr micro_ros_agent cuando usas el simulador.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
import math
import numpy as np
import threading

# ── Parámetros de simulación ──────────────────────────────────────────────────
TAU_SERVO = 0.10   # constante de tiempo del servo [s] — MG995 a 5.57V ≈ 0.10s
DT        = 0.05   # paso de tiempo [s] — 20 Hz (igual que el Arduino)

# α = fracción del error que se corrige por paso
ALPHA = min(1.0, DT / TAU_SERVO)   # 0.5 a 20Hz con TAU=0.10s

JOINT_NAMES  = ['joint1', 'joint2', 'joint3', 'joint4']
HOME_SERVO   = [90., 90., 90., 90.]


class SimRobot(Node):
    """
    Simula el hardware del brazo robótico.
    Entrada:  /joint_command  (Float32MultiArray, grados servo 0-180, con 5° opcional para pinza)
    Salida:   /joint_states   (sensor_msgs/JointState, radianes — mismo formato Arduino)
    """

    def __init__(self):
        super().__init__('sim_robot')

        self.servo_current = np.array(HOME_SERVO, dtype=float)
        self.servo_target  = np.array(HOME_SERVO, dtype=float)
        self._lock = threading.Lock()

        # Pub / Sub
        self.js_pub  = self.create_publisher(
            JointState, '/joint_states', 10)
        self.cmd_sub = self.create_subscription(
            Float32MultiArray, '/joint_command', self._cb_cmd, 10)

        self.create_timer(DT, self._step)

        self.get_logger().info('━' * 56)
        self.get_logger().info('  SIM ROBOT — Simulador brazo 4 GDL (sin hardware)')
        self.get_logger().info(f'  τ={TAU_SERVO}s  α={ALPHA:.2f}  {int(1/DT)} Hz')
        self.get_logger().info('  Publica /joint_states como si fuera el Arduino')
        self.get_logger().info('━' * 56)

    # ── Callback: nuevo comando de ángulos ────────────────────────────────────
    def _cb_cmd(self, msg: Float32MultiArray):
        with self._lock:
            for i in range(min(len(msg.data), 4)):
                self.servo_target[i] = max(0., min(180., float(msg.data[i])))
        # El 5° elemento (pinza) no afecta joint_states → ignorar

    # ── Timer: actualizar simulación y publicar ───────────────────────────────
    def _step(self):
        with self._lock:
            # Respuesta de primer orden: acercarse al target en cada paso
            self.servo_current += ALPHA * (self.servo_target - self.servo_current)

            # Formato de salida = mismo que el Arduino:
            # position[i] = radians(grados_servo)
            positions = [math.radians(float(s)) for s in self.servo_current]

        msg = JointState()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.name            = JOINT_NAMES
        msg.position        = positions
        msg.velocity        = [0.0] * 4
        msg.effort          = [0.0] * 4
        self.js_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
