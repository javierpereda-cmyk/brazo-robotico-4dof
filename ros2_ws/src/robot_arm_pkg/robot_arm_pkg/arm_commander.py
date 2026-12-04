#!/usr/bin/env python3
"""
arm_commander.py — 4 DOF
Envía ángulos deseados al brazo robótico.

Uso interactivo:  ros2 run robot_arm_pkg arm_commander
Escribe: j1 j2 j3 j4  (en grados, 0-180)
Ejemplo: 90 45 30 90

Uso directo:
  ros2 topic pub --once /joint_command std_msgs/msg/Float32MultiArray "data: [90.0, 45.0, 30.0, 90.0]"
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
import threading

NUM_JOINTS = 4

class ArmCommander(Node):
    def __init__(self):
        super().__init__('arm_commander')
        self.pub = self.create_publisher(Float32MultiArray, '/joint_command', 10)
        self.get_logger().info('Modo interactivo. Escribe: j1 j2 j3 j4 (en grados) o "q" para salir')
        self.input_thread = threading.Thread(target=self.interactive_loop, daemon=True)
        self.input_thread.start()

    def interactive_loop(self):
        print('\n' + '='*55)
        print('ROBOT ARM COMMANDER — 4 DOF')
        print('='*55)
        print('Ingresa 4 ángulos en grados separados por espacio.')
        print('Rango válido: 0° a 180° por joint.')
        print('Ejemplo: 90 45 30 90')
        print('Escribe "q" para salir.')
        print('='*55 + '\n')

        while rclpy.ok():
            try:
                line = input('>> ').strip()
                if line.lower() == 'q':
                    rclpy.shutdown()
                    break

                parts = line.split()
                if len(parts) != NUM_JOINTS:
                    print(f'[ERROR] Se esperan {NUM_JOINTS} valores. Ejemplo: 90 45 30 90')
                    continue

                angles = [float(p) for p in parts]
                valid = all(0 <= a <= 180 for a in angles)
                if not valid:
                    print('[ERROR] Todos los ángulos deben estar entre 0° y 180°')
                    continue

                self.send_command(angles)

            except ValueError:
                print('[ERROR] Usa números. Ejemplo: 90 45 30 90')
            except EOFError:
                break

    def send_command(self, angles):
        msg = Float32MultiArray()
        msg.data = [float(a) for a in angles]
        self.pub.publish(msg)
        log = ' | '.join([f'J{i+1}={angles[i]:.1f}°' for i in range(NUM_JOINTS)])
        print(f'[OK] Enviado → {log}')

def main(args=None):
    rclpy.init(args=args)
    node = ArmCommander()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
