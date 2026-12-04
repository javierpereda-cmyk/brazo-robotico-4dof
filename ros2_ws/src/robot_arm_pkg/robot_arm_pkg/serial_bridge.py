#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
import serial
import math
import threading
import time

class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('joint_names', ['joint1', 'joint2', 'joint3', 'joint4'])

        port = self.get_parameter('serial_port').value
        baud = self.get_parameter('baud_rate').value
        self.joint_names = self.get_parameter('joint_names').value
        self.num_joints = len(self.joint_names)

        try:
            self.ser = serial.Serial(port, baud, timeout=1.0)
            self.get_logger().info(f'Puerto serial abierto: {port} @ {baud}')
        except serial.SerialException as e:
            self.get_logger().error(f'No se pudo abrir {port}: {e}')
            raise

        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.cmd_sub = self.create_subscription(Float32MultiArray, '/joint_command', self.command_callback, 10)

        self.serial_thread = threading.Thread(target=self.read_serial_loop, daemon=True)
        self.serial_thread.start()
        self.get_logger().info('serial_bridge 4-DOF listo.')

    def read_serial_loop(self):
        while rclpy.ok():
            try:
                line = self.ser.readline().decode('utf-8').strip()
                if not line:
                    continue
                parts = line.split(',')
                if len(parts) != self.num_joints:
                    continue
                angles_deg = [float(p) for p in parts]
                self.publish_joint_states(angles_deg)
            except (ValueError, UnicodeDecodeError):
                pass
            except serial.SerialException as e:
                self.get_logger().error(f'Error serial: {e}')
                time.sleep(0.5)

    def publish_joint_states(self, angles_deg):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = [math.radians(a) for a in angles_deg]
        msg.velocity = [0.0] * self.num_joints
        msg.effort = [0.0] * self.num_joints
        self.js_pub.publish(msg)

    def command_callback(self, msg: Float32MultiArray):
        if len(msg.data) < self.num_joints:
            self.get_logger().warn(f'Se esperan {self.num_joints} valores')
            return
        angles = [max(0.0, min(180.0, a)) for a in msg.data[:self.num_joints]]
        cmd_str = ','.join([f'{a:.1f}' for a in angles]) + '\n'
        self.ser.write(cmd_str.encode('utf-8'))
        log = ' '.join([f'J{i+1}={angles[i]:.1f}°' for i in range(self.num_joints)])
        self.get_logger().info(f'Enviado: {log}')

    def destroy_node(self):
        if self.ser.is_open:
            self.ser.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
