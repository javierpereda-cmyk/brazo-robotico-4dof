#!/usr/bin/env python3
"""
enfoque1_newton.py — Cinemática Inversa Newton-Raphson
=======================================================
CORRECCIONES vs versión anterior:
  [1] Validación de espacio de trabajo antes de resolver IK
  [2] No envía comando si IK no convergió y error > 3cm
  [3] Comando "gripper abierta/cerrada" para el 5to servo
  [4] Consistencia: q=0 ↔ servo=90° (sin OFFSET_DEG aquí;
      el OFFSET solo vive en nodo_cinematica para el display RViz)

CONVENCIÓN de esta FK:
  servo=90° → q=0  (referencia, NO modificar para consistencia con FK)
  q=[0,0,0,0] → brazo horizontal apuntando en -X, z=D0

TERMINALES:
  T1: micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
  T2: ros2 launch robot_arm_pkg robot_arm_microros.launch.py
  T3: ros2 run robot_arm_pkg nodo_cinematica  (solo para RViz, no mandarle goals)
  T4: ros2 run robot_arm_pkg enfoque1_newton  ← este nodo

COMANDOS:
  x y z     → IK a esa posición [m]
  fk        → FK actual
  home      → 90 90 90 90
  open      → abrir pinza
  close     → cerrar pinza
  q         → salir
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
import math
import numpy as np
import threading

# ── Geometría (del URDF) ───────────────────────────────────────────────────────
D0 = 0.106
L1 = 0.116
L2 = 0.122
L3 = 0.100
R_MAX = L1 + L2 + L3 - 0.01    # margen de 1cm
R_MIN = 0.04                     # evitar singularidad central

# ── Límites articulares (rad, convención q=0 ↔ servo=90°) ────────────────────
Q_MIN    = [ -math.pi/2,        -math.pi/2, -math.pi/2, -math.pi/2]
Q_MAX    = [ math.pi/2,   math.pi/2,  math.pi/2,  math.pi/2]
SERVO_LIM = [(0., 180.)] * 4

# ── Parámetros IK ─────────────────────────────────────────────────────────────
LAM    = 1e-2
EPS    = 1e-3    # 1mm — más exigente que antes para mayor precisión
DQ_MAX = 0.12    # rad/iter
K_MAX  = 600
DELTA  = 1e-6

# ── Pinza ─────────────────────────────────────────────────────────────────────
GRIPPER_OPEN  = 30.0    # grados — ajusta según tu servo
GRIPPER_CLOSE = 150.0


def fk(q):
    q1, q2, q3, q4 = q
    phi23  = q2 - q3
    phi234 = q2 - q3 + q4
    horiz  = L1*math.cos(q2) + L2*math.cos(phi23) + L3*math.cos(phi234)
    return np.array([
        -math.cos(q1) * horiz,
        -math.sin(q1) * horiz,
         D0 + L1*math.sin(q2) + L2*math.sin(phi23) + L3*math.sin(phi234)
    ])


def jacobian(q):
    f0 = fk(q)
    J  = np.zeros((3, 4))
    for j in range(4):
        dq = np.array(q, dtype=float); dq[j] += DELTA
        J[:, j] = (fk(dq) - f0) / DELTA
    return J


def dls(J):
    return J.T @ np.linalg.inv(J @ J.T + LAM**2 * np.eye(3))


def ik(target, seed):
    q = np.array(seed, dtype=float)
    for k in range(K_MAX):
        e = target - fk(q)
        if np.linalg.norm(e) < EPS:
            return q, k+1, np.linalg.norm(e), True
        dq = dls(jacobian(q)) @ e
        n = np.linalg.norm(dq)
        if n > DQ_MAX: dq *= DQ_MAX / n
        q = np.clip(q + dq, Q_MIN, Q_MAX)
    return q, K_MAX, np.linalg.norm(target - fk(q)), False


def check_ws(t):
    r  = math.sqrt(t[0]**2 + t[1]**2)
    dz = t[2] - D0
    d  = math.sqrt(r**2 + dz**2)
    if d > R_MAX: return False, f'fuera de alcance (d={d:.3f}m > {R_MAX:.3f}m)'
    if d < R_MIN: return False, f'singularidad central (d={d:.3f}m)'
    if t[2] < D0 - 0.05: return False, f'bajo la base (z={t[2]:.3f}m)'
    return True, ''


def q_to_servo(q_rad, idx):
    return float(np.clip(math.degrees(q_rad) + 90.0, *SERVO_LIM[idx]))


def servo_to_q(deg, _idx=None):
    return math.radians(deg - 90.0)


class Enfoque1Newton(Node):

    def __init__(self):
        super().__init__('enfoque1_newton')
        self.q_actual    = [0.0]*4
        self.js_ok       = False
        self.gripper_deg = GRIPPER_OPEN

        self.cmd_pub = self.create_publisher(Float32MultiArray, '/joint_command', 10)
        self.create_subscription(JointState, '/joint_states', self._cb_js, 10)

        self._print_banner()
        threading.Thread(target=self._terminal_loop, daemon=True).start()

    def _cb_js(self, msg):
        if len(msg.position) < 4: return
        for i in range(4):
            self.q_actual[i] = servo_to_q(math.degrees(msg.position[i]))
        if not self.js_ok:
            self.js_ok = True
            p = fk(self.q_actual)
            self.get_logger().info(
                f'✅ /joint_states | FK: x={p[0]:.3f} y={p[1]:.3f} z={p[2]:.3f} m')

    def _terminal_loop(self):
        while rclpy.ok():
            try: line = input('\n>> ').strip()
            except EOFError: break
            if not line: continue

            cmd = line.lower().split()[0] if line.split() else ''

            if cmd == 'q':
                rclpy.shutdown(); break

            if cmd == 'home':
                self._send([90., 90., 90., 90.])
                print('  ✅ Home')
                continue

            if cmd == 'fk':
                p = fk(self.q_actual)
                s = [q_to_servo(self.q_actual[i], i) for i in range(4)]
                print(f'  FK: x={p[0]:.4f}  y={p[1]:.4f}  z={p[2]:.4f}  m')
                print(f'  Servos: J1={s[0]:.1f} J2={s[1]:.1f} J3={s[2]:.1f} J4={s[3]:.1f}')
                continue

            if cmd == 'open':
                self.gripper_deg = GRIPPER_OPEN
                self._send_with_gripper([q_to_servo(self.q_actual[i], i) for i in range(4)])
                print(f'  🤏 Pinza abierta ({GRIPPER_OPEN}°)')
                continue

            if cmd == 'close':
                self.gripper_deg = GRIPPER_CLOSE
                self._send_with_gripper([q_to_servo(self.q_actual[i], i) for i in range(4)])
                print(f'  🤏 Pinza cerrada ({GRIPPER_CLOSE}°)')
                continue

            parts = line.split()
            if len(parts) != 3:
                print('  Uso: x y z  (metros) | home | fk | open | close | q')
                continue

            try:    target = np.array([float(p) for p in parts])
            except: print('  [ERROR] valores numéricos'); continue

            self._solve(target)

    def _solve(self, target):
        ok, msg = check_ws(target)
        if not ok:
            print(f'  ❌ Workspace: {msg}')
            print(f'     R_MAX={R_MAX:.3f}m  D0={D0}m')
            return

        seed = list(self.q_actual) if self.js_ok else [0.]*4
        print(f'  Target: {target}  |  Resolviendo IK...')

        q_sol, iters, err, ok = ik(target, seed)

        print(f'  {"✅" if ok else "⚠️ "} {iters} iters | err={err*1000:.1f}mm')

        # [2] No enviar si convergencia mala
        if not ok and err > 0.03:
            print(f'  ❌ IK no convergió (err={err*1000:.0f}mm > 30mm) — no enviando')
            print(f'     ¿El punto está fuera del workspace real?')
            return

        servos = [q_to_servo(q_sol[i], i) for i in range(4)]
        p_check = fk(q_sol)
        print(f'  FK check: x={p_check[0]:.4f} y={p_check[1]:.4f} z={p_check[2]:.4f} m')
        print(f'  Servos: J1={servos[0]:.1f}° J2={servos[1]:.1f}° J3={servos[2]:.1f}° J4={servos[3]:.1f}°')
        self._send_with_gripper(servos)
        print('  ✅ Comando enviado')

    def _send(self, servos):
        m = Float32MultiArray()
        m.data = [float(s) for s in servos]
        self.cmd_pub.publish(m)

    def _send_with_gripper(self, servos):
        m = Float32MultiArray()
        m.data = [float(s) for s in servos] + [float(self.gripper_deg)]
        self.cmd_pub.publish(m)

    def _print_banner(self):
        self.get_logger().info('━'*55)
        self.get_logger().info('  ENFOQUE 1 — Newton-Raphson IK')
        self.get_logger().info(f'  R_MAX={R_MAX:.3f}m  EPS={EPS*1000:.0f}mm')
        self.get_logger().info('  Comandos: x y z | fk | home | open | close | q')
        self.get_logger().info('  Ejemplo: -0.20 0.0 0.25')
        self.get_logger().info('━'*55)


def main(args=None):
    rclpy.init(args=args)
    node = Enfoque1Newton()
    try:    rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()
