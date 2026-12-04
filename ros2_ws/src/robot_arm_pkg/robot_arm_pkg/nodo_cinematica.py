#!/usr/bin/env python3
"""
nodo_cinematica.py — ARQUITECTURA CORREGIDA
=============================================
FLUJO CORRECTO:
  Arduino → /joint_states (raw: grados-servo en radianes)
       ↓
  Este nodo → aplica offsets → /joint_states_display
       ↓
  robot_state_publisher → RViz  ← AHORA SÍ ve los offsets

  (El launch file debe remapear robot_state_publisher a /joint_states_display)

OFFSETS: relación física → matemática
  Servo 0°   → brazo a -45° del suelo
  Servo 180° → brazo a +135° del suelo
  Brazo vertical (q2=0 en URDF) = 90° del suelo → servo ≈ 135°
  servo_a_q(135, 1) = (135-90) - OFFSET = 0 → OFFSET_DEG[1] = 45°

TÓPICOS:
  SUB  /joint_states          sensor_msgs/JointState       — raw del Arduino
  PUB  /joint_states_display  sensor_msgs/JointState       — con offsets → robot_state_publisher
  SUB  /target_xyz            geometry_msgs/Point           — objetivo XYZ
  SUB  /goal_angles_q         std_msgs/Float32MultiArray    — objetivo en q (radianes)
  PUB  /joint_command         std_msgs/Float32MultiArray    — grados al ESP32
  PUB  /controller_status     std_msgs/String               — estado
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, String
from geometry_msgs.msg import Point
import math
import numpy as np

# ═══════════════════════════════════════════════════════════════════
#  OFFSETS — ÚNICO LUGAR PARA CALIBRAR
# ═══════════════════════════════════════════════════════════════════
# OFFSET_DEG[i]: cuántos grados extra tiene el servo respecto al cero del URDF.
# Fórmula: q_cinematica = (servo_deg - 90) - OFFSET_DEG[i]
#
# Calibración joint2:
#   Rango físico: -45° a +135° del suelo (servo 0° a 180°)
#   URDF q2=0 = brazo vertical (90° del suelo) → ocurre cuando servo=135°
#   → OFFSET_DEG[1] = (135-90) = 45°
#
# Para calibrar los demás: pon el brazo en postura "recta hacia arriba",
# lee el ángulo del servo en esa posición, OFFSET_DEG[i] = servo_en_vertical - 90
OFFSET_DEG = [0.0, 45.0, -90.0, 0.0]
#              j1     j2    j3    j4
# ^ Ajusta j4 según donde quede horizontal la muñeca

# ═══════════════════════════════════════════════════════════════════
#  GEOMETRÍA (medida físicamente)
# ═══════════════════════════════════════════════════════════════════
D0 = 0.07    # base → joint2
L1 = 0.125   # joint2 → joint3
L2 = 0.125   # joint3 → joint4
L3 = 0.04    # joint4 → TCP

# ═══════════════════════════════════════════════════════════════════
#  LÍMITES DE SEGURIDAD (en grados de servo, no de cinemática)
# ═══════════════════════════════════════════════════════════════════
SERVO_LIMITS = [
    (0.0,   180.0),   # joint1
    (15.0,  180.0),   # joint2 — no bajar de 15° (choca con base)
    (0.0,   180.0),   # joint3
    (0.0,   180.0),   # joint4
]

# ═══════════════════════════════════════════════════════════════════
#  PARÁMETROS DE CONTROL
# ═══════════════════════════════════════════════════════════════════
KP            = [0.55, 0.30, 0.50, 0.45]
CONTROL_HZ    = 20.0
THRESHOLD_DEG = [2.0,  4.0,  2.0,  3.0]
MAX_STEP_DEG  = [8.0,  5.0,  8.0,  8.0]
HOME_SERVO    = [90.0, 90.0, 90.0, 90.0]


# ═══════════════════════════════════════════════════════════════════
#  CONVERSIONES servo ↔ cinemática
# ═══════════════════════════════════════════════════════════════════
def servo_a_q(servo_deg: float, idx: int) -> float:
    """Grados de servo (0-180) → q de cinemática (radianes, URDF)."""
    q_deg = (servo_deg - 90.0) - OFFSET_DEG[idx]
    return math.radians(q_deg)


def q_a_servo(q_rad: float, idx: int) -> float:
    """q de cinemática (radianes) → grados de servo (0-180), con límites."""
    q_deg = math.degrees(q_rad)
    servo_deg = 90.0 + q_deg + OFFSET_DEG[idx]
    lo, hi = SERVO_LIMITS[idx]
    return max(lo, min(hi, servo_deg))


# ═══════════════════════════════════════════════════════════════════
#  CINEMÁTICA DIRECTA + INVERSA
# ═══════════════════════════════════════════════════════════════════
def fk(q):
    q1, q2, q3, q4 = q
    r = (L1 * math.sin(q2) +
         L2 * math.sin(q2 + q3) +
         L3 * math.sin(q2 + q3 + q4))
    z = (D0 +
         L1 * math.cos(q2) +
         L2 * math.cos(q2 + q3) +
         L3 * math.cos(q2 + q3 + q4))
    return np.array([r * math.cos(q1), r * math.sin(q1), z])


def jacobian_numerical(q, delta=1e-6):
    f0 = fk(q)
    J = np.zeros((3, 4))
    for j in range(4):
        dq = np.array(q, dtype=float)
        dq[j] += delta
        J[:, j] = (fk(dq) - f0) / delta
    return J


def dls_pseudoinverse(J, lam=1e-3):
    JJT = J @ J.T
    return J.T @ np.linalg.inv(JJT + lam**2 * np.eye(3))


def ik_newton(P_d, q_seed, eps=1e-4, dq_max=0.1, k_max=500):
    q = np.array(q_seed, dtype=float)
    for k in range(k_max):
        e = P_d - fk(q)
        err = np.linalg.norm(e)
        if err < eps:
            return q, k + 1, err, True
        J = jacobian_numerical(q)
        dq = dls_pseudoinverse(J) @ e
        n = np.linalg.norm(dq)
        if n > dq_max:
            dq = dq * (dq_max / n)
        q = q + dq
    return q, k_max, np.linalg.norm(P_d - fk(q)), False


# ═══════════════════════════════════════════════════════════════════
#  NODO ROS2
# ═══════════════════════════════════════════════════════════════════
class NodoCinematica(Node):

    def __init__(self):
        super().__init__('nodo_cinematica')

        self.current_servo = list(HOME_SERVO)
        self.goal_servo    = list(HOME_SERVO)
        self.cmd_servo     = list(HOME_SERVO)
        self.js_ok   = False
        self.goal_ok = False
        self._log_tick = 0

        # Publishers
        self.cmd_pub        = self.create_publisher(Float32MultiArray, '/joint_command', 10)
        self.status_pub     = self.create_publisher(String, '/controller_status', 10)
        # ── NUEVO: publica estados corregidos para robot_state_publisher / RViz ──
        self.display_js_pub = self.create_publisher(JointState, '/joint_states_display', 10)

        # Subscribers
        self.create_subscription(JointState,       '/joint_states',   self.cb_js,     10)
        self.create_subscription(Point,            '/target_xyz',     self.cb_xyz,    10)
        self.create_subscription(Float32MultiArray,'/goal_angles_q',  self.cb_goal_q, 10)

        self.create_timer(1.0 / CONTROL_HZ, self.control_loop)

        self.get_logger().info('━' * 60)
        self.get_logger().info('  Nodo Cinemática — Offsets y control centralizados')
        self.get_logger().info('━' * 60)
        self.get_logger().info(f'  OFFSET_DEG: {OFFSET_DEG}')
        self.get_logger().info(f'  Geometría: D0={D0} L1={L1} L2={L2} L3={L3} m')
        self.get_logger().info('  RViz recibe: /joint_states_display (con offsets)')
        self.get_logger().info('  Modo ángulos directos (radianes):')
        self.get_logger().info('    ros2 topic pub --once /goal_angles_q std_msgs/msg/Float32MultiArray \\')
        self.get_logger().info('      "data: [0.0, 0.3, -0.2, 0.0]"')
        self.get_logger().info('━' * 60)

    def cb_js(self, msg: JointState):
        """
        Raw de Arduino: position[i] = radians(grados_servo).
        1) Guarda en current_servo (grados).
        2) Convierte a q cinemático y publica /joint_states_display → RViz.
        """
        if len(msg.position) < 4:
            return
        if not self.js_ok:
            self.get_logger().info('✅ /joint_states activo')
            self.js_ok = True

        for i in range(4):
            self.current_servo[i] = math.degrees(msg.position[i])

        # ── Publicar estados corregidos para RViz ──────────────────────────
        display_msg = JointState()
        display_msg.header = msg.header          # mantiene timestamp original
        display_msg.name   = list(msg.name)
        display_msg.position = [
            servo_a_q(self.current_servo[i], i) for i in range(4)
        ]
        display_msg.velocity = [0.0] * 4
        display_msg.effort   = [0.0] * 4
        self.display_js_pub.publish(display_msg)

    def cb_xyz(self, msg: Point):
        P_d = np.array([msg.x, msg.y, msg.z])
        q_seed = [servo_a_q(s, i) for i, s in enumerate(self.current_servo)]
        q_sol, iters, err, ok = ik_newton(P_d, q_seed)
        if ok:
            self.get_logger().info(f'✅ IK convergió en {iters} iter | err={err:.2e} m')
        else:
            self.get_logger().warn(f'⚠️  IK no convergió ({iters} iter) | err={err:.4f} m')
        self.goal_servo = [q_a_servo(q_sol[i], i) for i in range(4)]
        self.get_logger().info(
            f'   Servo → J1:{self.goal_servo[0]:.1f}° J2:{self.goal_servo[1]:.1f}° '
            f'J3:{self.goal_servo[2]:.1f}° J4:{self.goal_servo[3]:.1f}°')
        self.goal_ok = True

    def cb_goal_q(self, msg: Float32MultiArray):
        if len(msg.data) < 4:
            self.get_logger().warn('goal_angles_q necesita 4 valores')
            return
        self.goal_servo = [q_a_servo(msg.data[i], i) for i in range(4)]
        self.get_logger().info(
            f'🎯 q objetivo (rad) → {[round(v,3) for v in msg.data[:4]]}')
        self.get_logger().info(
            f'   Servo → {[round(v,1) for v in self.goal_servo]}')
        self.goal_ok = True

    def control_loop(self):
        if not self.js_ok or not self.goal_ok:
            return

        errors, new_cmd = [0.]*4, [0.]*4
        all_done, changed = True, False

        for i in range(4):
            err = self.goal_servo[i] - self.current_servo[i]
            errors[i] = err
            if abs(err) > THRESHOLD_DEG[i]:
                all_done = False
                delta = max(-MAX_STEP_DEG[i], min(MAX_STEP_DEG[i], KP[i]*err))
                new_cmd[i] = self.cmd_servo[i] + delta
                lo, hi = SERVO_LIMITS[i]
                new_cmd[i] = max(lo, min(hi, new_cmd[i]))
            else:
                new_cmd[i] = self.goal_servo[i]
            if abs(new_cmd[i] - self.cmd_servo[i]) > 1.0:
                changed = True

        if changed:
            m = Float32MultiArray()
            m.data = [float(c) for c in new_cmd]
            self.cmd_pub.publish(m)
            self.cmd_servo = new_cmd

        # ── Si llegó a la meta, DESACTIVAR control para no pelear con pick_and_place
        if all_done:
            self.goal_ok = False   # ← deja de publicar hasta recibir nuevo goal
            self.get_logger().info('  🔒 Meta alcanzada — control desactivado')

        s = ('REACHED' if all_done else 'MOVING ') + \
            f' | err [{errors[0]:+.1f},{errors[1]:+.1f},{errors[2]:+.1f},{errors[3]:+.1f}]°'
        st = String(); st.data = s
        self.status_pub.publish(st)

        self._log_tick += 1
        if self._log_tick >= int(CONTROL_HZ * 2):
            self._log_tick = 0
            self.get_logger().info('  ' + s)


def main(args=None):
    rclpy.init(args=args)
    node = NodoCinematica()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
