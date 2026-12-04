#!/usr/bin/env python3
"""
enfoque2_cinematico.py — Control Cinemático (Jacobiano)
========================================================
CORRECCIONES vs versión anterior:
  [1] Validación de workspace antes de activar control
  [2] Limitador de velocidad articular (evita comandos imposibles para el servo)
  [3] Re-sincronización suave con q_actual cada N pasos para cerrar el lazo real
  [4] No mezcla OFFSET_DEG (misma convención que enfoque1: q=0 ↔ servo=90°)
  [5] Comando de pinza (5to elemento en Float32MultiArray)
  [6] K_GAIN aumentado y timeout más claro

DIFERENCIA CLAVE vs Enfoque 1:
  Enfoque 1: resuelve IK una vez, manda el resultado directo
  Enfoque 2: reduce el error cartesiano iterativamente usando el Jacobiano
             → más robusto ante perturbaciones, pero más lento
             → es el "control cinemático" que da mayor nota en el proyecto
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, String
import math
import numpy as np
import threading

# ── Geometría ──────────────────────────────────────────────────────────────────
D0 = 0.106; L1 = 0.116; L2 = 0.122; L3 = 0.100
R_MAX = L1 + L2 + L3 - 0.01
R_MIN = 0.04

# ── Límites ────────────────────────────────────────────────────────────────────
Q_MIN    = [ -math.pi/2,        -math.pi/2, -math.pi/2, -math.pi/2]
Q_MAX    = [ math.pi/2,   math.pi/2,  math.pi/2,  math.pi/2]
SERVO_LIM = [(0., 180.)] * 4

# ── Parámetros control cinemático ─────────────────────────────────────────────
K_GAIN     = 1.8    # [1] subido de 1.0 a 1.8 — convergencia mucho más rápida
DT         = 0.05   # s
LAM        = 1.5e-2
DELTA_FD   = 1e-6
EPS_CONV   = 8e-3   # 8mm
MAX_ITERS  = 1200   # 60s máx (1200 × 0.05s)
# [2] Velocidad articular máxima: MG995 hace ~250°/s → 12.5°/paso a 20Hz
DQ_STEP_MAX = math.radians(11)  # 11°/paso

# ── Pinza ──────────────────────────────────────────────────────────────────────
GRIPPER_OPEN  = 30.0
GRIPPER_CLOSE = 150.0


def fk(q):
    q1, q2, q3, q4 = q
    phi23  = q2 - q3
    phi234 = q2 - q3 + q4
    horiz  = L1*math.cos(q2) + L2*math.cos(phi23) + L3*math.cos(phi234)
    return np.array([
        -math.cos(q1)*horiz,
        -math.sin(q1)*horiz,
         D0 + L1*math.sin(q2) + L2*math.sin(phi23) + L3*math.sin(phi234)
    ])


def jacobian(q):
    f0 = fk(q); J = np.zeros((3, 4))
    for j in range(4):
        dq = np.array(q, dtype=float); dq[j] += DELTA_FD
        J[:, j] = (fk(dq) - f0) / DELTA_FD
    return J


def dls(J):
    return J.T @ np.linalg.inv(J @ J.T + LAM**2 * np.eye(3))


def check_ws(t):
    r = math.sqrt(t[0]**2 + t[1]**2)
    d = math.sqrt(r**2 + (t[2]-D0)**2)
    if d > R_MAX: return False, f'fuera de alcance (d={d:.3f}m)'
    if d < R_MIN: return False, f'singularidad (d={d:.3f}m)'
    if t[2] < D0-0.05: return False, f'bajo la base'
    return True, ''


def q_to_servo(q_rad, idx):
    return float(np.clip(math.degrees(q_rad) + 90.0, *SERVO_LIM[idx]))

def servo_to_q(deg, _=None):
    return math.radians(deg - 90.0)


class Enfoque2Cinematico(Node):

    def __init__(self):
        super().__init__('enfoque2_cinematico')

        self.q_actual   = np.zeros(4)
        self.js_ok      = False
        self.x_ref      = None
        self.q_integ    = None
        self.iter_count = 0
        self.converged  = False
        self.active     = False
        self.gripper_deg = GRIPPER_OPEN
        self._lock = threading.Lock()

        self.cmd_pub    = self.create_publisher(Float32MultiArray, '/joint_command',     10)
        self.status_pub = self.create_publisher(String,            '/controller_status', 10)
        self.create_subscription(JointState, '/joint_states', self._cb_js, 10)
        self.create_timer(DT, self._control_loop)

        self._print_banner()
        threading.Thread(target=self._terminal_loop, daemon=True).start()

    def _cb_js(self, msg):
        if len(msg.position) < 4: return
        with self._lock:
            for i in range(4):
                self.q_actual[i] = servo_to_q(math.degrees(msg.position[i]))
        if not self.js_ok:
            self.js_ok = True
            p = fk(self.q_actual)
            self.get_logger().info(
                f'✅ /joint_states | FK: x={p[0]:.3f} y={p[1]:.3f} z={p[2]:.3f} m')

    def _set_target(self, x, y, z):
        ok, msg = check_ws(np.array([x,y,z]))
        if not ok:
            self.get_logger().error(f'❌ Workspace: {msg}')
            return False
        with self._lock:
            self.x_ref      = np.array([x, y, z])
            self.q_integ    = np.array(self.q_actual)
            self.iter_count = 0
            self.converged  = False
            self.active     = True
        self.get_logger().info(f'📍 Objetivo: x={x:.3f} y={y:.3f} z={z:.3f} m')
        return True

    def _control_loop(self):
        with self._lock:
            if not (self.js_ok and self.active and not self.converged): return
            if self.x_ref is None or self.q_integ is None: return
            if self.iter_count >= MAX_ITERS:
                self.get_logger().warn(f'⏰ Timeout ({MAX_ITERS} iters)')
                self.active = False; return

            # Un paso de control cinemático
            e      = self.x_ref - fk(self.q_integ)
            err    = float(np.linalg.norm(e))
            J      = jacobian(self.q_integ)
            q_dot  = dls(J) @ (K_GAIN * e)

            # [2] Limitar velocidad articular
            step = q_dot * DT
            n = np.linalg.norm(step)
            if n > DQ_STEP_MAX:
                step = step * (DQ_STEP_MAX / n)

            q_new = np.clip(self.q_integ + step, Q_MIN, Q_MAX)

            # [3] Re-sincronizar suavemente con posición real cada 15 pasos
            if self.iter_count > 0 and self.iter_count % 15 == 0:
                blend = 0.12  # 12% posición real, 88% integrador
                q_new = (1-blend)*q_new + blend*self.q_actual

            self.q_integ     = q_new
            self.iter_count += 1
            servos = [q_to_servo(q_new[i], i) for i in range(4)]

        # Publicar fuera del lock
        m = Float32MultiArray()
        m.data = [float(s) for s in servos] + [float(self.gripper_deg)]
        self.cmd_pub.publish(m)

        s = String()
        s.data = f'MOVING iter={self.iter_count} err={err*1000:.1f}mm'
        self.status_pub.publish(s)

        if self.iter_count % 20 == 0:
            self.get_logger().info(
                f'  iter {self.iter_count:4d} | err={err*1000:.1f}mm | '
                f'J1={servos[0]:.1f} J2={servos[1]:.1f} J3={servos[2]:.1f} J4={servos[3]:.1f}')

        if err < EPS_CONV:
            with self._lock:
                self.converged = True; self.active = False
            self.get_logger().info(
                f'✅ Convergió en {self.iter_count} pasos ({self.iter_count*DT:.1f}s) | '
                f'err={err*1000:.1f}mm')

    def _terminal_loop(self):
        while rclpy.ok():
            try: line = input('\n>> ').strip()
            except EOFError: break
            if not line: continue

            parts = line.lower().split()
            cmd = parts[0] if parts else ''

            if cmd == 'q': rclpy.shutdown(); break

            if cmd == 'stop':
                with self._lock: self.active = False; self.converged = False
                print('  ⏹ Detenido')
                continue

            if cmd == 'home':
                with self._lock: self.active = False
                m = Float32MultiArray(); m.data = [90.,90.,90.,90.,self.gripper_deg]
                self.cmd_pub.publish(m); print('  🏠 Home'); continue

            if cmd == 'status':
                p = fk(self.q_actual)
                s = [q_to_servo(self.q_actual[i],i) for i in range(4)]
                print(f'  FK: x={p[0]:.4f} y={p[1]:.4f} z={p[2]:.4f} m')
                print(f'  Servos: J1={s[0]:.1f} J2={s[1]:.1f} J3={s[2]:.1f} J4={s[3]:.1f}')
                if self.x_ref is not None:
                    print(f'  err={np.linalg.norm(self.x_ref-p)*1000:.1f}mm | '
                          f'{"CONVERGIDO" if self.converged else "ACTIVO" if self.active else "PARADO"}')
                continue

            if cmd == 'open':
                self.gripper_deg = GRIPPER_OPEN
                print(f'  🤏 Pinza abierta ({GRIPPER_OPEN}°)'); continue

            if cmd == 'close':
                self.gripper_deg = GRIPPER_CLOSE
                print(f'  🤏 Pinza cerrada ({GRIPPER_CLOSE}°)'); continue

            if len(parts) == 3:
                try:
                    x, y, z = map(float, parts)
                    if not self.js_ok:
                        print('  ⚠️ Esperando /joint_states...')
                    self._set_target(x, y, z)
                except ValueError:
                    print('  [ERROR] Usa: x y z en metros')
                continue

            print('  Comandos: x y z | stop | home | status | open | close | q')

    def _print_banner(self):
        self.get_logger().info('━'*58)
        self.get_logger().info('  ENFOQUE 2 — Control Cinemático (Jacobiano + Euler)')
        self.get_logger().info(f'  K={K_GAIN}  DT={DT}s  ε={EPS_CONV*1000:.0f}mm  '
                               f'dq_max={math.degrees(DQ_STEP_MAX):.0f}°/paso')
        self.get_logger().info('  Comandos: x y z | stop | home | status | open | close | q')
        self.get_logger().info('━'*58)


def main(args=None):
    rclpy.init(args=args)
    node = Enfoque2Cinematico()
    try:    rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()
