#!/usr/bin/env python3
"""
pick_and_place_ultimate.py — Sistema completo de manipulación 4-DOF
=====================================================================

MODOS:
  1) pick x y z            → Pick & place adaptativo (elige approach solo)
  2) pick x y z lateral    → Fuerza approach lateral (fruta colgada)
  3) pick x y z vertical   → Fuerza approach vertical (fruta en superficie)
  4) obstacle add x y z r  → Agregar obstáculo esférico (radio r en metros)
     obstacle clear        → Borrar todos los obstáculos
     obstacle list         → Listar obstáculos activos
  5) teleop                → Modo teleoperación cartesiana con teclas
  6) sethome               → Guardar posición actual como nuevo HOME
     home                  → Ir al HOME guardado
     resethome             → Restaurar HOME de fábrica [90,90,90,90]
  7) trajectory x y z      → Movimiento con planificación de trayectoria
                              (evita obstáculos, más suave que pick directo)

TELEOPERACIÓN — teclas:
  w / s : +Y  / -Y  (adelante / atrás en plano horizontal)
  a / d : -X  / +X  (izquierda / derecha)
  r / f : +Z  / -Z  (arriba / abajo)
  q / e : rotar base +/- en Z (yaw)
  o / c : abrir / cerrar pinza
  + / - : aumentar / reducir paso (default 1cm por tecla)
  h     : ir a HOME
  x     : salir de teleop

PLANIFICACIÓN DE TRAYECTORIA:
  Se usa RRT en espacio cartesiano seguido de suavizado por spline.
  Los obstáculos se representan como esferas (posición + radio).
  Si no se encuentra camino libre, cae a movimiento directo con warning.

TERMINALES:
  T1: robot_arm_microros.launch.py
  T2: nodo_cinematica
  T3: micro_ros_agent  o  sim_robot
  T4: ros2 run robot_arm_pkg pick_ultimate
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray, String
import math, numpy as np, threading, time, sys, termios, tty, select

# ═══════════════════════════════════════════════════════════════════════
#  CONSTANTES GEOMÉTRICAS (deben coincidir con nodo_cinematica)
# ═══════════════════════════════════════════════════════════════════════
D0=0.106; L1=0.116; L2=0.122; L3=0.100
R_MAX=L1+L2+L3-0.01
R_MIN=0.04

Q_MIN=[-math.pi/2,-math.pi/2,-math.pi/2,-math.pi/2]
Q_MAX=[ math.pi/2, math.pi/2, math.pi/2, math.pi/2]
SERVO_LIM=[(0.,180.)]*4

# ═══════════════════════════════════════════════════════════════════════
#  PARÁMETROS DE CONTROL
# ═══════════════════════════════════════════════════════════════════════
K_GAIN=2.0
DT=0.05
LAM=1.5e-2
DELTA_FD=1e-6
EPS_CONV=0.010
DQ_MAX=math.radians(11)
TIMEOUT_S=14.0
STALL_N=40
STALL_EPS=5e-4

# ═══════════════════════════════════════════════════════════════════════
#  SECUENCIAS Y POSICIONES
# ═══════════════════════════════════════════════════════════════════════
HOME_FACTORY=[90.,90.,90.,90.]
BASKET_XYZ=np.array([-0.10,0.20,0.22])
Z_CLEARANCE=0.08         # vertical: cuánto subir sobre la fruta
LATERAL_OFFSET=0.09      # lateral:  cuánto antes de la fruta
Z_LIFT_HANG=0.10         # cuánto subir después de RETRACT
FRUIT_HEIGHT_THRESHOLD=0.15  # z > esto → asume approach lateral en modo AUTO

GRIPPER_OPEN=80.0
GRIPPER_CLOSE=0.0
GRIPPER_WAIT=1.0

BOX_R=0.10
Z_MIN_NEAR=0.006
Z_MIN_FAR=-0.044

# ═══════════════════════════════════════════════════════════════════════
#  PLANIFICACIÓN
# ═══════════════════════════════════════════════════════════════════════
RRT_MAX_ITER=800
RRT_STEP=0.03            # paso de expansión del árbol [m]
RRT_GOAL_BIAS=0.15       # 15% de veces samplear directo al goal
TRAJ_WAYPOINT_SPACING=0.02  # densidad de waypoints tras suavizado


# ═══════════════════════════════════════════════════════════════════════
#  CINEMÁTICA
# ═══════════════════════════════════════════════════════════════════════
def fk(q):
    q1,q2,q3,q4=q; p23=q2-q3; p234=q2-q3+q4
    h=L1*math.cos(q2)+L2*math.cos(p23)+L3*math.cos(p234)
    return np.array([-math.cos(q1)*h,-math.sin(q1)*h,
                      D0+L1*math.sin(q2)+L2*math.sin(p23)+L3*math.sin(p234)])

def jacobian(q):
    f0=fk(q); J=np.zeros((3,4))
    for j in range(4):
        dq=np.array(q,dtype=float); dq[j]+=DELTA_FD
        J[:,j]=(fk(dq)-f0)/DELTA_FD
    return J

def dls(J):
    return J.T@np.linalg.inv(J@J.T+LAM**2*np.eye(3))

def check_ws(t):
    if t[0]>0.01: return False,'x>0 inalcanzable'
    r=math.sqrt(t[0]**2+t[1]**2)
    d=math.sqrt(r**2+(t[2]-D0)**2)
    if d>R_MAX: return False,f'fuera de alcance (d={d:.3f}m)'
    if d<R_MIN: return False,f'singularidad (d={d:.3f}m)'
    z_min=Z_MIN_NEAR if r<BOX_R else Z_MIN_FAR
    if t[2]<z_min: return False,f'z muy bajo (z={t[2]:.3f}m)'
    return True,''

def q2s(q,i): return float(np.clip(math.degrees(q)+90.,*SERVO_LIM[i]))
def s2q(d):   return math.radians(d-90.)


# ═══════════════════════════════════════════════════════════════════════
#  MANEJO DE OBSTÁCULOS
# ═══════════════════════════════════════════════════════════════════════
class Obstacle:
    """Obstáculo esférico simple."""
    def __init__(self,x,y,z,r):
        self.center=np.array([x,y,z])
        self.radius=r
    def collides(self,point,margin=0.02):
        return np.linalg.norm(np.array(point)-self.center) < self.radius+margin
    def collides_segment(self,p1,p2,margin=0.02):
        """¿La línea p1→p2 pasa a través del obstáculo?"""
        p1=np.array(p1); p2=np.array(p2)
        d=p2-p1; L=np.linalg.norm(d)
        if L<1e-6: return self.collides(p1,margin)
        # Proyección del centro sobre el segmento
        t=np.clip(np.dot(self.center-p1,d)/(L*L),0,1)
        closest=p1+t*d
        return np.linalg.norm(closest-self.center) < self.radius+margin
    def __repr__(self):
        return f'Obstacle(c={np.round(self.center,3).tolist()}, r={self.radius:.3f})'


# ═══════════════════════════════════════════════════════════════════════
#  APPROACH LATERAL — helper
# ═══════════════════════════════════════════════════════════════════════
def lateral_offset_point(fx,fy,fz,offset):
    """Punto en la misma z de la fruta, 'offset' metros más cerca de la base."""
    r=math.sqrt(fx**2+fy**2)
    if r<0.02:
        return np.array([fx+offset,fy,fz])
    ux,uy=fx/r,fy/r
    return np.array([fx-offset*ux, fy-offset*uy, fz])


# ═══════════════════════════════════════════════════════════════════════
#  PLANIFICADOR RRT EN ESPACIO CARTESIANO
# ═══════════════════════════════════════════════════════════════════════
class RRTPlanner:
    """
    Rapidly-exploring Random Tree en espacio cartesiano 3D.
    Espacio: workspace del brazo (bounding box).
    Colisiones: obstáculos esféricos.
    Devuelve lista de waypoints [p0, p1, ..., pN] desde start hasta goal.
    """
    def __init__(self,obstacles):
        self.obstacles=obstacles
        # Bounding box del workspace (para muestreo aleatorio)
        self.x_min=-R_MAX; self.x_max=0.01
        self.y_min=-R_MAX; self.y_max=R_MAX
        self.z_min=Z_MIN_FAR; self.z_max=D0+R_MAX

    def _sample(self,goal):
        if np.random.random() < RRT_GOAL_BIAS:
            return np.array(goal)
        while True:
            p=np.array([
                np.random.uniform(self.x_min,self.x_max),
                np.random.uniform(self.y_min,self.y_max),
                np.random.uniform(self.z_min,self.z_max)
            ])
            if check_ws(p)[0] and not self._in_obstacle(p):
                return p

    def _in_obstacle(self,p):
        return any(ob.collides(p) for ob in self.obstacles)

    def _segment_free(self,p1,p2):
        if not all(check_ws(pt)[0] for pt in [p1,p2]): return False
        return not any(ob.collides_segment(p1,p2) for ob in self.obstacles)

    def _nearest(self,tree,p):
        d=[np.linalg.norm(np.array(node['p'])-p) for node in tree]
        return int(np.argmin(d))

    def _steer(self,from_p,to_p):
        d=to_p-from_p; L=np.linalg.norm(d)
        if L<RRT_STEP: return to_p
        return from_p + d*(RRT_STEP/L)

    def plan(self,start,goal):
        """Retorna lista de puntos [start,...,goal] o None si no encuentra."""
        start=np.array(start); goal=np.array(goal)

        # Si el segmento directo está libre, no hace falta planificar
        if self._segment_free(start,goal):
            return [start,goal]

        tree=[{'p':start,'parent':-1}]
        for _ in range(RRT_MAX_ITER):
            sample=self._sample(goal)
            near_idx=self._nearest(tree,sample)
            near_p=tree[near_idx]['p']
            new_p=self._steer(near_p,sample)
            if self._segment_free(near_p,new_p):
                tree.append({'p':new_p,'parent':near_idx})
                # ¿Podemos conectar al goal?
                if np.linalg.norm(new_p-goal)<RRT_STEP*1.5 and self._segment_free(new_p,goal):
                    tree.append({'p':goal,'parent':len(tree)-1})
                    return self._backtrack(tree)
        return None

    def _backtrack(self,tree):
        path=[]; idx=len(tree)-1
        while idx!=-1:
            path.append(tree[idx]['p']); idx=tree[idx]['parent']
        return list(reversed(path))

    def smooth(self,path):
        """Elimina waypoints innecesarios (line-of-sight shortcut)."""
        if len(path)<=2: return path
        smoothed=[path[0]]
        i=0
        while i<len(path)-1:
            # Buscar el punto más lejano al que se puede llegar directamente
            j=len(path)-1
            while j>i+1 and not self._segment_free(path[i],path[j]):
                j-=1
            smoothed.append(path[j])
            i=j
        return smoothed


# ═══════════════════════════════════════════════════════════════════════
#  LECTURA NO-BLOQUEANTE DE TECLADO (para teleop)
# ═══════════════════════════════════════════════════════════════════════
class KeyReader:
    """Lee teclas sin bloqueo en Linux/Mac."""
    def __enter__(self):
        self.fd=sys.stdin.fileno()
        self.old=termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self
    def __exit__(self,*args):
        termios.tcsetattr(self.fd,termios.TCSADRAIN,self.old)
    def poll(self,timeout=0.05):
        r,_,_=select.select([sys.stdin],[],[],timeout)
        return sys.stdin.read(1) if r else None


# ═══════════════════════════════════════════════════════════════════════
#  NODO PRINCIPAL
# ═══════════════════════════════════════════════════════════════════════
class UltimatePickAndPlace(Node):
    def __init__(self):
        super().__init__('pick_and_place_ultimate')
        self.q_actual=np.zeros(4)
        self.q_cmd=np.zeros(4)
        self.js_ok=False
        self.basket=BASKET_XYZ.copy()
        self.home=list(HOME_FACTORY)
        self.obstacles=[]
        self._lock=threading.Lock()
        self._busy=False
        self.g_deg=GRIPPER_OPEN

        self.cmd_pub=self.create_publisher(Float32MultiArray,'/joint_command',10)
        self.status_pub=self.create_publisher(String,'/controller_status',10)
        self.create_subscription(JointState,'/joint_states',self._cb_js,10)

        self._print_banner()
        threading.Thread(target=self._terminal,daemon=True).start()

    def _cb_js(self,msg):
        if len(msg.position)<4: return
        with self._lock:
            for i in range(4):
                self.q_actual[i]=s2q(math.degrees(msg.position[i]))
        if not self.js_ok:
            self.js_ok=True
            p=fk(self.q_actual)
            self.get_logger().info(f'✅ /joint_states | FK: {p[0]:.3f} {p[1]:.3f} {p[2]:.3f}')

    # ── Movimiento cinemático a un punto ──────────────────────────────────────
    def _move_to(self,target,label='',timeout=TIMEOUT_S)->bool:
        target=np.array(target,dtype=float)
        ok,msg=check_ws(target)
        if not ok:
            self.get_logger().error(f'  ❌ [{label}] {msg}'); return False
        with self._lock:
            q=np.array(self.q_cmd) if np.any(self.q_cmd!=0) else np.array(self.q_actual)
        self.get_logger().info(f'  → [{label}] {np.round(target,3).tolist()}')
        t0=time.time(); step=0; best=float('inf'); stall=0
        while True:
            e=target-fk(q); err=float(np.linalg.norm(e))
            if err<EPS_CONV:
                self.get_logger().info(f'  ✅ [{label}] {step} pasos | {err*1000:.1f}mm')
                with self._lock: self.q_cmd=np.array(q)
                return True
            if time.time()-t0>timeout:
                self.get_logger().warn(f'  ⏰ [{label}] timeout | {err*1000:.1f}mm')
                with self._lock: self.q_cmd=np.array(q)
                return False
            if err<best-STALL_EPS: best=err; stall=0
            else:
                stall+=1
                if stall>=STALL_N:
                    self.get_logger().warn(f'  ⚠️  [{label}] stall | {err*1000:.1f}mm')
                    with self._lock: self.q_cmd=np.array(q)
                    return False
            step_dq=dls(jacobian(q))@(K_GAIN*e)*DT
            n=np.linalg.norm(step_dq)
            if n>DQ_MAX: step_dq*=DQ_MAX/n
            q=np.clip(q+step_dq,Q_MIN,Q_MAX)
            self._pub([q2s(q[i],i) for i in range(4)])
            step+=1; time.sleep(DT)

    # ── Movimiento con planificación de trayectoria ───────────────────────────
    def _move_to_planned(self,target,label='')->bool:
        """Planifica trayectoria evitando obstáculos, luego sigue waypoints."""
        with self._lock: start=fk(self.q_cmd) if np.any(self.q_cmd!=0) else fk(self.q_actual)
        target=np.array(target,dtype=float)

        if not self.obstacles:
            # Sin obstáculos, movimiento directo es mejor
            return self._move_to(target,label)

        self.get_logger().info(f'  🗺️  Planificando [{label}]...')
        planner=RRTPlanner(self.obstacles)
        path=planner.plan(start,target)
        if path is None:
            self.get_logger().warn(f'  ⚠️  RRT no encontró camino — usando directo (podría chocar)')
            return self._move_to(target,label)
        path=planner.smooth(path)
        self.get_logger().info(f'  🗺️  Trayectoria: {len(path)} waypoints')

        # Seguir cada waypoint
        for i,wp in enumerate(path[1:],1):
            ok=self._move_to(wp,f'{label}_wp{i}/{len(path)-1}',timeout=8.0)
            if not ok:
                self.get_logger().warn(f'  ⚠️  Waypoint {i} no convergió — continuando')
        return True

    # ── Secuencias ────────────────────────────────────────────────────────────
    def _seq_vertical(self,fruit,use_planner=False):
        """Approach vertical — fruta en superficie."""
        fx,fy,fz=fruit
        pregrasp=np.array([fx,fy,fz+Z_CLEARANCE])
        if not check_ws(pregrasp)[0]:
            for z_alt in [fz+0.06,fz+0.04,fz+0.02]:
                if check_ws(np.array([fx,fy,z_alt]))[0]:
                    pregrasp=np.array([fx,fy,z_alt]); break

        move=self._move_to_planned if use_planner else self._move_to

        self._st('HOME')
        self.g_deg=GRIPPER_OPEN
        self._pub(self.home)
        with self._lock:
            for i in range(4): self.q_cmd[i]=s2q(self.home[i])
        time.sleep(1.5)

        self._st('PREGRASP (vertical)')
        move(pregrasp,'PREGRASP')
        time.sleep(0.4)

        self._st('GRASP')
        self._move_to(fruit,'GRASP',timeout=10.0)  # último tramo siempre directo
        time.sleep(0.4)

        self._close_gripper()

        self._st('LIFT')
        lift=np.array([fx,fy,fz+Z_CLEARANCE])
        if check_ws(lift)[0]: self._move_to(lift,'LIFT',timeout=8.0)
        time.sleep(0.3)

        self._deliver_to_basket(use_planner)

    def _seq_lateral(self,fruit,use_planner=False):
        """Approach lateral — fruta colgada."""
        fx,fy,fz=fruit
        pregrasp=lateral_offset_point(fx,fy,fz,LATERAL_OFFSET)
        lift_pos=np.array([pregrasp[0],pregrasp[1],fz+Z_LIFT_HANG])

        for name,pt in [('PREGRASP_LAT',pregrasp),('LIFT',lift_pos)]:
            ok,e=check_ws(pt)
            if not ok:
                self.get_logger().error(f'❌ {name} inaccesible: {e}')
                self._busy=False; return

        move=self._move_to_planned if use_planner else self._move_to

        self._st('HOME')
        self.g_deg=GRIPPER_OPEN
        self._pub(self.home)
        with self._lock:
            for i in range(4): self.q_cmd[i]=s2q(self.home[i])
        time.sleep(1.5)

        self._st('PREGRASP LATERAL')
        move(pregrasp,'PREGRASP_LAT')
        time.sleep(0.4)

        self._st('GRASP (avanzar horizontal)')
        self._move_to(fruit,'GRASP_LAT',timeout=10.0)
        time.sleep(0.4)

        self._close_gripper()

        self._st('RETRACT (jalar del soporte)')
        self._move_to(pregrasp,'RETRACT',timeout=8.0)
        time.sleep(0.4)

        self._st('LIFT (subir libre)')
        self._move_to(lift_pos,'LIFT',timeout=10.0)
        time.sleep(0.3)

        self._deliver_to_basket(use_planner)

    def _deliver_to_basket(self,use_planner=False):
        move=self._move_to_planned if use_planner else self._move_to
        bx,by,bz=self.basket
        basket_above=np.array([bx,by,bz+Z_CLEARANCE])
        ok,e=check_ws(basket_above)
        if not ok:
            self.get_logger().warn(f'⚠️  Canasta inaccesible: {e}')
            self._open_gripper()
            self._st('HOME'); self._pub(self.home); time.sleep(1.5)
            self._busy=False; return
        self._st('BASKET ABOVE'); move(basket_above,'BASKET_ABOVE'); time.sleep(0.3)
        self._st('BASKET LOW')
        if check_ws(self.basket)[0]:
            self._move_to(self.basket,'BASKET_LOW',timeout=8.0)
        time.sleep(0.3)
        self._open_gripper()
        self._st('LIFT OUT'); self._move_to(basket_above,'LIFT_OUT',timeout=8.0); time.sleep(0.3)
        self._st('HOME FINAL'); self._pub(self.home); time.sleep(1.5)
        self._st('✅ COMPLETADO')
        self.get_logger().info('━'*50); self.get_logger().info('  ✅ PICK & PLACE COMPLETADO')
        self.get_logger().info('━'*50)
        self._busy=False

    def _close_gripper(self):
        self._st('CERRAR GARRA')
        self.g_deg=GRIPPER_CLOSE
        with self._lock: qh=np.array(self.q_cmd)
        self._pub([q2s(qh[i],i) for i in range(4)])
        time.sleep(GRIPPER_WAIT)

    def _open_gripper(self):
        self._st('ABRIR GARRA')
        self.g_deg=GRIPPER_OPEN
        with self._lock: qh=np.array(self.q_cmd)
        self._pub([q2s(qh[i],i) for i in range(4)])
        time.sleep(GRIPPER_WAIT)

    def _st(self,s):
        self.get_logger().info(f'  ── {s}')
        m=String(); m.data=s; self.status_pub.publish(m)

    # ── Teleoperación ─────────────────────────────────────────────────────────
    def _teleop(self):
        if not self.js_ok:
            print('  ⚠️  Sin /joint_states — no se puede teleoperar')
            return
        step=0.01  # 1cm por tecla
        print('\n╔══════════════════════════════════════════════════════╗')
        print('║  TELEOP MODE — Control cartesiano del efector final ║')
        print('╠══════════════════════════════════════════════════════╣')
        print('║  w/s : +Y / -Y     (adelante/atrás)                 ║')
        print('║  a/d : -X / +X     (izquierda/derecha)              ║')
        print('║  r/f : +Z / -Z     (arriba/abajo)                   ║')
        print('║  q/e : rotar base +/- (yaw base)                    ║')
        print('║  o/c : abrir / cerrar pinza                         ║')
        print('║  +/- : paso ± (actual: 1cm)                         ║')
        print('║  h   : ir a HOME                                    ║')
        print('║  x   : salir de teleop                              ║')
        print('╚══════════════════════════════════════════════════════╝')
        try:
            with KeyReader() as kr:
                with self._lock: current=fk(self.q_cmd) if np.any(self.q_cmd!=0) else fk(self.q_actual)
                target=np.array(current)
                yaw_delta=math.radians(3)  # 3° por tecla de rotación

                while True:
                    key=kr.poll(0.1)
                    if key is None: continue
                    if key in ['x','X']: break

                    moved=False; changed_yaw=False

                    if key=='w': target[1]+=step; moved=True
                    elif key=='s': target[1]-=step; moved=True
                    elif key=='a': target[0]-=step; moved=True
                    elif key=='d': target[0]+=step; moved=True
                    elif key=='r': target[2]+=step; moved=True
                    elif key=='f': target[2]-=step; moved=True
                    elif key=='q':
                        with self._lock: self.q_cmd[0]+=yaw_delta
                        self.q_cmd[0]=np.clip(self.q_cmd[0],Q_MIN[0],Q_MAX[0])
                        changed_yaw=True
                    elif key=='e':
                        with self._lock: self.q_cmd[0]-=yaw_delta
                        self.q_cmd[0]=np.clip(self.q_cmd[0],Q_MIN[0],Q_MAX[0])
                        changed_yaw=True
                    elif key=='o':
                        self.g_deg=GRIPPER_OPEN
                        with self._lock: q=np.array(self.q_cmd)
                        self._pub([q2s(q[i],i) for i in range(4)])
                        print(f'  🤏 Pinza abierta')
                        continue
                    elif key=='c':
                        self.g_deg=GRIPPER_CLOSE
                        with self._lock: q=np.array(self.q_cmd)
                        self._pub([q2s(q[i],i) for i in range(4)])
                        print(f'  🤏 Pinza cerrada')
                        continue
                    elif key=='+':
                        step=min(step+0.005,0.05)
                        print(f'  ▲ Paso: {step*100:.1f}cm'); continue
                    elif key=='-':
                        step=max(step-0.005,0.005)
                        print(f'  ▼ Paso: {step*100:.1f}cm'); continue
                    elif key=='h':
                        self._pub(self.home)
                        with self._lock:
                            for i in range(4): self.q_cmd[i]=s2q(self.home[i])
                        target=fk(self.q_cmd)
                        print(f'  🏠 HOME'); time.sleep(1.2); continue
                    else: continue

                    if moved:
                        ok,e=check_ws(target)
                        if not ok:
                            print(f'  ❌ {e}')
                            # Revertir
                            if key=='w': target[1]-=step
                            elif key=='s': target[1]+=step
                            elif key=='a': target[0]+=step
                            elif key=='d': target[0]-=step
                            elif key=='r': target[2]-=step
                            elif key=='f': target[2]+=step
                            continue
                        # Verificar colisión con obstáculos
                        if any(ob.collides(target) for ob in self.obstacles):
                            print(f'  ⚠️  Chocaría con obstáculo — revertido')
                            if key=='w': target[1]-=step
                            elif key=='s': target[1]+=step
                            elif key=='a': target[0]+=step
                            elif key=='d': target[0]-=step
                            elif key=='r': target[2]-=step
                            elif key=='f': target[2]+=step
                            continue
                        # Un paso de control cinemático
                        with self._lock: q=np.array(self.q_cmd)
                        for _ in range(6):  # 6 iteraciones para llegar rápido
                            err_vec=target-fk(q)
                            if np.linalg.norm(err_vec)<EPS_CONV: break
                            dq=dls(jacobian(q))@(K_GAIN*err_vec)*DT
                            n=np.linalg.norm(dq)
                            if n>DQ_MAX: dq*=DQ_MAX/n
                            q=np.clip(q+dq,Q_MIN,Q_MAX)
                        with self._lock: self.q_cmd=np.array(q)
                        self._pub([q2s(q[i],i) for i in range(4)])
                        p=fk(q)
                        print(f'  → EE: x={p[0]:+.3f} y={p[1]:+.3f} z={p[2]:+.3f} m')

                    if changed_yaw:
                        with self._lock: q=np.array(self.q_cmd)
                        self._pub([q2s(q[i],i) for i in range(4)])
                        target=fk(q)  # actualizar target al nuevo giro
                        p=fk(q)
                        print(f'  ↻ Yaw: {math.degrees(q[0]):+.1f}° | EE: {np.round(p,3).tolist()}')
        except Exception as ex:
            print(f'  Error en teleop: {ex}')
        print('  ← Saliendo de teleop\n')

    # ── Terminal ──────────────────────────────────────────────────────────────
    def _terminal(self):
        while rclpy.ok():
            try: line=input('\n[ultimate]>> ').strip()
            except EOFError: break
            if not line: continue
            p=line.lower().split(); cmd=p[0] if p else ''

            # ── Salir ────────────────────────────────────────────────────────
            if cmd=='q' or cmd=='quit': rclpy.shutdown(); break

            # ── Home ─────────────────────────────────────────────────────────
            if cmd=='home':
                if self._busy: print('  ⚠️ Secuencia en curso'); continue
                self._pub(self.home)
                with self._lock:
                    for i in range(4): self.q_cmd[i]=s2q(self.home[i])
                print(f'  🏠 HOME → {self.home}'); continue

            if cmd=='sethome':
                if not self.js_ok: print('  ⚠️ Sin /joint_states'); continue
                with self._lock: q=np.array(self.q_actual)
                self.home=[q2s(q[i],i) for i in range(4)]
                print(f'  ✅ HOME guardado: {[round(h,1) for h in self.home]}')
                continue

            if cmd=='resethome':
                self.home=list(HOME_FACTORY)
                print(f'  ✅ HOME restaurado a fábrica: {self.home}'); continue

            # ── FK / Status ──────────────────────────────────────────────────
            if cmd=='fk':
                with self._lock: q=np.array(self.q_actual)
                pt=fk(q); sv=[q2s(q[i],i) for i in range(4)]
                print(f'  FK: x={pt[0]:.4f} y={pt[1]:.4f} z={pt[2]:.4f}')
                print(f'  Servos: J1={sv[0]:.1f} J2={sv[1]:.1f} J3={sv[2]:.1f} J4={sv[3]:.1f}')
                continue

            if cmd=='status':
                print(f'  busy={self._busy}  js_ok={self.js_ok}')
                print(f'  home={self.home}  basket={self.basket.tolist()}')
                print(f'  obstáculos: {len(self.obstacles)}')
                for i,ob in enumerate(self.obstacles): print(f'    [{i}] {ob}')
                continue

            # ── Pinza ────────────────────────────────────────────────────────
            if cmd=='open':
                self.g_deg=GRIPPER_OPEN
                with self._lock: q=np.array(self.q_cmd)
                self._pub([q2s(q[i],i) for i in range(4)])
                print(f'  🤏 Abierta'); continue

            if cmd=='close':
                self.g_deg=GRIPPER_CLOSE
                with self._lock: q=np.array(self.q_cmd)
                self._pub([q2s(q[i],i) for i in range(4)])
                print(f'  🤏 Cerrada'); continue

            # ── Canasta ──────────────────────────────────────────────────────
            if cmd=='basket' and len(p)==4:
                try:
                    bxyz=np.array([float(x) for x in p[1:4]])
                    ok,e=check_ws(bxyz)
                    if not ok: print(f'  ⚠️ {e}')
                    else: self.basket=bxyz; print(f'  ✅ Canasta → {bxyz.tolist()}')
                except: print('  Uso: basket x y z')
                continue

            # ── Obstáculos ───────────────────────────────────────────────────
            if cmd=='obstacle':
                if len(p)==1 or p[1]=='list':
                    if not self.obstacles: print('  Sin obstáculos activos')
                    else:
                        for i,ob in enumerate(self.obstacles): print(f'  [{i}] {ob}')
                    continue
                if p[1]=='clear':
                    self.obstacles=[]; print('  ✅ Obstáculos borrados'); continue
                if p[1]=='add' and len(p)==6:
                    try:
                        ox,oy,oz,r=map(float,p[2:6])
                        self.obstacles.append(Obstacle(ox,oy,oz,r))
                        print(f'  ✅ Obstáculo agregado: c=({ox},{oy},{oz}) r={r}m')
                    except: print('  Uso: obstacle add x y z radio')
                    continue
                print('  Uso: obstacle [add x y z r | clear | list]'); continue

            # ── Teleop ───────────────────────────────────────────────────────
            if cmd=='teleop':
                if self._busy: print('  ⚠️ Secuencia en curso'); continue
                self._teleop(); continue

            # ── Trajectory ───────────────────────────────────────────────────
            if cmd=='trajectory' and len(p)==4:
                if self._busy: print('  ⚠️ Secuencia en curso'); continue
                if not self.js_ok: print('  ⚠️ Sin /joint_states'); continue
                try: tgt=np.array([float(x) for x in p[1:4]])
                except: print('  Uso: trajectory x y z'); continue
                ok,e=check_ws(tgt)
                if not ok: print(f'  ❌ {e}'); continue
                print(f'  🗺️  Trajectory a {tgt.tolist()} (evitando {len(self.obstacles)} obstáculos)')
                self._busy=True
                threading.Thread(target=lambda:(self._move_to_planned(tgt,'TRAJ'),
                                                 setattr(self,'_busy',False)),daemon=True).start()
                continue

            # ── Pick ─────────────────────────────────────────────────────────
            if cmd=='pick' and len(p)>=4:
                if self._busy: print('  ⚠️ Secuencia en curso'); continue
                if not self.js_ok: print('  ⚠️ Sin /joint_states'); continue
                try: fruit=np.array([float(x) for x in p[1:4]])
                except: print('  Uso: pick x y z [vertical|lateral]'); continue
                ok,e=check_ws(fruit)
                if not ok: print(f'  ❌ {e}'); continue

                mode='auto'
                if len(p)>=5:
                    if p[4] in ['vertical','v']: mode='vertical'
                    elif p[4] in ['lateral','l','horizontal','h']: mode='lateral'

                if mode=='auto':
                    mode='lateral' if fruit[2]>FRUIT_HEIGHT_THRESHOLD else 'vertical'
                    print(f'  🤖 Modo AUTO → {mode} (z={fruit[2]:.2f}, threshold={FRUIT_HEIGHT_THRESHOLD})')

                use_planner=len(self.obstacles)>0
                if use_planner: print(f'  🗺️  {len(self.obstacles)} obstáculo(s) → usando planificación')

                icon='🍑' if mode=='lateral' else '🍊'
                print(f'  {icon} Pick {mode.upper()} en {fruit.tolist()}')
                self._busy=True
                seq=self._seq_lateral if mode=='lateral' else self._seq_vertical
                threading.Thread(target=seq,args=(fruit,use_planner),daemon=True).start()
                continue

            # ── Ayuda ────────────────────────────────────────────────────────
            print('  Comandos disponibles:')
            print('    pick x y z [vertical|lateral]  → pick & place')
            print('    trajectory x y z               → mover con planificación')
            print('    teleop                         → control por teclado')
            print('    obstacle add x y z r           → agregar obstáculo')
            print('    obstacle list / clear          → listar / borrar')
            print('    basket x y z                   → cambiar canasta')
            print('    sethome / home / resethome     → gestionar HOME')
            print('    fk / status                    → info del sistema')
            print('    open / close                   → mover pinza')
            print('    q                              → salir')

    def _pub(self,servos4):
        m=Float32MultiArray()
        m.data=[float(s) for s in servos4]+[float(self.g_deg)]
        self.cmd_pub.publish(m)

    def _print_banner(self):
        self.get_logger().info('━'*62)
        self.get_logger().info('  🤖 ULTIMATE PICK & PLACE — 4 DOF')
        self.get_logger().info('━'*62)
        self.get_logger().info('  Modos: pick (auto/vertical/lateral) | trajectory | teleop')
        self.get_logger().info('  Extras: obstáculos, HOME custom, planificación RRT')
        self.get_logger().info(f'  R_MAX={R_MAX:.3f}m  K={K_GAIN}  ε={EPS_CONV*1000:.0f}mm')
        self.get_logger().info(f'  Auto→lateral si z > {FRUIT_HEIGHT_THRESHOLD}m')
        self.get_logger().info('━'*62)


def main(args=None):
    rclpy.init(args=args)
    node=UltimatePickAndPlace()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
