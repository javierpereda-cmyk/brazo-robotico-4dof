# Brazo robótico 4-DOF recolector de frutas · ROS 2 + micro-ROS

Brazo serial de 4 grados de libertad con pinza, controlado desde ROS 2 Humble con un ESP32-S3 corriendo micro-ROS. Resuelve cinemática inversa y control cinemático en espacio operacional para tareas de *pick & place* de frutos (en superficie o colgados), con planificación de trayectoria que evita obstáculos.

Proyecto del curso Fundamentos de Robótica · Ingeniería Mecatrónica, UTEC · abr.–jul. 2026.

## Resultados

| Métrica | Valor |
|---|---|
| Precisión del efector final | ±1 cm |
| Convergencia por waypoint | 2–5 s |
| Ciclo completo pick & place | ~18 s |
| Lectura de posición articular (potenciómetros) | 20 Hz |

## Arquitectura

```
 ESP32-S3 (micro-ROS, serial)                     PC · ROS 2 Humble
 ┌────────────────────────────┐   /joint_states   ┌───────────────────────────┐
 │ 4 potenciómetros (ADC 12b) │ ────────────────▶ │ nodo_cinematica           │──▶ /joint_states_display ──▶ robot_state_publisher ──▶ RViz
 │ calibración lineal por eje │                   │  offsets servo ↔ URDF     │
 │ 4 servos + pinza (PWM)     │ ◀──────────────── │                           │
 └────────────────────────────┘   /joint_command  │ pick_and_place_ultimate   │
                                                  │  IK + control cinemático  │
                                                  │  RRT + spline, teleop     │
                                                  └───────────────────────────┘
```

- **Firmware** (`firmware/`): publica `/joint_states` cada 50 ms a partir de los potenciómetros de cada servo (calibración lineal `deg = m·x + b` por articulación) y aplica los ángulos que llegan por `/joint_command` (4 articulaciones + pinza opcional).
- **`nodo_cinematica`**: único lugar donde viven los offsets físicos servo ↔ modelo URDF; republica los estados corregidos para la visualización.
- **`pick_and_place_ultimate`**: control cinemático por Jacobiano con mínimos cuadrados amortiguados (λ = 1.5·10⁻²), limitador de velocidad articular y detección de estancamiento. Elige automáticamente approach vertical (fruta en superficie) o lateral (fruta colgada). Incluye planificación RRT en espacio cartesiano con suavizado por spline para evitar obstáculos esféricos, y un modo de teleoperación cartesiana por teclado.
- **`enfoque1_newton` / `enfoque2_cinematico`**: las dos estrategias que se compararon durante el desarrollo: IK por Newton-Raphson (se resuelve una vez y se envía) frente a control cinemático iterativo por Jacobiano (más robusto ante perturbaciones, que fue el adoptado).
- **`sim_robot`**: reemplaza al hardware con un modelo de primer orden de los servos (τ ≈ 0.10 s), para probar todo sin el brazo físico.

## Estructura

```
firmware/robot_arm_microros_gripper/   Sketch Arduino (ESP32-S3 + micro-ROS)
ros2_ws/src/robot_arm_pkg/
  robot_arm_pkg/                       Nodos Python
  launch/                              robot_state_publisher + RViz
  urdf/                                Modelo del brazo
  rviz/                                Configuración de RViz
```

## Cómo correrlo

Requisitos: ROS 2 Humble, `micro_ros_agent`, NumPy y pyserial.

```bash
cd ros2_ws
colcon build --packages-select robot_arm_pkg
source install/setup.bash
```

**Con el brazo físico** (una terminal por línea):

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
ros2 launch robot_arm_pkg robot_arm_microros.launch.py
ros2 run robot_arm_pkg nodo_cinematica
ros2 run robot_arm_pkg pick_ultimate
```

**Sin hardware**: reemplaza la primera línea por `ros2 run robot_arm_pkg sim_robot`.

Comandos en `pick_ultimate`:

```
pick x y z [lateral|vertical]   pick & place (approach automático si no se indica)
trajectory x y z                movimiento con planificación RRT
obstacle add x y z r | clear | list
teleop                          w/s a/d r/f mueven, q/e rotan base, o/c pinza, x sale
home | sethome | resethome
```

Coordenadas en metros, respecto a `base_link`.

## Nota

La detección de frutos por visión (modelo entrenado en Roboflow) se ejecutó como módulo aparte y no está incluida en este repositorio. Aquí se envían las coordenadas objetivo directamente.

## Autores

- **Javier Pereda Rodríguez**: arquitectura ROS 2, control cinemático y firmware micro-ROS
- **[Nombre de tu compañero/a]**: [su aporte]

Proyecto realizado en un equipo de curso de 4 integrantes.
