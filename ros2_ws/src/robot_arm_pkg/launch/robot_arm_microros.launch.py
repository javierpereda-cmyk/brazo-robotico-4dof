"""
robot_arm_microros.launch.py — 4 DOF
Lanza robot_state_publisher + RViz2.

CAMBIO CLAVE: robot_state_publisher ahora lee /joint_states_display
(publicado por nodo_cinematica con offsets aplicados) en vez del
/joint_states raw del Arduino.

FLUJO COMPLETO:
  [terminal 1] micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
  [terminal 2] ros2 launch robot_arm_pkg robot_arm_microros.launch.py
  [terminal 3] ros2 run robot_arm_pkg nodo_cinematica
  [terminal 4] ros2 run robot_arm_pkg pick_ultimate   (o arm_commander)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir    = get_package_share_directory('robot_arm_pkg')
    urdf_file  = os.path.join(pkg_dir, 'urdf', 'robot_arm.urdf')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'robot_arm.rviz')

    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([
        LogInfo(msg='Iniciando brazo 4-DOF con micro-ROS...'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
            # ── CLAVE: lee estados corregidos de nodo_cinematica, no los raw ──
            remappings=[('joint_states', 'joint_states_display')],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
