import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'robot_arm_pkg'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Javier Pereda',
    maintainer_email='javier.pereda@utec.edu.pe',
    description='Brazo robótico 4-DOF recolector de frutas con ESP32-S3 y micro-ROS',
    license='MIT',
    entry_points={
        'console_scripts': [
            'nodo_cinematica = robot_arm_pkg.nodo_cinematica:main',
            'pick_ultimate = robot_arm_pkg.pick_and_place_ultimate:main',
            'sim_robot = robot_arm_pkg.sim_robot:main',
            'enfoque1_newton = robot_arm_pkg.enfoque1_newton:main',
            'enfoque2_cinematico = robot_arm_pkg.enfoque2_cinematico:main',
            'arm_commander = robot_arm_pkg.arm_commander:main',
            'serial_bridge = robot_arm_pkg.serial_bridge:main',
        ],
    },
)
