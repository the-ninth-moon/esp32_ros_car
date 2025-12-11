import os
from glob import glob
from setuptools import setup

package_name = 'esp32_ros_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='qijiu',
    maintainer_email='qijiu@todo.todo',
    description='A ROS2 bridge for ESP32 Mecanum Car via UDP.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'esp32_bridge = esp32_ros_bridge.esp32_bridge:main',
            'wasd_teleop = esp32_ros_bridge.wasd_teleop:main',
        ],
    },
)