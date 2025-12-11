# 文件路径: ~/ros2_clean_ws/src/esp32_ros_bridge/launch/start_robot.launch.py

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    该启动文件负责启动机器人底层驱动和物理描述。
    1. 启动与ESP32的通信节点，发布原始传感器数据 (/imu/data_raw, /scan, ...)。
    2. [新增] 启动IMU过滤器，将/imu/data_raw补全为带姿态的/imu/data。
    3. 启动robot_state_publisher，发布机器人的静态TF变换。
    """
    pkg_share = get_package_share_directory('esp32_ros_bridge')
    
    # --- 1. ESP32通信节点 ---
    esp32_bridge_node = Node(
        package='esp32_ros_bridge',
        executable='esp32_bridge',
        name='esp32_udp_ros_bridge',
        output='screen'
    )
    
    # --- 2. IMU 过滤器节点 (新增) ---
    # 订阅 /imu/data_raw，计算姿态，发布 /imu/data
    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter',
        output='screen',
        parameters=[{'use_mag': False, 'publish_tf': False}],
        remappings=[('imu/data_raw', '/imu/data_raw'),
                    ('imu/data', '/imu/data')]
    )

    # --- 3. 机器人模型与静态TF ---
    urdf_file_path = os.path.join(pkg_share, 'urdf', 'my_robot.urdf')
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': False}], 
        arguments=[urdf_file_path]
    )
    
    # 返回 LaunchDescription 对象
    return LaunchDescription([
        esp32_bridge_node,
        imu_filter_node, # <-- 添加新节点
        robot_state_publisher_node
    ])