# 文件路径: ~/ros2_clean_ws/src/esp32_robot_slam/launch/slam.launch.py

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # ================================== 路径定义 ==================================
    
    slam_pkg_share = get_package_share_directory('esp32_robot_slam')
    # 仍然需要bridge包的路径来获取EKF配置文件
    bridge_pkg_share = get_package_share_directory('esp32_ros_bridge')

    # ================================== 启动参数定义 ==================================
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # Cartographer 配置文件
    configuration_directory = LaunchConfiguration('configuration_directory', 
                                                  default=os.path.join(slam_pkg_share, 'config'))
    configuration_basename = LaunchConfiguration('configuration_basename', 
                                                 default='cartographer.lua')
    
    # RViz 配置文件
    rviz_config_file = os.path.join(slam_pkg_share, 'config', 'slam.rviz') 

    # EKF 配置文件路径
    ekf_config_path = os.path.join(bridge_pkg_share, 'config', 'ekf.yaml')

    # ================================== 节点定义 ==================================
    
    # --- 1. 里程计融合与动态TF (odom -> base_link) ---
    # 运行EKF节点，融合IMU和轮式里程计数据，发布 /odom 话题和 odom->base_link 的TF变换
    robot_localization_node = Node(
       package='robot_localization',
       executable='ekf_node',
       name='ekf_filter_node',
       output='screen',
       parameters=[ekf_config_path, {'use_sim_time': use_sim_time}],
       remappings=[('odometry/filtered', 'odom')]
    )

    # --- 2. Cartographer SLAM 主节点 (map -> odom) ---
    # 运行Cartographer，进行SLAM，并发布 map->odom 的TF变换
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-configuration_directory', configuration_directory,
                   '-configuration_basename', configuration_basename],
        remappings=[
            ('scan', '/scan'),
            ('imu', '/imu/data'),
            ('odom', 'odom')
        ]
    )

    # --- 3. Cartographer 栅格地图节点 ---
    cartographer_occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']
    )

    # --- 4. RViz2 可视化节点 ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    # =============================================== 定义启动描述 ===============================================
    ld = LaunchDescription()
    
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='false', description='Use simulation time if true'))
    
    # 按逻辑顺序添加节点
    ld.add_action(robot_localization_node)
    ld.add_action(cartographer_node)
    ld.add_action(cartographer_occupancy_grid_node)
    ld.add_action(rviz_node)

    return ld