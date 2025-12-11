# 文件名: slam_toolbox.launch.py

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 找到你自己的功能包的共享目录
    pkg_share = get_package_share_directory('esp32_robot_slam') # <<< 修改成你的功能包名称

    # ================================== 启动参数定义 ==================================
    
    # 是否使用仿真时间
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # slam_toolbox的核心配置文件路径 (我们将创建它)
    slam_toolbox_config_file = os.path.join(pkg_share, 'config', 'slam_toolbox_mapper.yaml')
    
    # RViz 配置文件路径
    rviz_config_file = os.path.join(pkg_share, 'config', 'slam.rviz')

    # ================================== 节点定义 ==================================

    # 1. SLAM Toolbox 主节点
    # 注意包名和可执行文件的变化
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node', # 使用异步模式，性能更好
        name='slam_toolbox',
        output='screen',
        parameters=[slam_toolbox_config_file, {'use_sim_time': use_sim_time}],
        # 话题重映射保持不变
        remappings=[
            ('scan', '/scan'),
            # slam_toolbox 不直接订阅 /odom 话题，它通过监听TF树来获取里程计信息
            # 所以这里的remapping是不需要的，甚至可能引起冲突。
        ]
    )

    # 2. RViz2 可视化节点
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    # ================================== 定义启动文件 ==================================
    ld = LaunchDescription()
    
    ld.add_action(DeclareLaunchArgument(
        'use_sim_time', 
        default_value='false', 
        description='Use simulation time if true'
    ))
    
    ld.add_action(slam_toolbox_node)
    ld.add_action(rviz_node)

    return ld