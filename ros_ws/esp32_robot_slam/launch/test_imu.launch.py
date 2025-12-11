import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    这是一个专门用于测试和调试 EKF 里程计的启动文件。
    
    重要：在运行此文件之前，您必须在另一个终端中先运行
    `ros2 launch esp32_ros_bridge start_robot.launch.py`
    来启动机器人的底层驱动和静态TF发布。
    
    本文件只负责：
    1. 启动 EKF 节点 (robot_localization)。
    2. 启动一个配置好的 RViz 用于观察。
    """
    # 获取 esp32_ros_bridge 包的共享目录
    pkg_share = get_package_share_directory('esp32_ros_bridge')
    
    # ---------------- 1. 启动 EKF 节点 (robot_localization) ----------------
    # 加载 EKF 配置文件
    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')
    
    robot_localization_node = Node(
       package='robot_localization',
       executable='ekf_node',
       name='ekf_filter_node',
       output='screen',
       parameters=[ekf_config_path, {'use_sim_time': False}],
       remappings=[('odometry/filtered', 'odom')]
    )

    # ---------------- 2. 启动 RViz 进行可视化 ----------------
    # 加载专门用于里程计测试的RViz配置文件
    rviz_config_file = os.path.join(pkg_share, 'config', 'test_odometry.rviz')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    # 返回 LaunchDescription 对象
    return LaunchDescription([
        robot_localization_node,
        rviz_node
    ])