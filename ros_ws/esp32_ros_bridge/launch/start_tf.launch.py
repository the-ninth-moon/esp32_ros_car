import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    # 获取包的共享目录路径
    pkg_share = get_package_share_directory('esp32_ros_bridge')
    
    # ======================= 机器人模型与静态TF =======================
    
    # 1. 加载 URDF 文件
    # ROS2 中，我们直接在 launch 文件中处理 xacro 文件
    urdf_file_path = os.path.join(pkg_share, 'urdf', 'my_robot.urdf')
    robot_description_raw = xacro.process_file(urdf_file_path).toxml()
    
    # 2. 启动 robot_state_publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw}]
    )
    
    # ======================= 里程计融合与动态TF =======================

    # 3. 启动 robot_localization EKF 融合节点
    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')
    
    robot_localization_node = Node(
       package='robot_localization',
       executable='ekf_node',
       name='ekf_filter_node', # 名字可以自定义
       output='screen',
       parameters=[ekf_config_path],
       remappings=[
           # 将 EKF 的输出重映射到 /odom
           ('odometry/filtered', '/odom')
       ]
    )

    # 返回 LaunchDescription 对象，其中包含要启动的所有节点
    return LaunchDescription([
        robot_state_publisher_node,
        robot_localization_node
    ])