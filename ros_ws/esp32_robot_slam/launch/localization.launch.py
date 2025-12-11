import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # ================================== 路径定义 ==================================
    slam_pkg_share = get_package_share_directory('esp32_robot_slam')
    
    # ================================== 启动参数定义 ==================================
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # 纯定位配置文件
    configuration_directory = LaunchConfiguration('configuration_directory', 
                                                  default=os.path.join(slam_pkg_share, 'config'))
    configuration_basename = LaunchConfiguration('configuration_basename', 
                                                 default='cartographer_localization.lua')
    
    # 加载的地图文件路径（pbstream格式）
    load_state_filename = LaunchConfiguration('load_state_filename',
                                             default=os.path.join(slam_pkg_share, 'maps', 'lab305_mini.pbstream'))
    
    # RViz 配置文件
    rviz_config_file = os.path.join(slam_pkg_share, 'config', 'localization.rviz')

    # ================================== 节点定义 ==================================

    # Cartographer 纯定位节点
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', configuration_directory,
            '-configuration_basename', configuration_basename,
            '-load_state_filename', load_state_filename,  # 加载已保存的地图
        ],
        remappings=[
            ('scan', '/scan'),
            ('imu', '/imu/data_raw'),
            ('odom', '/odom')
        ]
    )

    # 栅格地图节点
    cartographer_occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']
    )

    # RViz2 可视化
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    # ================================== 启动描述 ==================================
    ld = LaunchDescription()
    
    ld.add_action(DeclareLaunchArgument('use_sim_time', default_value='false'))
    ld.add_action(DeclareLaunchArgument('load_state_filename', 
                                       default_value=os.path.join(slam_pkg_share, 'maps', 'lab305_mini.pbstream')))
    
    ld.add_action(cartographer_node)
    ld.add_action(cartographer_occupancy_grid_node)
    ld.add_action(rviz_node)

    return ld