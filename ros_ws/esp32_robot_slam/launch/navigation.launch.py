# 文件路径: ~/ros2_clean_ws/src/esp32_robot_slam/launch/navigation.launch.py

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
    # 仍然需要bridge包的路径来获取EKF配置文件
    bridge_pkg_share = get_package_share_directory('esp32_ros_bridge')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    # ================================== 启动参数定义 ==================================

    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    
    # Cartographer 纯定位配置文件
    configuration_directory = LaunchConfiguration('configuration_directory',
                                                  default=os.path.join(slam_pkg_share, 'config'))
    configuration_basename = LaunchConfiguration('configuration_basename',
                                                 default='cartographer_localization.lua')
    # 要加载的地图 .pbstream 文件
    load_state_filename = LaunchConfiguration('load_state_filename',
                                              default=os.path.join(slam_pkg_share, 'maps', 'lab_305_half.pbstream'))
    
    # Nav2 参数文件
    nav2_params_file = os.path.join(slam_pkg_share, 'config', 'nav2_params.yaml')
    
    # RViz 配置文件
    rviz_config_file = os.path.join(slam_pkg_share, 'config', 'navigation.rviz')

    # EKF 配置文件路径
    ekf_config_path = os.path.join(bridge_pkg_share, 'config', 'ekf.yaml')

    # ================================== 节点定义 ==================================
    
    # --- 1. 里程计融合与动态TF (odom -> base_link) ---
    # 【关键】导航时同样需要EKF来提供平滑的里程计和 odom->base_link TF
    robot_localization_node = Node(
       package='robot_localization',
       executable='ekf_node',
       name='ekf_filter_node',
       output='screen',
       parameters=[ekf_config_path, {'use_sim_time': use_sim_time}],
       remappings=[('odometry/filtered', 'odom')]
    )

    # --- 2. Cartographer 纯定位节点 (map -> odom) ---
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time},
                    {'sensor_data_queue_size': 1000}  # 增加队列
                 ],
        arguments=[
            '-configuration_directory', configuration_directory,
            '-configuration_basename', configuration_basename,
            '-load_state_filename', load_state_filename,
        ],
        remappings=[
            ('scan', '/scan'),
            ('imu', '/imu/data'),
            # Cartographer订阅由EKF发布的/odom话题
            ('odom', '/odom') 
        ]
    )

    # --- 3. Cartographer 栅格地图发布节点 ---
    # 发布从 .pbstream 加载的地图
    cartographer_occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0']
    )

    # --- 4. Nav2 导航堆栈 ---
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_file,
            'autostart': 'true',
            # Nav2将使用由Cartographer发布的/map话题
            'map_subscribe_transient_local': 'true' 
        }.items()
    )

    # --- 5. RViz2 可视化节点 ---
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
    ld.add_action(DeclareLaunchArgument('configuration_directory', default_value=os.path.join(slam_pkg_share, 'config')))
    ld.add_action(DeclareLaunchArgument('configuration_basename', default_value='cartographer_localization.lua'))
    ld.add_action(DeclareLaunchArgument('load_state_filename', default_value=os.path.join(slam_pkg_share, 'maps', 'lab_305_half.pbstream')))

    # 按逻辑顺序添加节点
    ld.add_action(robot_localization_node) # 必须添加
    ld.add_action(cartographer_node)
    ld.add_action(cartographer_occupancy_grid_node)
    ld.add_action(nav2_bringup)
    ld.add_action(rviz_node)

    return ld