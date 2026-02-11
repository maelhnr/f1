import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # --- CONFIGURATION VARIABLES ---
    
    # Define the package name explicitly (based on your folder structure)
    pkg_name = 'Mapping'
    
    # Retrieve the share directory of the package
    pkg_dir = get_package_share_directory(pkg_name)
    
    # Path to the folder containing .lua configuration files
    # Note: Based on your screenshot, this is inside 'cartographer_config'
    lua_config_dir = os.path.join(pkg_dir, 'cartographer_config')
    
    # Name of the specific configuration file to load
    lua_config_file = 'simulation.lua'
    
    # Path to the RViz configuration file (located in 'launch' folder)
    rviz_config_file = os.path.join(pkg_dir, 'launch', 'mapping.rviz')

    # Launch configuration for simulation time
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    return LaunchDescription([
        
        # Declare the launch argument to allow syncing with simulation time
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'),

        # --- NODE 1: CARTOGRAPHER (SLAM ALGORITHM) ---
        # This node replaces your old 'custom_slam' and 'pose_listener' nodes.
        # It calculates the position and builds the internal submaps.
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-configuration_directory', lua_config_dir,
                '-configuration_basename', lua_config_file
            ],
            # Remap input topics to match F1Tenth simulation topics
            remappings=[
                ('scan', '/scan'),
                ('odom', '/odom'),
                ('imu', '/imu'),
            ]
        ),

        # --- NODE 2: OCCUPANCY GRID (MAP GENERATOR) ---
        # This node replaces your old 'occupancy_grid' node.
        # It takes the raw data from Cartographer and publishes the standard /map topic.
        Node(
            package='cartographer_ros',
            executable='occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time}, 
                {'resolution': 0.05} # Map resolution: 5cm per pixel
            ],
        )
    ])