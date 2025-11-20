from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # Declare launch arguments
    pcds_dir_arg = DeclareLaunchArgument(
        'pcds_dir',
        default_value='',
        description='Directory containing PCD files'
    )
    
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('lidar2vehicle_calibration'),
            'config',
            'parameters_l2v.json'
        ]),
        description='Path to configuration JSON file'
    )
    
    publish_tf_arg = DeclareLaunchArgument(
        'publish_tf',
        default_value='true',
        description='Whether to publish TF transform'
    )
    
    parent_frame_arg = DeclareLaunchArgument(
        'parent_frame',
        default_value='vehicle_frame',
        description='Parent frame name for TF'
    )
    
    child_frame_arg = DeclareLaunchArgument(
        'child_frame',
        default_value='lidar_frame',
        description='Child frame name for TF'
    )

    # Calibration node
    calibration_node = Node(
        package='lidar2vehicle_calibration',
        executable='run_lidar2carcenter',
        name='lidar2carcenter_calibration_node',
        parameters=[{
            'pcds_dir': LaunchConfiguration('pcds_dir'),
            'config_file': LaunchConfiguration('config_file'),
            'publish_tf': LaunchConfiguration('publish_tf'),
            'parent_frame': LaunchConfiguration('parent_frame'),
            'child_frame': LaunchConfiguration('child_frame'),
        }],
        output='screen'
    )

    return LaunchDescription([
        pcds_dir_arg,
        config_file_arg,
        publish_tf_arg,
        parent_frame_arg,
        child_frame_arg,
        calibration_node,
    ])

