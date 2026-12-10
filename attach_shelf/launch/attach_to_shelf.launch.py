import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import (Node, SetParameter)
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    obstacle_arg = DeclareLaunchArgument(
        'obstacle',
        default_value='0.5',
        description='Distance to the obstacle in meters'
    )

    degrees_arg = DeclareLaunchArgument(
        'degrees',
        default_value='-90',
        description='Rotation angle in degrees'
    )

    final_approach_arg = DeclareLaunchArgument(
        'final_approach',
        default_value='false',
        description='Enable or disable final approach'
    )

    # Final approach service server
    approach_service = Node(
        package='attach_shelf',
        executable='approach_service_server',
        name='approach_service_server',
        output='screen',
    )

    # Pre-approach node
    pre_approach = Node(
        package='attach_shelf',
        executable='pre_approach_v2',
        name='pre_approach',
        output='screen',
        parameters=[{
            'obstacle': LaunchConfiguration('obstacle'),
            'degrees': LaunchConfiguration('degrees'),
            'final_approach': LaunchConfiguration('final_approach'),
        }]
    )

    rviz_config = os.path.join(
        get_package_share_directory('attach_shelf'),
        'config',
        'pre_approach.rviz'
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )

    return LaunchDescription([
        obstacle_arg,
        degrees_arg,
        final_approach_arg,
        SetParameter(name="use_sim_time", value=True),
        approach_service,
        pre_approach,
        rviz
    ])