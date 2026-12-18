from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='amr_ui',
            executable='nav_gui',
            name='amr_gui_node',
            output='screen'
        ),
        Node(
            package='amr_ui',
            executable='continuous_motion',
            name='mission_engine',
            output='screen'
        )
    ])