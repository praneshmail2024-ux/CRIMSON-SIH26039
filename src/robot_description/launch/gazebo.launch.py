from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg_share = get_package_share_directory('robot_description')
    urdf_file = os.path.join(pkg_share, 'urdf', 'team007.urdf')
    
    # 1. Define the path to your world file
    # Change 'my_world.world' to your actual file name
    world_path = os.path.join(pkg_share, 'worlds', 'indoor.world')

    return LaunchDescription([

        # Start Gazebo with the world file
        ExecuteProcess(
            cmd=[
                'gazebo',
                '--verbose',
                world_path, # <--- Added the world path here
                '-s', 'libgazebo_ros_init.so',
                '-s', 'libgazebo_ros_factory.so'
            ],
            output='screen'
        ),

        # Robot state publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': open(urdf_file).read(),
                'use_sim_time': True
            }]
        ),

        # Spawn robot
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-entity', 'team007',
                '-file', urdf_file,
                # Optional: Add x, y, z to avoid spawning inside an object in your world
                '-x', '0.0',
                '-y', '0.0',
                '-z', '0.1'
            ],
            output='screen'
        )
    ])