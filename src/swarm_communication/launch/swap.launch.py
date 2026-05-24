import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration

def generate_launch_description():

    return LaunchDescription([
        Node(
            package='swarm_communication',
            executable='swarm_starter',
            output='screen',
        ),
        Node(
            package='swarm_communication',
            executable='vid_subscriber',
            output='screen',
        ),
    ])
