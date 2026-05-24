import launch
import os
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration, Command
import launch_ros

def generate_launch_description():

    pkg_share = get_package_share_directory('urdf_description')
    default_model_path = os.path.join(pkg_share, 'urdf/maze.urdf')
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': Command(['xacro ', LaunchConfiguration('maze_model')])}]
    )
    
    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher'
    )

    spawn_entity = launch_ros.actions.Node(
    package='gazebo_ros',
    executable='spawn_entity.py',
    arguments=['-entity', 'maze', '-topic', 'robot_description'],
    output='screen'
    )

    

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(name='maze_model', default_value=default_model_path,
                                            description='Absolute path to robot urdf file'),
        # launch.actions.ExecuteProcess(cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so'], output='screen'),
        
        TimerAction(
            period=1.0,  # Delay in seconds
            actions=[joint_state_publisher_node]
        ),
        TimerAction(
            period=2.0,  # Delay in seconds
            actions=[robot_state_publisher_node]
        ),
        TimerAction(
            period=4.0,  # Delay in seconds
            actions=[spawn_entity]
        ),
        
        
    ])