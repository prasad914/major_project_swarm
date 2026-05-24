import launch
import os
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    urdf_description_share_dir = get_package_share_directory('urdf_description')
    maze_params = LaunchConfiguration('maze_params', default="[10,10,1,20]")

    maze_generator_path = os.path.join(
        urdf_description_share_dir,
        'launch',
        'maze_generator.py'
    )

    maze_launch_file = os.path.join(
        urdf_description_share_dir,
        'launch',
        'maze.launch.py'
    )

    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(maze_launch_file)
        ),
        ExecuteProcess(
            cmd=[
                'python3', maze_generator_path, maze_params,
            ],
            output='screen'
        ),
    ])
