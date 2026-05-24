import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_models_dir = get_package_share_directory('swarm_world')

    gui = LaunchConfiguration('gui', default='true')


    gazebo_models_path = os.path.join(pkg_models_dir, 'models')
    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] += f":{gazebo_models_path}"
    else:
        os.environ['GAZEBO_MODEL_PATH'] = gazebo_models_path

    world_path = os.path.join(pkg_models_dir, 'worlds', 'gazebo.world')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value = world_path, 
        description='SDF world file'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py'),
        ),
        launch_arguments={
            'pause': 'false',
            'gui': gui
        }.items()
    )    

    return LaunchDescription([
        world_arg,
        gazebo
    ])
