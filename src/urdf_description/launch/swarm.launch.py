import os
import xacro,numpy as np
from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution,LaunchConfiguration
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.actions import OpaqueFunction
import numpy as np

def generate_launch_description():
        share_dir = get_package_share_directory('urdf_description')

        def launch_setup(context, *args, **kwargs):
            bot_aruco_id = LaunchConfiguration('bot_aruco_ids')
            maze_params = LaunchConfiguration('maze_params')
            bot_ids = eval(bot_aruco_id.perform(context))
            actions_spawn = []
            actions_description = []
            maze_params = eval(maze_params.perform(context))
            cols,rows,seed=maze_params[0:3]
            np.random.seed(seed)
            
            
            increment=0.2825000000000000
            start_x=-1.0000000000000000
            start_y=1.00500000000000000
            org_x=start_x 
            org_y=start_y
            pos = []
            for i in range(rows):
                for j in range(cols):
                    pos.append([start_x,start_y])
                    start_x+=increment
                start_y-=increment
                start_x=org_x
            
            for i, aruco_id in enumerate(bot_ids):
                
                index=np.random.choice(range(len(pos)))
                x,y=pos.pop(index)

                bot_name = 'bot'+ str(aruco_id)
                xacro_file = os.path.join(share_dir,'urdf','urdf'+'.xacro')
                xacro_args = {
                'bot_name': bot_name }

                robot_description_config = xacro.process_file(xacro_file,mappings=xacro_args)
                robot = robot_description_config.toxml()

                robot_state_publisher_node = Node(
                    package='robot_state_publisher',
                    executable='robot_state_publisher',
                    name='robot_state_publisher',
                    namespace=bot_name,
                    parameters=[
                        {'robot_description': robot, 'use_sim_time': True}
                    ]
                )
                actions_description.append(robot_state_publisher_node)
                # Spawn Urdf
                urdf_spawn_node = Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    namespace=bot_name,
                arguments=['-entity', bot_name, '-topic', 'robot_description', '-x', str(x), '-y', str(y), '-z', '0.05', '-Y', '0.0'],
                output='screen'

                )
                actions_spawn.append(urdf_spawn_node)

            return actions_spawn + actions_description

        return LaunchDescription([
            OpaqueFunction(function=launch_setup)
        ])
