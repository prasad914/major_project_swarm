from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription,TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import os,numpy as np
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition, LaunchConfigurationEquals

def generate_launch_description():
    pkg_sim_world = get_package_share_directory('swarm_world')
    pkg_sim_bot = get_package_share_directory('urdf_description')

    bot_aruco_ids = LaunchConfiguration('bot_aruco_ids', default=str([1]))
    arena_aruco_ids = LaunchConfiguration('arena_aruco_ids', default="[8, 10, 12, 4]")
    debug_sim = LaunchConfiguration('debug_sim', default='False')
    use_cam_no = LaunchConfiguration('use_cam_no', default='True') 
    cam_no = LaunchConfiguration('cam_no', default='3')
    cam_loc = LaunchConfiguration('cam_loc', default='/dev/video0')
    size_pxl = LaunchConfiguration('size_pxl', default='600')
    size_mm = LaunchConfiguration('size_mm', default='2200')
    max_rpm = LaunchConfiguration('max_rpm', default='40.')
    wheel_radius = LaunchConfiguration('wheel_radius', default='22.5')
    wheel_separation = LaunchConfiguration('wheel_separation', default='84.')
    maze_params = LaunchConfiguration('maze_params', default="[8,8,1,20]")
    num_of_police = LaunchConfiguration('num_of_police', default='1')
    num_of_robber = LaunchConfiguration('num_of_robber', default="0")
    gui = LaunchConfiguration('gui', default="False")
    maze_state_condition = IfCondition(LaunchConfiguration('maze_state', default=0))
    premapped = LaunchConfiguration('premapped', default=0)
    ping_sec = LaunchConfiguration('ping_sec', default=15)
    click_spawn = LaunchConfiguration('click_spawn', default=0)
    save_video = LaunchConfiguration('save_video', default='False')
    debug_condition = IfCondition(LaunchConfiguration('debug_condition', default=1))


    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sim_world, 'launch', 'world.launch.py'),
        ),
        launch_arguments={'gui': gui,
                             }.items(),
                             condition = debug_condition
    )

    spawn_bot=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sim_bot, 'launch', 'swarm.launch.py')),
            launch_arguments={'bot_aruco_ids': bot_aruco_ids,
                              'maze_params':maze_params,
                             }.items(),
                             condition = debug_condition
    )   
    controller=IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sim_bot, 'launch', 'control.launch.py')),
            launch_arguments={'bot_aruco_id': bot_aruco_ids,
                              'arena_aruco_ids':arena_aruco_ids,
                              'debug_sim':debug_sim,
                              'use_cam_no':use_cam_no,
                              'cam_no':cam_no,
                              'cam_loc':cam_loc,
                              'size_pxl':size_pxl,
                              'size_mm':size_mm,
                              'max_rpm':max_rpm,
                              'wheel_radius':wheel_radius,
                              'wheel_separation':wheel_separation,
                              'maze_params':maze_params,  
                              'num_of_police': num_of_police,
                              'num_of_robber': num_of_robber,
                              'premapped':premapped,
                              'ping_sec':ping_sec,
                              'click_spawn':click_spawn,
                              'save_video':save_video,

                              }.items()
    )

    maze_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sim_bot, 'launch', 'maze_spawn.launch.py')),
            launch_arguments={
                            'maze_params':maze_params,
                            

                              }.items(),
                              condition = debug_condition
                             
    )
    
    return LaunchDescription([
        world,
        spawn_bot,
        controller,
        maze_launch,
       
        ])


