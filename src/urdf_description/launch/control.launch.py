from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    bot_aruco_ids = LaunchConfiguration('bot_aruco_id', default="[1, 2, 3, 9]")
    arena_aruco_ids = LaunchConfiguration('arena_aruco_ids', default="[8, 10, 12, 4]")
    debug_sim = LaunchConfiguration('debug_sim', default='True')
    use_cam_no = LaunchConfiguration('use_cam_no', default='false')
    cam_no = LaunchConfiguration('cam_no', default='0')
    cam_loc = LaunchConfiguration('cam_loc', default='/dev/video0')
    size_pxl = LaunchConfiguration('size_pxl', default='500')
    size_mm = LaunchConfiguration('size_mm', default='2200')
    max_rpm = LaunchConfiguration('max_rpm', default='60')
    wheel_radius = LaunchConfiguration('wheel_radius', default='22')
    wheel_separation = LaunchConfiguration('wheel_separation', default='100')
    maze_params = LaunchConfiguration('maze_params', default="[10,10,1,20]")
    num_of_police = LaunchConfiguration('num_of_police', default='3')
    num_of_robber = LaunchConfiguration('num_of_robber', default="1")
    premapped = LaunchConfiguration('premapped', default=0)
    ping_sec = LaunchConfiguration('ping_sec', default=5)
    click_spawn = LaunchConfiguration('click_spawn', default=0)
    save_video = LaunchConfiguration('save_video', default='False')



    


    def launch_setup(context, *args, **kwargs):
        bot_ids = eval(bot_aruco_ids.perform(context))
        actions = []
        
        for i, aruco_id in enumerate(bot_ids):
            control = Node(
                package='major_controller',
                namespace=f"controller{int(aruco_id)}",
                executable="control_node",
                parameters=[{
                    'idx': i,
                    'aruco_id': aruco_id,
                    'debug_sim': debug_sim,
                    'max_rpm': max_rpm,
                    'wheel_radius': wheel_radius,
                    'wheel_separation': wheel_separation,
                    'maze_params':maze_params,
                }]
            )
            actions.append(control)
        
        movement=Node(
            package='major_controller',
            executable='movement',
            parameters=[{
                'bot_aruco_ids': bot_aruco_ids,
                'maze_params':maze_params,  
                'num_of_police': num_of_police,
                'num_of_robber': num_of_robber,
                'premapped':premapped,
                'ping_sec':ping_sec,
                'click_spawn':click_spawn,
            }]
        )
        actions.append(movement)

        cam = Node(
            package='major_controller',
            namespace='feedback',
            executable='camera_node',
            parameters=[{
                'bot_aruco_ids': bot_aruco_ids,
                'arena_aruco_ids': arena_aruco_ids,
                'debug_sim': debug_sim,
                'use_cam_no': use_cam_no,
                'cam_no': cam_no,
                'cam_loc': cam_loc,
                'size_pxl': size_pxl,
                'size_mm': size_mm,
                'maze_params':maze_params,
                'num_of_police': num_of_police,
                'num_of_robber': num_of_robber,
                'click_spawn':click_spawn,
                'save_video':save_video,
                
            }]
        )
        actions.append(cam)
        # actions.append(movement)

        return actions

    return LaunchDescription([
        OpaqueFunction(function=launch_setup)
    ])
