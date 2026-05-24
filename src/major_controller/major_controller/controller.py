#! /usr/bin/env python3
import rclpy , math, numpy as np
from rclpy.node import Node
import rclpy.time
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist, Pose2D
from nav_msgs.msg import Odometry
from deff_wheel.msg import DeffWheelRPS
from multi_bot_interfaces.msg import MultiBotPose
from multi_bot_interfaces.srv import DetailedPathService
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import cv2
import time

import matplotlib.pyplot as plt

class MedianFilter():
    def __init__(self, window_size):
        self.window_size = window_size
        self.data = np.zeros((window_size))
        self.index = 0

    def update(self, new_data):
        # Update the circular buffer with new data
        self.data[self.index] = new_data
        self.index = (self.index + 1) % self.window_size
        median=np.median(self.data)  
        return median

class BOTController(Node):
    def __init__(self):
        super().__init__('Controller')

        self.declare_parameters(
            namespace='',
            parameters=[
                ('idx', rclpy.Parameter.Type.INTEGER),
                ('aruco_id', rclpy.Parameter.Type.INTEGER),
                ('debug_sim', False),
                ('max_rpm', 30.),
                ('wheel_radius', 22.),
                ('wheel_sepration', 90.),
                ('maze_params', [10,10,0,0])
            ]
        )

        maze_params=self.get_parameter("maze_params").value
        cols,rows,seed=maze_params[0:3]
        np.random.seed(seed)
        increment=0.2825000000000000*1000
        start_x=-1.0000000000000000*1000
        start_y=1.00500000000000000*1000
        org_x=start_x
        org_y=start_y
        
        # increment=0
        
        self.coordinates = {}
        counter=0
        # rows=self.maze_params[0]
        # cols=self.maze_params[1]
        for i in range(rows):
            for j in range(cols):
                self.coordinates[str(counter)]=[start_x,start_y]
                start_x+=increment
                
                counter+=1
            start_y-=increment
            start_x=org_x
        
        # self.coordinates={
        #     "0": [-963.4166666666666, 987.25],
        #     "1": [-754.4166666666666, 982.6666666666666],
        #     "2": [-526.1666666666666, 985.4166666666666],
        #     "3": [-316.25, 987.25],
        #     "4": [-100.83333333333333, 990.0],
        #     "5": [111.83333333333333, 988.1666666666666],
        #     "6": [318.0833333333333, 988.1666666666666],
        #     "7": [535.3333333333334, 982.6666666666666],
        #     "8": [765.4166666666666, 984.5],
        #     "9": [974.4166666666666, 986.3333333333334],
        #     "10" : [-966.1666666666666, 770.0],
        #     "11" : [-752.5833333333334, 769.0833333333334],
        #     "12" : [-538.0833333333334, 763.5833333333334],
        #     "13" : [-321.75, 763.5833333333334],
        #     "14" : [-102.66666666666667, 765.4166666666666],
        #     "15" : [114.58333333333333, 772.75],
        #     "16" : [328.1666666666667, 770.0],
        #     "17" : [547.25, 773.6666666666666],
        #     "18" : [764.5, 774.5833333333334],
        #     "19" : [993.6666666666666, 779.1666666666666],
        #     "20" : [-955.1666666666666, 553.6666666666666],
        #     "21" : [-739.75, 548.1666666666666],
        #     "22" : [-529.8333333333334, 551.8333333333334],
        #     "23" : [-323.5833333333333, 557.3333333333334],
        #     "24" : [-114.58333333333333, 549.0833333333334],
        #     "25" : [97.16666666666667, 548.1666666666666],
        #     "26" : [339.1666666666667, 557.3333333333334],
        #     "27" : [538.0833333333334, 556.4166666666666],
        #     "28" : [754.4166666666666, 558.25],
        #     "29" : [961.5833333333334, 564.6666666666666],
        #     "30" : [-955.1666666666666, 332.75],
        #     "31" : [-734.25, 331.8333333333333],
        #     "32" : [-529.8333333333334, 330.0],
        #     "33" : [-317.1666666666667, 330.0],
        #     "34" : [-106.33333333333333, 336.4166666666667],
        #     "35" : [99.0, 339.1666666666667],
        #     "36" : [314.4166666666667, 344.6666666666667],
        #     "37" : [539.0, 345.5833333333333],
        #     "38" : [749.8333333333334, 342.8333333333333],
        #     "39" : [971.6666666666666, 346.5],
        #     "40" : [-960.6666666666666, 119.16666666666667],
        #     "41" : [-738.8333333333334, 117.33333333333333],
        #     "42" : [-539.0, 114.58333333333333],
        #     "43" : [-330.0, 120.08333333333333],
        #     "44" : [-111.83333333333333, 122.83333333333333],
        #     "45" : [90.75, 121.0],
        #     "46" : [319.0, 121.0],
        #     "47" : [534.4166666666666, 123.75],
        #     "48" : [759.9166666666666, 131.08333333333334],
        #     "49" : [974.4166666666666, 124.66666666666667],
        #     "50" : [-962.5, -92.58333333333333],
        #     "51" : [-748.0, -96.25],
        #     "52" : [-536.25, -95.33333333333333],
        #     "53" : [-335.5, -101.75],
        #     "54" : [-131.08333333333334, -89.83333333333333],
        #     "55" : [89.83333333333333, -88.0],
        #     "56" : [317.1666666666667, -87.08333333333333],
        #     "57" : [531.6666666666666, -90.75],
        #     "58" : [764.5, -84.33333333333333],
        #     "59" : [964.3333333333334, -91.66666666666667],
        #     "60" : [-967.0833333333334, -310.75],
        #     "61" : [-753.5, -308.9166666666667],
        #     "62" : [-539.9166666666666, -308.0],
        #     "63" : [-328.1666666666667, -306.1666666666667],
        #     "64" : [-116.41666666666667, -305.25],
        #     "65" : [107.25, -307.0833333333333],
        #     "66" : [317.1666666666667, -306.1666666666667],
        #     "67" : [526.1666666666666, -300.6666666666667],
        #     "68" : [757.1666666666666, -301.5833333333333],
        #     "69" : [961.5833333333334, -315.3333333333333],
        #     "70" : [-963.4166666666666, -535.3333333333334],
        #     "71" : [-758.0833333333334, -524.3333333333334],
        #     "72" : [-538.0833333333334, -522.5],
        #     "73" : [-319.0, -527.0833333333334],
        #     "74" : [-110.91666666666667, -522.5],
        #     "75" : [102.66666666666667, -528.9166666666666],
        #     "76" : [319.0, -517.9166666666666],
        #     "77" : [545.4166666666666, -519.75],
        #     "78" : [766.3333333333334, -518.8333333333334],
        #     "79" : [995.5, -524.3333333333334],
        #     "80" : [-974.4166666666666, -751.6666666666666],
        #     "81" : [-754.4166666666666, -746.1666666666666],
        #     "82" : [-529.8333333333334, -741.5833333333334],
        #     "83" : [-319.0, -746.1666666666666],
        #     "84" : [-103.58333333333333, -739.75],
        #     "85" : [117.33333333333333, -743.4166666666666],
        #     "86" : [330.0, -755.3333333333334],
        #     "87" : [552.75, -753.5],
        #     "88" : [766.3333333333334, -751.6666666666666],
        #     "89" : [979.0, -748.0],
        #     "90" : [-983.5833333333334, -970.75],
        #     "91" : [-759.9166666666666, -969.8333333333334],
        #     "92" : [-533.5, -956.0833333333334],
        #     "93" : [-320.8333333333333, -964.3333333333334],
        #     "94" : [-104.5, -960.6666666666666],
        #     "95" : [109.08333333333333, -958.8333333333334],
        #     "96" : [330.9166666666667, -966.1666666666666],
        #     "97" : [540.8333333333334, -969.8333333333334],
        #     "98" : [766.3333333333334, -974.4166666666666],
        #     "99" : [969.8333333333334, -973.5],
        #     }

            
        qos_profile_nessesory = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE, #latest messages, everything must reach
            durability=DurabilityPolicy.VOLATILE, #new subcribers dosen't get previous messages
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        qos_profile_fast = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, #latest messages, everything may not reach
            durability=DurabilityPolicy.VOLATILE, #new subcribers dosen't get previous messages
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.idx = self.get_parameter('idx').value
        self.aruco_id = self.get_parameter('aruco_id').value
        self.debug_sim = self.get_parameter('debug_sim').value
        self.max_rps = 2*np.pi*self.get_parameter('max_rpm').value/60
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.wheel_sepration = self.get_parameter('wheel_sepration').value
        self.wheel_sepration=self.wheel_sepration/2
        self.starttime=time.time()
        
        self.gradual_start=False
        self.gradual_start_time=0
        self.gradual_maxtime=2

        #time calculation variables
        self.max_liner_velocity_org = self.wheel_radius*self.max_rps
        self.max_liner_velocity = self.wheel_radius*self.max_rps
        self.max_liner_velocity_temp = self.wheel_radius*self.max_rps
        #time calculation variables
        self.max_angular_velocity = self.max_liner_velocity/self.wheel_sepration
        self.max_angular_velocity=self.max_angular_velocity
        # self.mm_m = lambda x: x/1000
        
        #Ros Setups
        self.bot_vel_pub = self.create_publisher(Twist,f'/bot{self.aruco_id}/cmd_vel',10)
        # self.bot_odem_pub = self.create_publisher(Odometry,f'/bot{self.aruco_id}/odem',10)
        self.bot_ready = self.create_publisher(String,f'/bot/state',10)
        self.aligment_publisher = self.create_publisher(String,f'/bot/alignment_state',10)
        self.kill_node_sub=self.create_subscription(String,f'/destroy',self.kill_node,10)

        self.align_flag = False
        


        self.feedback_camera = self.create_subscription(MultiBotPose,'/bots/pose',self.camera_callback,qos_profile_fast)
        
        self.feedback_encoder = self.create_subscription(Pose2D,f'/bot{self.aruco_id}/encoder_data',self.encoder_callback,qos_profile_fast)



        self.motion_planner = self.create_subscription(String, f'/bot{self.aruco_id}/movement',self.check_motion,1)
        # self.path_cli = self.create_client(DetailedPathService, '/path')

        #Ros variable
        self.bot_vel = Twist()
        # self.bot_odem_pos = Pose()
        # self.bot_odem_vel = Twist()
        self.bot_state=String()
        
        # self.bot_odem = Odometry()

        self.start_motion = False
        self.motion_x,self.motion_y,self.motion_Θ = None, None, None

        # self.path_cli_req = DetailedPathService.Request()
        # self.path_cli_req.idx = self.idx

        # self.bot_odem.header.frame_id="world_frame"
        # self.bot_odem.child_frame_id=f"/bot{self.aruco_id}/base_link"

        # #Initializations
        # self.bot_odem_pos.position.z = 0.
        # self.bot_odem_pos.orientation.x = 0.
        # self.bot_odem_pos.orientation.y = 0.

        # self.bot_odem_vel.linear.z = 0.
        # self.bot_odem_vel.angular.x = 0.
        # self.bot_odem_vel.angular.y = 0.

        self.bot_vel.linear.x = 0.
        self.bot_vel.linear.y = 0.
        self.bot_vel.linear.z = 0.
        
        self.bot_vel.angular.x = 0.
        self.bot_vel.angular.y = 0.
        self.bot_vel.angular.z = 0.

        #encoder callback intialization
        self.initial_flag=True
        self.previous_time=0
        self.win_size=20
        self.median_filter_l=MedianFilter(window_size=self.win_size)
        self.median_filter_r=MedianFilter(window_size=self.win_size)
        

        self.J_for = np.array([
            [self.wheel_radius, self.wheel_radius],
            [0., 0.],
            [-self.wheel_radius/self.wheel_sepration, self.wheel_radius/self.wheel_sepration],
        ])/2 #Forward Kinematic equation of robot 

        self.r_forw = lambda theta: np.array([
            [np.cos(theta), -np.sin(theta), 0],
            [np.sin(theta),  np.cos(theta), 0],
            [0,              0,             1],
        ]) #u, v, r -> x_dot, y_dot, 𝜓_dot

        self.r_inv = lambda theta: np.array([
            [ np.cos(theta),  np.sin(theta), 0],
            [-np.sin(theta),  np.cos(theta), 0],
            [ 0,              0,             1],
        ]) #x_dot, y_dot, 𝜓_dot -> u, v, r

        self.wheel_rps = np.array([
            [0],
            [0],
        ])

        #Bot parameters
        self.pos = np.array([
            [0.],
            [0.],
            [0.],
        ])

        self.pos_dot = np.array([
            [0.],
            [0.],
            [0.],
        ])

        #Tuning prameters
        
        self.angular_speed_limiter = np.pi/4 #rad
        self.linear_speed_limiter = 100 #mm
        self.distance = 0 #mm
        if not self.debug_sim:
            self.angle_pid = PID(0.275, 0.00, 0.00)
            self.point_error = 30 #mm
            self.angle_error = np.pi/20 #rad
        else:
            self.angle_pid = PID(1.6, 0.00, 0.00)
            self.point_error = 20 #mm
            self.angle_error = np.pi/26 #rad


    
        

        #Variables declaration
        self.path = None #each point location in the coordinate system
        self.cumulative_distance = None #Distance covered at to reach point
        self.cumulative_time = None #Time required to reach each point
        self.path_vel = None #Time required to reach each point
        self.previous_encoder_update_time = None #encoder time
        self.path_start_time = None #path start time
        self.future = []
        # self.serviceCalled = False
        
        self.initial_set = False #check bot location initially
        self.isPathSet = False #To check if path is assigned
        self.path_size = None

        # To move to start of the path
        self.isOnPath = False 
        self.init_path_aligned = False
        self.init_path_done = False

        #NOTE:NOT Finished Yet
        self.path_delays = None

        self.allBotLocation = None
        self.anti_collide = 80*2 
        self.limit_val=1

        # wait for server connection
        # while not self.path_cli.wait_for_service(timeout_sec=1.0):
        #     self.get_logger().info('service not available, waiting again...')




    # def serviceCall(self):
    #     self.serviceCalled = True
    #     self.future.append(self.path_cli.call_async(self.path_cli_req)) #get path
    
    # def serviceResponceCallback(self, future):
    #     path_return = future.result()

        #set all path variables
        # self.serviceCalled = False
        self.isPathSet = True
        self.isOnPath = False
        self.init_path_aligned = False
        self.init_path_done = False
        # self.path = list(map(lambda x: x.point, path_return.path))
        # self.path_size = len(self.path)
        # self.cumulative_distance = path_return.cumulative_distance
        self.cumulative_time = []
        self.path_vel = []


        self.path_point_index = 0

        self.future = []
        
        
        
        #temp
        self.vels = []
        

    def kill_node(self,msg):
        self.bot_vel.linear.x = 0.
        self.bot_vel.angular.z = 0.
        for i in range(5):
            self.bot_vel_pub.publish(self.bot_vel)
        self.destroy_node()

    def camera_callback(self, msg:MultiBotPose):
        self.allBotLocation = msg.bots
        pos = self.allBotLocation[self.idx] #get and set current location of bot
        self.pos[1][0] = pos.y
        self.pos[0][0] = pos.x
        self.pos[2][0] = pos.theta
        # print(self.pos[0][0],self.pos[0][0])
        # print(self.motion_x,self.motion_y)

        if not self.initial_set:# check bot location wrt to fixed frame
            self.initial_set = True

        # #check for path and only start drawing even if its in the starting
        if self.start_motion:

            # if self.debug_sim:
            if not self.isOnPath:
                # self.get_logger().info(str(self.motion_x)+" "+str(self.motion_y))

                self.reach_start(self.motion_x,self.motion_y,self.motion_Θ)
            
        
        if self.isOnPath:
            self.align_flag=False
            self.start_motion=False
            self.isOnPath=False
            self.init_path_aligned=False
            self.init_path_done=False

        if self.start_motion==False:
            if time.time()-self.starttime>0.1:
                self.bot_vel.linear.x = 0.
                self.bot_vel.angular.z = 0.
                self.bot_vel_pub.publish(self.bot_vel)
                self.starttime=time.time()
                self.bot_state=String()
                self.bot_state.data=str(self.aruco_id)
                self.bot_ready.publish(self.bot_state)
        
        

        # else:
        #     if not self.serviceCalled:
        #         self.serviceCall()

    def encoder_callback(self, msg:Pose2D):
        if self.start_motion:
            # self.get_logger().info('encoder started')
            # header = msg.theta
            current_time = 0 if msg.theta < 0 else msg.theta
            wheel_l = msg.x
            wheel_r = msg.y

            if self.initial_flag:
                self.previous_time=current_time
                self.initial_flag=False

            dt=current_time-self.previous_time
            self.previous_time=current_time

            wheel_l=self.median_filter_l.update(wheel_l)
            wheel_r=self.median_filter_r.update(wheel_r)
            self.wheel_rps[0][0] = wheel_r
            self.wheel_rps[1][0] = wheel_l
            

            
            # self.wheel_rps = self.moving_avg.update(self.wheel_rps)
            # self.wheel_rps=self.median_filter.update(self.wheel_rps)

            # self.wheel_rps[np.abs(self.wheel_rps)<0.09] = 0.

            # msg.x = self.wheel_rps[1][0]
            # msg.y = self.wheel_rps[0][0]
            # self.encoder_subscriber_filtered.publish(msg)

            # print(self.wheel_rps.reshape((-1,)))

            bot_vel = self.J_for@self.wheel_rps

            self.pos += dt*self.r_forw(self.pos[2][0])@bot_vel

            
        # print(self.pos[0][0],self.pos[0][0])
        # print(self.motion_x,self.motion_y)

            if not self.initial_set:# check bot location wrt to fixed frame
                self.initial_set = True

            # #check for path and only start drawing even if its in the starting
                # if self.debug_sim:
            if not self.isOnPath:
                self.reach_start(self.motion_x,self.motion_y,self.motion_Θ)
                
            if self.isOnPath:
                self.align_flag=False
                self.start_motion=False
                self.isOnPath=False
                self.init_path_aligned=False
                self.init_path_done=False

            if self.start_motion==False:
                if time.time()-self.starttime>1:
                    self.bot_vel.linear.x = 0.
                    self.bot_vel.angular.z = 0.
                    self.bot_vel_pub.publish(self.bot_vel)
                    self.starttime=time.time()
                    self.bot_state=String()
                    self.bot_state.data=str(self.aruco_id)
                    self.bot_ready.publish(self.bot_state)
    
    def check_motion(self, direction:String):
        # print(self.coordinates)
        if direction.data in self.coordinates:
            self.motion_x, self.motion_y = self.coordinates[direction.data]
            self.motion_Θ=0
            # print(self.motion_x,self.motion_y)
            self.gradual_start=True
            self.gradual_start_time=time.time()
            self.start_motion=True
        # self.get_logger().info()
            
        
    def reach_start(self, x,y,Θ):


        # print(current_pos_x,current_pos_y)
        # print(x,y, Θ)
        # print(pathFinished)
        # print(self.init_path_aligned)

        pathFinished, ds, dΘ, dx, dy = self.checkProxity(x, y, Θ, level=2)
        # # self.get_logger().info(str(ds)+"        "+str(dΘ))

        # if time.time()-self.gradual_start_time<self.gradual_maxtime:
        #     # self.get_logger().info(str(self.max_liner_velocity))

        #     percent=1- ((self.gradual_maxtime-(time.time()-self.gradual_start_time))/(self.gradual_maxtime))
        #     self.max_liner_velocity_temp=abs(percent)*self.max_liner_velocity_org
        #     self.max_liner_velocity=self.max_liner_velocity_temp
        # else:
        #     self.max_liner_velocity=self.max_liner_velocity_org
        
        if not self.init_path_aligned:
            # self.angle_error = np.pi/20
            pathAngle = np.arctan2(dy, dx)
            dΘ = pathAngle - self.pos[2][0]
            # self.get_logger().info(str(dΘ)+"      "+str(pathAngle)+"     "+str(self.pos[2][0]))
            dΘ = (dΘ + np.pi) % (2*np.pi) - np.pi
            
            angle_vel = self.angle_pid.update(dΘ)
            
            if abs(dΘ) < self.angle_error:
                # self.angle_error = np.pi/32
                # self.get_logger().info("Path aligned")
                self.bot_vel.linear.x = 0.
                self.bot_vel.angular.z = 0.
                self.bot_vel_pub.publish(self.bot_vel)
                # self.angle_pid.reset()
                self.init_path_aligned = True
                # if self.gradual_start:
                #     self.gradual_start=False
                #     self.gradual_start_time=time.time()
                self.reach_start(x,y,Θ)
                
                
                # print("d theta less angle error")

                return None


            self.bot_vel.linear.x = 0.
            self.bot_vel.angular.z =  np.clip(angle_vel, -self.max_angular_velocity*self.limit_val, self.max_angular_velocity*self.limit_val)
        
        elif not self.init_path_done:
            # self.get_logger().info("Moving forward")

            pathAngle = np.arctan2(dy, dx)
            dΘ = pathAngle - self.pos[2][0]
            # self.bot_vel_pub.publish(self.bot_vel)
            dΘ = (dΘ + np.pi) % (2*np.pi) - np.pi
            dt = ds/((1 if ds > self.linear_speed_limiter else 0.75)*self.max_liner_velocity)
            angle_vel = self.angle_pid.update(dΘ)

            # if abs(dΘ) > np.pi/6:
            #     ds *= -1

            if abs(ds) < self.point_error:
                # self.get_logger().info("Raeched point")/
                self.init_path_done = True
                
            # self.get_logger().info(f"{self.bot_vel.angular.z, self.max_angular_velocity}  {pow(1 - abs(self.bot_vel.angular.z/self.max_angular_velocity), 10)}")

            self.bot_vel.angular.z = np.clip(angle_vel, -self.max_angular_velocity*self.limit_val, self.max_angular_velocity*self.limit_val)
            self.bot_vel.linear.x = np.clip(pow(1 - abs(self.bot_vel.angular.z)/self.max_angular_velocity, 8)*ds/dt, -self.max_liner_velocity, self.max_liner_velocity)/1000
        
        if pathFinished:
            self.isOnPath = True
            # self.path_point_index += 1
            self.path_start_time = self.get_clock().now().nanoseconds*1e-9
            self.path_delays = 0.
   
            self.angle_pid.reset()

            self.bot_vel.linear.x = 0.
            self.bot_vel.angular.z = 0.
        
        if self.bot_vel.linear.x > 0 and not self.align_flag:
            self.align_flag = True
            self.bot_align_state=String()
            self.bot_align_state.data=str(self.aruco_id)

            self.aligment_publisher.publish(self.bot_align_state)

        self.bot_vel_pub.publish(self.bot_vel)
        # self.get_logger().info(str(ds)+"  "+str(pathFinished))

    # def reach_start(self, x,y,Θ):


    #     # print(current_pos_x,current_pos_y)
    #     # print(x,y, Θ)
    #     # print(pathFinished)
    #     # print(self.init_path_aligned)

    #     pathFinished, ds, dΘ, dx, dy = self.checkProxity(x, y, Θ, level=2)

    #     self.get_logger().info(str(ds)+"        "+str(dΘ))

       
    #     # if time.time()-self.gradual_start_time<self.gradual_maxtime:
    #     #     # self.get_logger().info(str(self.max_liner_velocity))

    #     #     percent=1- ((self.gradual_maxtime-(time.time()-self.gradual_start_time))/(self.gradual_maxtime))
    #     #     self.max_liner_velocity_temp=abs(percent)*self.max_liner_velocity_org
    #     #     self.max_liner_velocity=self.max_liner_velocity_temp
    #     # else:
    #     #     self.max_liner_velocity=self.max_liner_velocity_org
        
    #     if not self.init_path_aligned:
    #         pathAngle = np.arctan2(dy, dx)
    #         dΘ = pathAngle - self.pos[2][0]
    #         dΘ = (dΘ + np.pi) % (2*np.pi) - np.pi
            
    #         angle_vel = -self.angle_pid.update(dΘ)
            
    #         if abs(dΘ) < self.angle_error:
    #             self.init_path_aligned = True

    #             if self.gradual_start:
    #                 self.gradual_start=False
    #                 self.gradual_start_time=time.time()
    #             self.reach_start(x,y,Θ)
    #             # print("d theta less angle error")

    #             return None


    #         self.bot_vel.linear.x = 0.
    #         self.bot_vel.angular.z =  np.clip(angle_vel, -self.max_angular_velocity*self.limit_val, self.max_angular_velocity*self.limit_val)
        
    #     elif not self.init_path_done:
    #         pathAngle = np.arctan2(dy, dx)
    #         dΘ = pathAngle - self.pos[2][0]
    #         dΘ = (dΘ + np.pi) % (2*np.pi) - np.pi
    #         dt = ds/((0.75 if ds > self.linear_speed_limiter else 0.5)*self.max_liner_velocity)
    #         angle_vel = self.angle_pid.update(dΘ)

    #         # if abs(dΘ) > np.pi/6:
    #         #     ds *= -1

    #         if abs(ds) < self.point_error:
    #             self.init_path_done = True
    #         if abs(ds) < self.point_error*2:
    #             speed_mult=1-abs(ds-self.point_error*2)/self.point_error*2
    #             self.get_logger().info(str(speed_mult))
    #         else:
    #             speed_mult=1
                
                
            
    #         self.bot_vel.angular.z = -np.clip(angle_vel, -self.max_angular_velocity*self.limit_val, self.max_angular_velocity*self.limit_val)
    #         self.bot_vel.linear.x = speed_mult*(1 - abs(self.bot_vel.angular.z)/self.max_angular_velocity)**10*np.clip(ds/dt, -self.max_liner_velocity, self.max_liner_velocity)/1000
        
    #     if pathFinished:
    #         self.isOnPath = True
    #         # self.path_point_index += 1
    #         self.path_start_time = self.get_clock().now().nanoseconds*1e-9
    #         self.path_delays = 0.
   
    #         self.angle_pid.reset()

    #         self.bot_vel.linear.x = 0.
    #         self.bot_vel.angular.z = 0.
        
    #     if self.bot_vel.linear.x > 0 and not self.align_flag:
    #         self.align_flag = True
    #         self.bot_align_state=String()
    #         self.bot_align_state.data=str(self.aruco_id)

    #         self.aligment_publisher.publish(self.bot_align_state)

    #     self.bot_vel_pub.publish(self.bot_vel)
    #     # self.get_logger().info(str(ds)+"  "+str(pathFinished))

      
    def checkDistance(self, x, y, Θ, use_extended=False):
        dx = x - self.pos[0][0]
        dy = y - self.pos[1][0]
        ds = math.sqrt(dx*dx + dy*dy)

        if use_extended:
            dΘ = self.extended_line_angle(x, y, Θ) - self.pos[2][0]
        else:
            dΘ = Θ - self.pos[2][0]
        dΘ = (dΘ + np.pi) % (2*np.pi) - np.pi

        return ds, dΘ, dx, dy

    def checkProxity(self, x, y, Θ, ignore_Θ=True, level=1, use_extended=False):
        ds, dΘ, dx, dy = self.checkDistance(x, y, Θ, use_extended=use_extended)
        return (ds < self.point_error*level and  ((abs(dΘ) < self.angle_error*level) or ignore_Θ)), ds, dΘ, dx, dy

    def extended_line_angle(self, x, y, Θ):
        n_Θ = np.arctan2(y+self.distance*np.sin(Θ) - self.pos[1][0], x+self.distance*np.cos(Θ) - self.pos[0][0])
        return n_Θ

class PID:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.pre_error = 0
        self.accu_error = 0

    def update(self, error):

        self.accu_error += error
        derror = self.pre_error - error

        return self.kp*error + self.ki*self.accu_error + self.kd*derror
    
    def reset(self):

        self.pre_error = 0
        self.accu_error = 0


def main(args=None):
    rclpy.init(args=args)
    controller = BOTController()

    while rclpy.ok():
        rclpy.spin_once(controller)

        # for future in controller.future:
        #     if future.done():
        #         controller.serviceResponceCallback(future)

    controller.destroy_node()
    print()
    rclpy.shutdown()

if __name__ == '__main__':
    main()