#! /usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Pose2D
from multi_bot_interfaces.msg import MultiBotPose
import cv2
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import numpy as np
import colorsys
from std_msgs.msg import Bool
import numpy as np
from numpy.random import choice
from std_msgs.msg import Bool, String
import time
import os

def process_images(images, width, height):
    processed_images = []
    for image in images:
        resized_image = cv2.resize(image, (width, height))
        if len(resized_image.shape) == 2:  # grayscale
            resized_image = cv2.cvtColor(resized_image, cv2.COLOR_GRAY2BGR)
        if resized_image.max() > 255 or resized_image.min() < 0:
            resized_image = cv2.normalize(resized_image, None, 0, 255, cv2.NORM_MINMAX)
        resized_image = cv2.convertScaleAbs(resized_image)
        processed_images.append(resized_image)
    combined_image = cv2.hconcat(processed_images)
    
    return combined_image

class Cell:
    def __init__(self, x, y):
        self.x, self.y = x, y  
        self.walls = {'top': True, 'right': True, 'bottom': True, 'left': True}  
        self.visited = False  
        self.state = None

    def check_cell(self, x, y, cols, rows, grid_cells):
        find_index = lambda x, y: x + y * cols
        if x < 0 or x >= cols or y < 0 or y >= rows:
            return False
        return grid_cells[find_index(x, y)]

    def check_neighbors(self, cols, rows, grid_cells):
        neighbors = []
        directions = [
            (self.x, self.y - 1),  
            (self.x + 1, self.y),  
            (self.x, self.y + 1), 
            (self.x - 1, self.y)   
        ]
        for dx, dy in directions:
            neighbor = self.check_cell(dx, dy, cols, rows, grid_cells)
            if neighbor and not neighbor.visited:
                neighbors.append(neighbor)
        return choice(neighbors) if neighbors else None

def remove_walls(current, next):
    dx = current.x - next.x
    if dx == 1:
        current.walls['left'] = False
        next.walls['right'] = False
    elif dx == -1:
        current.walls['right'] = False
        next.walls['left'] = False
    dy = current.y - next.y
    if dy == 1:
        current.walls['top'] = False
        next.walls['bottom'] = False
    elif dy == -1:
        current.walls['bottom'] = False
        next.walls['top'] = False

def generate_maze_logic(grid_cells, cols, rows, loop_percent):
    current_cell = grid_cells[0]
    stack = []

    while True:
        current_cell.visited = True
        next_cell = current_cell.check_neighbors(cols, rows, grid_cells)
        if next_cell:
            next_cell.visited = True
            stack.append(current_cell)
            remove_walls(current_cell, next_cell)
            current_cell = next_cell
        elif stack:
            current_cell = stack.pop()
        else:
            break
    
    add_loops(grid_cells, cols, rows, loop_percent)

def add_loops(grid_cells, cols, rows, loop_percent):
    num_cells = cols * rows
    num_loops = int((loop_percent / 100) * num_cells)
    
    for _ in range(num_loops):
        while True:
            cell = choice(grid_cells)
            direction = choice(['top', 'right', 'bottom', 'left'])
            
            if direction == 'top' and cell.y > 0:
                neighbor = cell.check_cell(cell.x, cell.y - 1, cols, rows, grid_cells)
                if neighbor and cell.walls['top'] and neighbor.walls['bottom']:
                    cell.walls['top'] = False
                    neighbor.walls['bottom'] = False
                    break
            elif direction == 'right' and cell.x < cols - 1:
                neighbor = cell.check_cell(cell.x + 1, cell.y, cols, rows, grid_cells)
                if neighbor and cell.walls['right'] and neighbor.walls['left']:
                    cell.walls['right'] = False
                    neighbor.walls['left'] = False
                    break
            elif direction == 'bottom' and cell.y < rows - 1:
                neighbor = cell.check_cell(cell.x, cell.y + 1, cols, rows, grid_cells)
                if neighbor and cell.walls['bottom'] and neighbor.walls['top']:
                    cell.walls['bottom'] = False
                    neighbor.walls['top'] = False
                    break
            elif direction == 'left' and cell.x > 0:
                neighbor = cell.check_cell(cell.x - 1, cell.y, cols, rows, grid_cells)
                if neighbor and cell.walls['left'] and neighbor.walls['right']:
                    cell.walls['left'] = False
                    neighbor.walls['right'] = False
                    break
class Ripple:
    def __init__(self):
        self.radius=0
        self.max_radius = 200
        self.thickness = 3
        self.inital_color=[0,255,0]
        self.color=self.inital_color

    def draw_circle(self,image,location):
        img=image.copy()
        if self.radius<self.max_radius//6:
            img=cv2.circle(img,location,int(self.radius),self.color,self.thickness)
        return img
        
    def update_circle(self):
        if self.radius<self.max_radius//3:
            self.radius+=1
            mult=1
            self.color[0]=self.inital_color[0]*mult*(1-self.radius/self.max_radius)
            self.color[1]=self.inital_color[1]*mult*(1-self.radius/self.max_radius)
            self.color[2]=self.inital_color[2]*mult*(1-self.radius/self.max_radius)
            # print(self.color)


# circles=[Ripple()]
# starttime=time.time()
# while 1:
#     if time.time()-starttime>0.5:
#         starttime=time.time()
#         circles.append(Ripple())
#     new_img=img.copy()
#     for a in circles:
#         new_img=a.draw_circle(new_img,(250,250))
        
#         a.update_circle()
#     cv2.imshow('a',new_img)

    # cv2.waitKey(10)

def draw_maze(frame_rotated, grid_cells, cols, rows, img_size,color=(0,255,0)):

    
    offset = 5
    cell_size = img_size // 8 + offset//2

    for cell in grid_cells:
        x = cell.x * cell_size  - offset
        y = cell.y * cell_size  - 2*offset

        # Coordinates of the cell's corners
        top_left = (x, y)
        top_right = (x + cell_size, y)
        bottom_left = (x, y + cell_size)
        bottom_right = (x + cell_size, y + cell_size)

        # Draw walls if they exist
        if cell.walls['top']:
            cv2.line(frame_rotated, top_left, top_right, color, 3) 
        if cell.walls['right']:
            cv2.line(frame_rotated, top_right, bottom_right, color, 3)  
        if cell.walls['bottom']:
            cv2.line(frame_rotated, bottom_left, bottom_right, color, 3)
        if cell.walls['left']:
            cv2.line(frame_rotated, top_left, bottom_left, color, 3) 


    return frame_rotated

def maze_generator(maze_desc):
    cols, rows, seed, loop_percent = maze_desc  
    np.random.seed(seed)
    grid_cells = [Cell(col, row) for row in range(rows) for col in range(cols)]
    generate_maze_logic(grid_cells, cols, rows, loop_percent)
    return grid_cells

class ArUcoDetector(Node):
    def __init__(self):
        super().__init__('camera_node')
        #Configurable of different number of bots
        
        self.declare_parameters(
            namespace='',
            parameters=[
                ('bot_aruco_ids', rclpy.Parameter.Type.INTEGER_ARRAY),
                ('arena_aruco_ids', [8, 10, 12, 4]),
                ('debug_sim', True),
                ('use_cam_no',True),
                ('cam_no', 0),
                ('cam_loc', '/dev/video0'),
                ('size_pxl', 600),
                ('size_mm', 2200),
                ('maze_params', [10,10,1,20]),
                ('num_of_police', 3),
                ('num_of_robber', 1),
                ('click_spawn',0),
                ('save_video',False),
            ]
        )

        self.bot_marker_ids = self.get_parameter('bot_aruco_ids').value
        self.click_spawn=self.get_parameter("click_spawn").value
        self.arena_marker_ids = self.get_parameter('arena_aruco_ids').value
        self.debug_sim = self.get_parameter('debug_sim').value
        use_cam_no = self.get_parameter('use_cam_no').value
        self.cam_no = self.get_parameter('cam_no').value
        cam_loc = self.get_parameter('cam_loc').value
        self.size_pxl = self.get_parameter('size_pxl').value
        self.size_mm = self.get_parameter('size_mm').value
        self.maze_params=self.get_parameter("maze_params").value
        self.num_of_police=self.get_parameter("num_of_police").value
        self.num_of_robber= self.get_parameter("num_of_robber").value
        self.save_video_flag= self.get_parameter("save_video").value
        self.circles=[Ripple()]
        self.starttime=time.time()
        self.time_taken=0
        self.chor_loc=(0,0)
        self.ping_flag=False
        self.mouse_x=0
        self.mouse_y=0
        self.click_count=0
        self.num_of_player=self.num_of_police+self.num_of_robber
        increment=0.217500000000000*1000
        start_x=-0.980000000000000000*1000 + increment
        start_y=0.9750000000000000000000*1000 - increment
        org_x=start_x
        org_y=start_y
        
        # increment=0
        
        self.coordinates = {}
        counter=0
        rows=self.maze_params[0]
        cols=self.maze_params[1]
        for i in range(rows):
            for j in range(cols):
                self.coordinates[str(counter)]=[start_x,start_y]
                start_x+=increment
                
                counter+=1
            start_y-=increment
            start_x=org_x

        self.vid_bridge = CvBridge()

        self.vid_publisher = self.create_publisher(Image, '/video', 10)


        self.sim_start_time=0
        self.current_time=0

        self.start_sim=False
        self.frames=[]

        # increment=0
        
        # self.coordinates = {}
        # counter=0
        # rows=self.maze_params[0]
        # cols=self.maze_params[1]
        # for i in range(rows):
        #     for j in range(cols):
        #         self.coordinates[str(counter)]=[start_x,start_y]
        #         start_x+=increment
                
        #         counter+=1
        #     start_y-=increment
        #     start_x=org_x
        #     # increment=0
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

        if self.save_video_flag:
            if self.debug_sim:
                self.log_folder="/media/tarun/XPG SSD/Ubuntu/Data_logs/Simulation"
            else:
                self.log_folder="/media/tarun/XPG SSD/Ubuntu/Data_logs/Hardware"

            path=self.log_folder
            folder_number=0
            folder_name=str(folder_number)
            while os.path.exists(os.path.join(path,folder_name)):
                folder_number+=1
                folder_name=str(folder_number)
        #         print(folder_number)
            
            path=os.path.join(path,folder_name)

            if not os.path.exists(path):
                os.makedirs(path)
                
            self.log_folder=path
            frame_height, frame_width = [self.size_pxl,self.size_pxl*3]

            # Define the codec and create VideoWriter object
            output_file = 'video.mp4'
            
            if self.save_video_flag:
                output_file=os.path.join(self.log_folder,output_file)
                fourcc = cv2.VideoWriter_fourcc(*'mp4v')  # Codec for mp4
                fps = 30  # Frames per second
                self.out = cv2.VideoWriter(output_file, fourcc, fps, (frame_width, frame_height))



            
            folder_number=0
            folder_name=str(folder_number)
            while os.path.exists(os.path.join(self.log_folder,folder_name)):
                folder_number+=1
                folder_name=str(folder_number)
            
            self.log_folder=os.path.join(self.log_folder,folder_name)
            self.end_sim_subscriber=self.create_subscription(Bool,'/end_sim',self.end_sim,10)


        self.cols,self.rows,self.seed,self.loop_percentage=self.maze_params
        self.grid_cells=maze_generator(self.maze_params)
        

        self.mouse_position={}
        for i in range(len(self.grid_cells)):
            cell_size = self.size_pxl // 8
            min_offset=5
            lower_x=self.grid_cells[i].x*cell_size+min_offset
            upper_x=lower_x+cell_size-min_offset-min_offset

            lower_y=self.grid_cells[i].y*cell_size+min_offset
            upper_y=lower_y+cell_size-min_offset-min_offset
            self.mouse_position[i]=[lower_x,upper_x,lower_y,upper_y]
        
    

        self.live_map_flag=True
        self.cell_numbers=set()

        self.movement_subscriber=self.create_subscription(String,"/all_bot/movement",self.update_live_map,10)
        self.ping_subscriber=self.create_subscription(String,'/ping_location',self.ping_chor_location,10)
        self.bot_pos_history=np.zeros((self.size_pxl,self.size_pxl,3))

        self.get_logger().info(
            f"\n{self.bot_marker_ids}\n{self.arena_marker_ids}\n{self.debug_sim}\n{self.maze_params}\n"
        )
        
        qos_profile = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT, #latest messages, everything may not reach
                    durability=DurabilityPolicy.VOLATILE, #new subcribers dosen't get previous messages
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1
                )
        
        #lists for multi-bot details
        self.pos_publisher = self.create_publisher(MultiBotPose, f'/bots/pose', qos_profile)

        if self.click_spawn:
            self.mouse_publisher=self.create_publisher(String,f'/mouse_pos',10)
        self.start_movement_publisher=self.create_publisher(String,f'/start_movement',10)
        self.start_movement_subscriber=self.create_subscription(String,f'/start_movement',self.start_movement,10)
        self.kill_node_sub=self.create_subscription(String,f'/destroy',self.kill_node,10)


        self.title=""

        self.bot_pos_msg = []
        self.bot_color = []
        for i in range(self.num_of_police):
            self.bot_color.append((255,0,0))
        for i in range(self.num_of_robber):
            self.bot_color.append((0,0,255))
        # self.penStateSub = []
        # self.penState = []
        self.bot_loc=[None for i in self.bot_marker_ids]

        

        self.bots_msg = MultiBotPose()
        for idx, marker_id in enumerate(self.bot_marker_ids):
            self.bot_pos_msg.append(Pose2D())
            H = np.random.random()
            color = colorsys.hsv_to_rgb(H, 1, 1)
            # self.bot_color.append(list(map(lambda x: int(255*x), color)))
            # self.penState.append(False)
            # self.penStateSub.append(self.create_subscription(Bool, f"/bot{marker_id}/pen_down", self.pens_state_callback(idx),10))

        self.get_logger().info(f"{self.bot_color}")
        self.First = True #Flag to start the postion publishing if all bots are in side the arena

        # Corner aruco variables
        self.arina = [None, None, None, None]

        self.arina_count = [0, 0, 0, 0]

        self.retval = None #check if perpective trasfom is done
        self.n_values = 10 #Number of corner aruco averaging
        if not self.debug_sim:

            #camera calibration
            camera_matrix = np.array([[596.11306,   0.     , 397.79888],
                                  [0.     , 596.47486, 316.35084],
                                  [ 0.     ,   0.     ,   1.]])
            distortion_coefficients = np.array([-0.423899, 0.156123, -0.000102, -0.002991, 0.000000])
            self.mapx, self.mapy = cv2.initUndistortRectifyMap(camera_matrix,distortion_coefficients,None,None,(800,600),5)

        #aruco parameters
        self.arucoDict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.arucoParams = cv2.aruco.DetectorParameters()
        self.arucoParams.adaptiveThreshConstant = 4
        self.arucoParams.adaptiveThreshWinSizeStep = 4
        self.arucoParams.adaptiveThreshWinSizeMin = 3

        self.test_bot=[]
        self.count=0

        #Setting camera and display related variables
        if self.debug_sim:
            self.cv_bridge = CvBridge()
            self.sub = self.create_subscription(Image, "/camera/image_raw", self.image_callback, 10)
        else:
            self.cap = cv2.VideoCapture(int(self.cam_no)) #initializing camera
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 800)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 600)
            self.timer = self.create_timer(1/30, self.image_callback) #timer for sampling periodically
        
        # self.bot_pos_history = np.zeros((self.size_pxl, self.size_pxl, 1)) #Initializing black image
        self.bot_last_pos = [None for _ in self.bot_marker_ids]


        # start = 0*np.pi/3
        # stop = 6*np.pi/3 
        # x_s = [self.size_pxl*500*np.cos(t)/self.size_mm + self.size_pxl/2 for t in np.linspace(start, stop, num=2000)]
        # y_s = [self.size_pxl/2 - self.size_pxl*500*np.sin(2*t)/self.size_mm for t in np.linspace(start, stop, num=2000)]

        # for x, y in zip(x_s, y_s):
        #     cv2.circle(self.bot_pos_history, (int(x), int(y)), 2, 255, 2)
    def end_sim(self, msg):
        self.start_sim=False
        self.save_video(self.frames,self.log_folder)

    def kill_node(self,msg):
        self.cap.release()
        cv2.destroyAllWindows()
        self.destroy_node()

    def save_video(self,frames,path):
        if self.save_video_flag:
            self.get_logger().info("Generating Video")
            output_file = 'video.mp4'
            
            
            output_file=os.path.join(self.log_folder,output_file)


            # Release the VideoWriter
            self.out.release()
            self.get_logger().info("Video Generated at "+output_file )

    def get_cell_num(self,mousex,mousey):
        mouse_pos=None
        for i in self.mouse_position:
            lower_x,upper_x,lower_y,upper_y=self.mouse_position[i]
            if mousex>lower_x and mousex<upper_x and mousey>lower_y and mousey<upper_y:
                mouse_pos=i
        return mouse_pos

    def ping_chor_location(self, chor_location:String):
        chor_location=chor_location.data
        self.chor_loc=self.bot_loc[-1]
        self.ping_flag=True



    def update_live_map(self, cell_num:String):
        self.live_map=np.zeros_like(self.color_image)
        self.img_size=self.live_map.shape[0]
        self.img_size-=0 
        self.img_size=self.img_size//8
        self.cell_num=int(cell_num.data)
        self.cell_numbers.add(self.cell_num)

    def image_callback(self, img_msg=None):
        if self.debug_sim:
            cv2_image = self.cv_bridge.imgmsg_to_cv2(img_msg, desired_encoding='bgr8')
            ret = True
        else:
            ret, cv2_image = self.cap.read()
        
        if ret:
            if not self.debug_sim:
                cv2_image = cv2.remap(cv2_image, self.mapx, self.mapy, cv2.INTER_LINEAR) #camera calibration
            self.color_image=cv2_image.copy()
            
            # self.color_image=cv2.flip(self.color_image,0)

            cv2_image = cv2.cvtColor(cv2_image, cv2.COLOR_BGR2GRAY)


            if type(self.retval) == np.ndarray: #check if perspective transform matrix is defined
                cv2_image = cv2.warpPerspective(cv2_image, self.retval, (self.size_pxl, self.size_pxl), flags=cv2.INTER_LINEAR)# perspective transform
                self.color_image=cv2.warpPerspective(self.color_image, self.retval, (self.size_pxl, self.size_pxl), flags=cv2.INTER_LINEAR)

            
        

            (corners, ids, rejected) = cv2.aruco.detectMarkers(cv2_image, self.arucoDict, parameters=self.arucoParams)

            if len(corners) > 0:
                ids = ids.flatten() #making into 1d array [id1, id2,...]
                # self.get_logger().info(str(ids))
                corners = np.array(corners).reshape((-1, 4, 2)) # [[top_left (i.e. [x, y]), top_right, bottom_right, bottom_left],...]

                if type(self.retval) == np.ndarray:
                    for i, (pen_id, color, msg) in enumerate(zip(self.bot_marker_ids, self.bot_color, self.bot_pos_msg)):
                        if pen_id in ids:
                            (tl, tr, br, bl) = corners[np.where(ids == pen_id)[0][0]] #Retrives the corner

                            #Finding position and orientation 
                            bot_coordinates = (tl + tr + br + bl)/4
                            zRotation = np.arctan2((tr[0]-tl[0] + br[0]-bl[0]), (tr[1]-tl[1] + br[1]-bl[1]))
                            
                            msg.x  = float(self.size_mm*(bot_coordinates[0] - self.size_pxl/2)/self.size_pxl)
                            msg.y  = float(-self.size_mm*(bot_coordinates[1] - self.size_pxl/2)/self.size_pxl)
                            msg.theta = float(zRotation)
                            self.test_bot=[msg.x,msg.y]

                            bc = bot_coordinates.astype(int) 
                            
                            bot_last = self.bot_last_pos[i]

                            loc_index=self.bot_marker_ids.index(pen_id)
                            self.bot_loc[loc_index]=bc
                            
                            self.bot_last_pos[i] = bc

                            
                            #Bounding box
                            tl =tl.astype(int)
                            tr =tr.astype(int)
                            br =br.astype(int)
                            bl =bl.astype(int)

                            cv2.line(cv2_image, tl, tr, 255, 2)
                            cv2.line(cv2_image, tr, br, 255, 2)
                            cv2.line(cv2_image, br, bl, 255, 2)
                            cv2.line(cv2_image, bl, tl, 255, 2)
                            cv2.putText(cv2_image, str(pen_id), tl, cv2.FONT_HERSHEY_COMPLEX, 0.5, 0, 1)
                    
                    self.bots_msg.bots = self.bot_pos_msg
                    self.pos_publisher.publish(self.bots_msg)

                else:
                    #Check for Arena edge and store
                    for i in range(4):
                        if self.arena_marker_ids[i] in ids and self.arina_count[i] < self.n_values:
                            boundingBox = corners[np.where(ids == self.arena_marker_ids[i])[0][0]]
                            self.arina[i] = self.arina[i] + boundingBox[i] if type(self.arina[i]) == np.ndarray else boundingBox[i]
                            self.arina_count[i] += 1

                    if len(list(filter(lambda x: x<self.n_values, self.arina_count))) == 0: #check if all have reached designated Value
                        #Maping values
                        dist =  np.array([
                            [0, 0],
                            [self.size_pxl, 0],
                            [self.size_pxl, self.size_pxl],
                            [0, self.size_pxl],
                        ])
                        a=20
                        self.arina[0]-=np.array([-a,-a])
                        self.arina[1]-=np.array([a,-a])
                        self.arina[2]-=np.array([a,a])
                        self.arina[3]-=np.array([-a,a])

                        #Finding Transformation matrix for mapping
                        self.retval, mask = cv2.findHomography(np.array(list(map(lambda x:x/self.n_values, self.arina))), dist)
                        self.get_logger().info("Transform: Done")

                    #Display all aruco markers
                    for (markCorner, markID) in zip(corners, ids):
                        markCorner = markCorner.reshape((4, 2))
                        (tl, tr, br, bl) = markCorner

                        tl =tl.astype(int)
                        tr =tr.astype(int)
                        br =br.astype(int)
                        bl =bl.astype(int)
                        
                        cv2.line(cv2_image, tl, tr, 255, 2)
                        cv2.line(cv2_image, tr, br, 255, 2)
                        cv2.line(cv2_image, br, bl, 255, 2)
                        cv2.line(cv2_image, bl, tl, 255, 2)

                        cv2.putText(cv2_image, str(markID), tl, cv2.FONT_HERSHEY_COMPLEX, 0.5, 0, 1)

            self.cv2_image = cv2.resize(cv2_image,(self.size_pxl,self.size_pxl),cv2.INTER_LINEAR)
            self.color_image = cv2.resize(self.color_image,(self.size_pxl,self.size_pxl),cv2.INTER_LINEAR)
            self.bot_pos_history = np.zeros((self.size_pxl, self.size_pxl, 3))
            num=0
            
            
            for loc in self.bot_loc:
                if loc is not None:
                    cv2.circle(self.bot_pos_history, loc, 10, self.bot_color[num], -1)
                num+=1

            if self.ping_flag:
                if time.time()-self.starttime>0.75:
                    self.time_taken+=0.5
                    self.starttime=time.time()
                    if len(self.circles)<6:
                        self.circles.append(Ripple())
                new_img=self.bot_pos_history.copy()
                for a in self.circles:
                    new_img=a.draw_circle(new_img,(self.chor_loc))  
                    a.update_circle()
            

                # cv2.imshow('a',new_img)
                self.bot_pos_history=new_img.copy()
            
            self.bot_pos_history=draw_maze(self.bot_pos_history, self.grid_cells, self.cols, self.rows, self.size_pxl)


            
            
            if self.time_taken>=6:
                self.time_taken=0
                self.circles=[Ripple()]
                self.ping_flag=False

            self.live_map=np.zeros_like(self.color_image)
            offset = 5
            self.x_offset= - offset
            self.y_offset= - 2*offset

            for cell_num in self.cell_numbers:

                
                self.box_dim=self.img_size + offset//2
                x=self.grid_cells[cell_num].x*self.box_dim
                y=self.grid_cells[cell_num].y*self.box_dim
                
                x+=self.x_offset
                y+=self.y_offset
                
                self.live_map=cv2.rectangle(self.live_map,(x,y),(x+self.box_dim,y+self.box_dim),(255,255,255),-1)
            self.color_image=draw_maze(self.color_image, self.grid_cells, self.cols, self.rows, self.size_pxl,color=(0,0,255))

            self.live_map = cv2.bitwise_and(self.color_image,self.live_map)
            
            # cv2.imshow("frame", self.cv2_image)
            # cv2.imshow("PATH", self.bot_pos_history)
            # cv2.imshow("Live_map",self.live_map)

            height = min(self.cv2_image.shape[0], self.bot_pos_history.shape[0], self.live_map.shape[0])
            width = min(self.cv2_image.shape[1], self.bot_pos_history.shape[1], self.live_map.shape[1])
            # for point1 in self.coordinates.values():
            #     # point1=point.values()
            #     a=float(point1[0])
            #     b=float(point1[1])
            #     x=int(-self.size_pxl*(a - self.size_mm/2)/self.size_mm)
            #     y=int(-self.size_pxl*(b - self.size_mm/2)/self.size_mm)
            #     # circle_size=int(-self.size_pxl*(0.003)/self.size_mm)
            # #     # x=250
            # #     # y=250
            # #     # self.get_logger().info(str(circle_size))
            #     cv2.circle(self.cv2_image,(x,y),2,(255,255,255),-1)
            
            # for point in self.points:
            #     point1=self.points[point]
            #     a=float(point1[0])
            #     b=float(point1[1])
            #     x=int(-self.size_pxl*(a - self.size_mm/2)/self.size_mm)
            #     y=int(-self.size_pxl*(b - self.size_mm/2)/self.size_mm)
            #     # circle_size=int(-self.size_pxl*(0.003)/self.size_mm)
            #     # x=250
            #     # y=250
            #     # self.get_logger().info(str(circle_size))
            #     cv2.circle(self.cv2_image,(x,y),2,0,-1)
            cv2.circle(self.cv2_image,self.bot_loc[0],3,(0,255,0),-1)
            self.cv2_image=draw_maze(self.cv2_image, self.grid_cells, self.cols, self.rows, self.size_pxl)
            images = [self.bot_pos_history, self.cv2_image, self.live_map]
            combined_image = process_images(images, width, height)
            if self.title:
                cv2.putText(combined_image,self.title,(self.mouse_x+10,self.mouse_y-10),cv2.FONT_HERSHEY_PLAIN,1.5,(255,255,255),2)
            
            if self.start_sim:
                self.current_time=time.time()-self.sim_start_time
                self.current_time=round(self.current_time,2)
                cv2.putText(combined_image,str(self.current_time),(1700,590),cv2.FONT_HERSHEY_PLAIN,1.5,(0,255,0),2)
            elif self.current_time:
                if int(time.time()-self.current_time)%2:
                    cv2.putText(combined_image,str(self.current_time),(1700,590),cv2.FONT_HERSHEY_PLAIN,1.5,(0,255,0),2)

            image_message = self.vid_bridge.cv2_to_imgmsg(cv2.resize(combined_image.copy(),(240*3,240)), "rgb8")
            self.vid_publisher.publish(image_message)

            cv2.imshow('CAMERA_FEED', combined_image)
            if self.start_sim and self.save_video_flag:
                # self.frames.append(combined_image)
                self.out.write(combined_image)
            # if self.click_spawn:
            cv2.setMouseCallback('CAMERA_FEED',self.mouse_spawn)

            k = cv2.waitKey(1)

            #Clearing the history
            if k&0xFF == ord("c"):
                self.bot_pos_history = np.zeros((self.size_pxl, self.size_pxl, 3))
                self.get_logger().info(str(self.count)+" : "+str(self.test_bot))
                self.count+=1

            #exit
            elif k&0xFF == ord("q"):
                cv2.destroyAllWindows()
                raise(KeyboardInterrupt)
            
    def mouse_spawn(self,event,x,y,flags,param):
        self.mouse_x=x
        self.mouse_y=y
        if self.click_spawn:
            pos=self.get_cell_num(self.mouse_x,self.mouse_y)
            if pos !=None:
                self.title=str(pos)
            else:
                self.title=""
            # self.get_logger().info(str(event))
            if event == 1 and pos != None:
                mouse_pos=String()
                mouse_pos.data=str(pos)
                self.mouse_publisher.publish(mouse_pos)
                self.click_count+=1
        else:
            self.click_count=self.num_of_player+1

        if event == 1 and self.click_count>self.num_of_player and self.click_spawn != 2:
            mouse_pos=String()
            mouse_pos.data=str(1)
            self.start_movement_publisher.publish(mouse_pos)
            
            self.frames=[]
            self.start_sim=True
            self.sim_start_time=time.time()

    def start_movement(self,msg):
        self.start_sim=True
        self.sim_start_time=time.time()
        self.frames=[]
        self.start_recording = True

    
            
        # self.get_logger().info(str(pos))


def main(args=None):
    rclpy.init(args=args)

    aruco_detector = ArUcoDetector()

    rclpy.spin(aruco_detector)

    aruco_detector.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
