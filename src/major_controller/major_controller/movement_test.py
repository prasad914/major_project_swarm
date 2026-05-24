import rclpy , math, numpy as np
from rclpy.node import Node
import rclpy.time
from std_msgs.msg import Bool, String, Int32
from geometry_msgs.msg import Twist, Pose
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import random
import time
import os
import csv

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
        return np.random.choice(neighbors) if neighbors else None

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
            cell = np.random.choice(grid_cells)
            direction = np.random.choice(['top', 'right', 'bottom', 'left'])
            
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
                    


class Player:
    def __init__(self, player_type, player_id,spawn_cell,maze_desc, grid_cells):
        
        self.cols, self.rows, self.tile = maze_desc[0:3]
        self.grid_num = spawn_cell
        self.grid_cells=grid_cells
        
        self.player_type = player_type 
        if self.player_type == 1:
            self.previous_grid_num=self.grid_num
            self.team="Police Bot "+str(player_id+1)+", Spawned cell = "
        else:
            self.previous_grid_num=9999
            self.next_grid_num=self.grid_num
            self.team="Robber Bot "+str(player_id+1)+", Spawned cell = "
        
        self.distance=0
        self.wait_time=0
        self.caught_state=False
        self.catch_time=0
        self.map_discovery=0
        self.focus_time=0
        self.visibility=False
        self.time_taken=0
        self.waiting=False
        self.new_cell_discovered=set()
        self.police_visible=False

        
        self.player_id = player_id 
        
        self.visible_cells={"top":set(),
                            "bottom":set(),
                            "left":set(),
                            "right":set(),}
        
        self.mode=0
        self.prev_mode=0

        self.all_visible_cells= set()
        self.police_cell_visited=set()
        self.robber_cell_visited=set()
        self.next_grid_num=self.grid_num
        self.previous_move="none"
        self.path_cell=None
        self.ping=False
        self.chor_grid_num=None
        

        
        
        # self.previous_grid_num=None
        self.path = []
        self.path_num=[]
        self.chor_found_by_player = "lost"
        self.chor_found_by_other_player = False
        self.chor_last_known_position = None
        self.chor_last_known_turn = None
        self.movement_history=[]
        self.chasing=False

        self.prev_chase_time=0
        self.prev_wait_time=0

        self.highlight()




        
    def move(self, direction):
        
        if self.player_type==1:
            if direction == "top":
                self.grid_num -= self.cols
            elif direction == "bottom" :
                self.grid_num += self.cols
            elif direction == "left":
                self.grid_num -= 1
            elif direction == "right":
                self.grid_num += 1
            
        else:
            if direction == "top":
                self.next_grid_num -= self.cols
            elif direction == "bottom" :
                self.next_grid_num += self.cols
            elif direction == "left":
                self.next_grid_num -= 1
            elif direction == "right":
                self.next_grid_num += 1
        
        if direction=="top" or direction=="bottom" or direction=="right" or direction=="left":
            self.distance+=1

        if self.player_type==1:
            if direction=="stop" and not self.waiting:
                self.waiting=True
                self.start_wait=time.time()
            if self.waiting:
                self.wait_time=time.time()-self.start_wait +self.prev_wait_time
            if direction!="stop" and self.waiting:
                self.waiting=False
                self.prev_wait_time=self.wait_time
            

            if self.chor_found_by_player==True and not self.chasing:
                self.chasing=True
                self.visibility=True
                self.chase_time=time.time()
            if self.chasing:
                self.focus_time=time.time() - self.chase_time + self.prev_chase_time
            if self.chor_found_by_player==False or self.chor_found_by_player=="lost" and self.chasing:
                self.chasing=False
                self.visibility=False
                self.prev_chase_time=self.focus_time
        
        if self.player_type==0:

            if self.police_visible==True and not self.chasing:
                self.chasing=True
                self.visibility=True
                self.chase_time=time.time()
            if self.chasing:
                self.focus_time=time.time() - self.chase_time + self.prev_chase_time
            if not self.police_visible and self.chasing:
                self.chasing=False
                self.visibility=False
                self.prev_chase_time=self.focus_time

            

       

            

            
            
                

        self.previous_move=direction
        
        if self.player_type == 1:
            self.police_cell_visited.add(self.grid_num)
        elif self.player_type == 0:    
            self.robber_cell_visited.add(self.grid_num)
        self.highlight()

    def highlight(self):
        wall = self.grid_cells[self.grid_num].walls
        movable = [d for d in wall.keys() if not wall[d]]
        grid_num = self.grid_num
        self.visible_cells["top"]=set()
        self.visible_cells["bottom"]=set()
        self.visible_cells["left"]=set()
        self.visible_cells["right"]=set()
        for direction in movable:
            start_y = grid_num // self.cols

            for y in range(start_y, -1, -1):
                cell = self.grid_cells[grid_num - (start_y - y) * self.cols]
                self.visible_cells["top"].add(grid_num - (start_y - y) * self.cols)
                if cell.walls['top']:
                    break

            for y in range(start_y, self.rows):
                cell = self.grid_cells[grid_num + (y - start_y) * self.cols]
                self.visible_cells["bottom"].add(grid_num + (y - start_y) * self.cols)

                if cell.walls['bottom']:
                    break

            start_x = grid_num % self.cols

            for x in range(start_x, -1, -1):
                cell = self.grid_cells[grid_num - (start_x - x)]
                self.visible_cells["left"].add(grid_num - (start_x - x))
                if cell.walls['left']:
                    break

            for x in range(start_x, self.cols):
                cell = self.grid_cells[grid_num + (x - start_x)]
                self.visible_cells["right"].add(grid_num + (x - start_x))
                if cell.walls['right']:
                    break
        self.all_visible_cells = set(self.visible_cells["top"]) | set(self.visible_cells["bottom"]) | set(self.visible_cells["right"]) | set(self.visible_cells["left"])

def generate_map(mapped_cells, grid_cells, maze_desc):
    cols = maze_desc[0]
    rows = maze_desc[1]
    top_grid_num = -1
    bottom_grid_num = -1
    left_grid_num = -1
    right_grid_num = -1
    map_dict={}
    
    for i in mapped_cells:
        neighbors={}

        wall=grid_cells[i].walls
        movable = [d for d in wall.keys() if not wall[d]]

        if "top" in movable:
            top_grid_num = i - cols
            top_dict={top_grid_num:"top"}
            if top_grid_num in mapped_cells:
                neighbors[top_grid_num]="top"

        if "bottom" in movable:
            bottom_grid_num = i + cols
            bottom_dict={bottom_grid_num:"bottom"}
            if bottom_grid_num in mapped_cells:
                neighbors[bottom_grid_num]="bottom"

        if "left" in movable:
            left_grid_num = i - 1
            left_dict ={left_grid_num:"left"}
            if left_grid_num in mapped_cells:
                neighbors[left_grid_num]="left"

        if "right" in movable:
            right_grid_num = i + 1
            right_dict={right_grid_num:"right"}
            if right_grid_num in mapped_cells:
                neighbors[right_grid_num]="right"

        map_dict[i]=neighbors

    
    return map_dict

def get_shortest_path(police_map, start_node, end_node):
    path_list = [[start_node]]
    path_index = 0

    previous_nodes = {start_node}
    if start_node == end_node:
        return path_list[0]
        
    while path_index < len(path_list):
        current_path = path_list[path_index]
        last_node = current_path[-1]
        next_nodes = police_map[last_node]

        if end_node in next_nodes:
            current_path.append(end_node)
            return current_path

        for next_node in next_nodes:
            if not next_node in previous_nodes:
                new_path = current_path[:]
                new_path.append(next_node)
                path_list.append(new_path)

                previous_nodes.add(next_node)

        path_index += 1

    return []

def get_path_directons(path, police_map):
    directions=[]
    for i in range(len(path)-1):
        start=path[i]
        next_point=path[i+1]
        next_direction = police_map[start][next_point]
        directions.append(next_direction)
    return directions
      
def get_adjacent_cells(player,movable):
    adjacent_cells={"top":None,"bottom":None,"right":None,"left":None}
    if "top" in movable:
        adjacent_cells["top"]=player.grid_num-player.cols
    if "bottom" in movable:
        adjacent_cells["bottom"]=player.grid_num+player.cols
    if "right" in movable:
        adjacent_cells["right"]=player.grid_num+1
    if "left" in movable:
        adjacent_cells["left"]=player.grid_num-1
    
    return adjacent_cells

def automated_police_movement(player, grid_cells, occupied_cells, chor_grid_num, police_visited_cells,mapped_cells,police_map,pathed_cells,premapped):

    current_grid_num = player.grid_num
    wall = grid_cells[current_grid_num].walls
    movable = [d for d in wall.keys() if not wall[d] ]
    cells_at_distance_of_one={}
    non_occupied_directions = check_occupied_cells(player,occupied_cells,grid_cells)
    move_direction="none"
    closest_cell = None
    # print("moving")

    

    if non_occupied_directions == []:
        move_direction="stop"
        
    if "top" in movable:
        top_grid_num = current_grid_num - player.cols
        cells_at_distance_of_one["top"] = top_grid_num
    if "bottom" in movable:
        bottom_grid_num = current_grid_num + player.cols
        cells_at_distance_of_one["bottom"] = bottom_grid_num
    if "left" in movable:
        left_grid_num = current_grid_num - 1
        cells_at_distance_of_one["left"] = left_grid_num
    if "right" in movable:
        right_grid_num = current_grid_num + 1
        cells_at_distance_of_one["right"] = right_grid_num
    
    
    if player.path:
        move_direction=player.path[0]
        if move_direction in non_occupied_directions:
            player.path.pop(0)
        else:
            move_direction="stop"
        
        
            
    if chor_grid_num in player.all_visible_cells:
        player.chor_found_by_player=True
    elif chor_grid_num not in player.all_visible_cells and player.chor_found_by_player == True:
        player.chor_found_by_player=False
    elif player.path == []:
        player.chor_found_by_player="lost"
        player.mode=0
    
    if player.ping:
        player.chor_found_by_player=True
        chor_grid_num=player.chor_grid_num
    if player.grid_num==player.chor_grid_num or chor_grid_num in player.all_visible_cells:
        player.ping=False
        

        
    if chor_grid_num in cells_at_distance_of_one.values():
        move_direction="stop"
        
    if player.chor_found_by_player != "lost" or player.chor_found_by_other_player:
        new_police_map={}
        for cell in police_map:
            if cell not in occupied_cells or cell == player.grid_num or cell == chor_grid_num:
                new_police_map[cell] = police_map[cell]
            else:
                new_police_map[cell]=[]
        
        path=get_shortest_path(new_police_map, player.grid_num,chor_grid_num)
        player.path_num=path
        path =get_path_directons(path,new_police_map)
        if path:
            player.mode=2
            move_direction=path[0]

            if move_direction in non_occupied_directions:

                path.pop(0)
            else:
                move_direction="stop"
            player.path = path
    
    
    if move_direction=="none":
        for cell in cells_at_distance_of_one:
            if cells_at_distance_of_one[cell] not in police_visited_cells and cells_at_distance_of_one[cell] not in occupied_cells:
                move_direction=cell
    
    if not premapped:
    
        if (move_direction=="none" or move_direction =="stop" or player.path) and player.chor_found_by_player == "lost" and player.chor_found_by_other_player == False:
            new_police_map=set()
            for cell in mapped_cells:
                if cell not in occupied_cells or cell == player.grid_num:
                    new_police_map.add(cell)
                
            unmapped_cells = new_police_map - police_visited_cells
            # unmapped_cells = unmapped_cells - pathed_cells
            # if player.path_cell:
            #     unmapped_cells.add(player.path_cell)
            
            

            if unmapped_cells:
                shortest_path=["1"]*50
                for cell in unmapped_cells:
                    path=get_shortest_path(police_map, player.grid_num,cell)
                    
                    
                    if len(path) < len(shortest_path) and len(path)>0:
                        closest_cell=cell
                        shortest_path=path
                        player.path_num=path
                if not path:
                    shortest_path=[]
                else:
                    player.mode=0
                    shortest_path =get_path_directons(shortest_path,police_map)
                    move_direction=shortest_path[0]
                    if move_direction in non_occupied_directions:
                        shortest_path.pop(0)
                        
                    else:
                        move_direction="stop"
                    player.path = shortest_path
            else:
                move_direction = "none"
                player.path = []
                
    
    if move_direction == "none":
        player.mode=1
        move_direction = random_movement(non_occupied_directions, player)

    move_cell=get_cell_number(player,non_occupied_directions, move_direction)

    player.movement_history.append(move_direction)

    return move_direction, closest_cell, str(move_cell),player.mode
 
def get_cell_number(player,movable, move_direction):

    if move_direction!="none" and move_direction!="stop":
        adjacent_cells=get_adjacent_cells(player,movable)
        move_cell=adjacent_cells[move_direction]
    else:
        move_cell="none"
    
    return move_cell


def check_occupied_cells(player,occupied_cells,grid_cells):
    current_grid_num=player.grid_num
    wall = grid_cells[current_grid_num].walls
    movable = [d for d in wall.keys() if not wall[d]]
    top_grid_num,bottom_grid_num,left_grid_num,right_grid_num = -1,-1,-1,-1
        
    if "top" in movable:
        top_grid_num = current_grid_num - player.cols
    if "bottom" in movable:
        bottom_grid_num = current_grid_num + player.cols
    if "left" in movable:
        left_grid_num = current_grid_num - 1
    if "right" in movable:
        right_grid_num = current_grid_num + 1
    
    movable=[]
    
    if top_grid_num not in occupied_cells and top_grid_num != -1:
        movable.append("top")
    if bottom_grid_num not in occupied_cells and bottom_grid_num != -1:
        movable.append("bottom")
    if left_grid_num not in occupied_cells and left_grid_num != -1:
        movable.append("left")
    if right_grid_num not in occupied_cells and right_grid_num != -1:
        movable.append("right")
    
    non_occupied_directions=movable.copy()
 
    return non_occupied_directions

    
def automated_robber_movement(player, grid_cells, occupied_cells):
    
    
    current_grid_num = player.grid_num
    wall = grid_cells[current_grid_num].walls
    movable = [d for d in wall.keys() if not wall[d] ]
    move_direction="none"
    non_occupied_directions = check_occupied_cells(player,occupied_cells,grid_cells)
    movable=non_occupied_directions

    police_directions = get_police_directions(player, occupied_cells)

    if len(police_directions)==0:
         player.police_visible=False
         player.mode=0
    
    if len(police_directions) == 1:
        player.police_visible=True
        player.mode=1
        police_directions=list(police_directions)
        if police_directions[0] == "left":
            movable = [direction for direction in non_occupied_directions if direction != police_directions[0] and direction != "right"]
        elif police_directions[0] == "right":
            movable = [direction for direction in non_occupied_directions if direction != police_directions[0] and direction != "left"]
        elif police_directions[0] == "top":
            movable = [direction for direction in non_occupied_directions if direction != police_directions[0] and direction != "bottom"]
        elif police_directions[0] == "bottom":
            movable = [direction for direction in non_occupied_directions if direction != police_directions[0] and direction != "top"]


    if len(police_directions) > 1:
        player.mode=1
        player.police_visible=True
        police_directions=list(police_directions)
        movable = [direction for direction in non_occupied_directions if direction not in police_directions and direction]

    if len(movable) >= 1 and len(police_directions):
        
        distance_from_walls={}
        for mov_dir in movable:
            distance_from_walls[mov_dir]= len(player.visible_cells[mov_dir])

        max_distance=0
        max_distance_direction ="none"

        for mov_dir in distance_from_walls:
            if max_distance < distance_from_walls[mov_dir]:
                max_distance = distance_from_walls[mov_dir]
                max_distance_direction = mov_dir
        if max_distance:
            player.mode=1
            move_direction = max_distance_direction
    
    if move_direction == "none" and len(movable)==1 and len(police_directions):
        player.mode=1
        move_direction= movable[0]
    
    if move_direction == "none":
        move_direction= random_movement(non_occupied_directions, player)


    move_cell=get_cell_number(player,non_occupied_directions, move_direction)

    player.movement_history.append(move_direction)

    return move_direction, move_cell,player.mode

def get_police_directions(player,occupied_cells):
    
    police_directions=set()
    
    for cell in occupied_cells:
        if cell != player.grid_num:
            if cell in player.visible_cells["top"]:
                police_directions.add("top")
            elif cell in player.visible_cells["bottom"]:
                police_directions.add("bottom")
            elif cell in player.visible_cells["left"]:
                police_directions.add("left")
            elif cell in player.visible_cells["right"]:
                police_directions.add("right")
    
    return police_directions
                
                

def random_movement(non_occupied_directions,player):
    move_dir="none"
    previous_move = player.previous_move
    movable=[]
    
    if previous_move == "top":
        movable=[direction for direction in non_occupied_directions if direction!="bottom"]
    elif previous_move == "bottom":
        movable=[direction for direction in non_occupied_directions if direction!="top"]
    elif previous_move == "left":
        movable=[direction for direction in non_occupied_directions if direction!="right"]
    elif previous_move == "right":
        movable=[direction for direction in non_occupied_directions if direction!="left"]
        
    if len(movable)==0:
        movable=[direction for direction in non_occupied_directions]
    if movable:
        move_dir=random.choice(movable)
    return move_dir
    

def search_and_apprehend_movement_logic(player, grid_cells, occupied_cells, police_visited_cells,chor_grid_num,chor_previous_move,mapped_cells,police_map,pathed_cells,premapped):
    closest_cell=None
    if player.player_type==1:
        # print("police")
        move_dir, closest_cell, move_cell,mode= automated_police_movement(player, grid_cells, occupied_cells, chor_grid_num, police_visited_cells,mapped_cells,police_map,pathed_cells,premapped)
        player.move(move_dir)
            
    else:
        # print("robber")
        move_dir, move_cell,mode = automated_robber_movement(player, grid_cells, occupied_cells)
        player.move(move_dir)



    return closest_cell, str(move_cell),mode
    
# def maze_generator(maze_desc, num_of_players):

#     global grid_cells
#     cols, rows, loop_percent = maze_desc  
    
#     running = True
    
#     grid_cells = [Cell(col, row) for row in range(rows) for col in range(cols)]
#     generate_maze_logic(grid_cells, cols, rows, loop_percent)

    
#     player_number = 0 
#     player_ids = [str(i) for i in range(len(num_of_players))]  
#     spawned_players=[]
#     players=[]
#     for ids, player_type in enumerate(num_of_players):
#         players.append(Player(player_type,ids,spawned_players,maze_desc))
#         spawned_players.append(players[-1].grid_num)



#     mapped_cells = set() 
#     police_visible_cells = set()
#     police_visited_cells = set()
#     police_map={}
#     closest_cell=None
#     chor_grid_num=999
#     chor_previous_move = None
    
#     while running:
        
#         current_police_visible_cells=set()
#         for player1 in players:
#             player1.chor_found_by_other_player = False

#         for player1 in players:
                
#             occupied_cells=set()

#             for player123 in players:
#                 if player123.player_type == 1:
#                     police_visited_cells.add(player123.grid_num)   
#                     mapped_cells.add(player123.grid_num)
#                 occupied_cells.add(player123.grid_num)
                    
#             police_map=generate_map(mapped_cells, grid_cells, maze_desc)
            
#             player_that_found_chor=None
            
#             for p in players:
#                 if p.chor_found_by_player == True:
#                     player_that_found_chor = p.player_id
#                     for p in players:
#                         if p.player_id != player_that_found_chor:
#                             p.chor_found_by_other_player=True
                            
#             if player_that_found_chor == None:
#                 for p in players:
#                     p.chor_found_by_other_player=False
#                     p.chor_found_by_player="lost"
            
#             for player123 in players:

#                 for cell in player123.all_visible_cells:
#                     if player123.player_type==1:
#                         police_visible_cells.add(cell)
#                         current_police_visible_cells.add(cell)

#                 if player1.grid_num in current_police_visible_cells:
#                     if player1.player_type==0:
#                         chor_grid_num = player1.grid_num
#                         chor_previous_move = player1.previous_move
#                 police_map=generate_map(mapped_cells, grid_cells, maze_desc)
#             closest_cell, move_cell = search_and_apprehend_movement_logic(player1, grid_cells, player_number,occupied_cells,police_visited_cells,chor_grid_num,chor_previous_move,mapped_cells,police_map)            

#             if player1.player_type==1:
#                 if closest_cell != None:
#                     mapped_cells.add(closest_cell)
#                 for cell in player1.all_visible_cells:
#                     mapped_cells.add(cell)
#                     police_map=generate_map(mapped_cells, grid_cells, maze_desc)

  
#             for player1 in players:
#                 if player1.grid_num in current_police_visible_cells:
#                     if player1.player_type==0:
#                         chor_grid_num = player1.grid_num
#                         chor_previous_move = player1.previous_move
            
            


    
def maze_generator(maze_desc):
    cols, rows, seed, loop_percent = maze_desc  
    np.random.seed(seed)
    grid_cells = [Cell(col, row) for row in range(rows) for col in range(cols)]
    generate_maze_logic(grid_cells, cols, rows, loop_percent)
    return grid_cells

class MovementLogic(Node):
    def __init__(self):
        super().__init__('MovementLogic')

        self.declare_parameters(
            namespace='',
            parameters=[
                ('bot_aruco_ids', [1,2,3,9]),
                ('maze_params', [10,10,0,0]),
                ('num_of_police', 3),
                ('num_of_robber', 1),
                ('premapped',1),
                ('ping_sec',5),
                ('click_spawn',0),
            ]
        )

        self.maze_params=self.get_parameter("maze_params").value
        self.click_spawn=self.get_parameter("click_spawn").value
        self.aruco_id=self.get_parameter("bot_aruco_ids").value
        self.cols,self.rows,self.seed,self.loop_percent=self.maze_params
        self.premapped=self.get_parameter("premapped").value
        self.ping_sec=self.get_parameter("ping_sec").value
        np.random.seed(self.seed)
        self.num_of_police=self.get_parameter("num_of_police").value
        self.num_of_robbers= self.get_parameter("num_of_robber").value
        self.player_num = [1 for i in range(0,self.num_of_police)] + [0 for i in range(0,self.num_of_robbers)]
        self.pinged=False
        self.current_player_num=0
        self.move_flag=False
        self.robber_caught=False

        self.kill_node_sub=self.create_subscription(String,f'/destroy',self.kill_node,10)

       

        
        

        
        self.grid_cells=maze_generator(self.maze_params)
        self.cell_numbers=[i for i in range(len(self.grid_cells))]
        self.movement_publisher=self.create_publisher(String, f'/all_bot/movement', 10)
        self.alignment_subscriber=self.create_subscription(String,"/bot/alignment_state",self.update_previous_grid_num,10)

        player_number = 0 
        player_ids = [str(i) for i in range(len(self.player_num))]  
        self.spawned_players=[]
        self.players=[]
        np.random.seed(self.seed)
        for ids, player_type in enumerate(self.player_num):
            spawn_cell=np.random.choice(range(len(self.cell_numbers)))
            spawn_cell=self.cell_numbers.pop(spawn_cell)
            if player_type == 1:
                self.spawned_players.append(spawn_cell)
            
            self.players.append(Player(player_type,ids,spawn_cell,self.maze_params,self.grid_cells))

        if self.click_spawn:
            self.move_flag=False
            self.mouse_subscriber=self.create_subscription(String,'/mouse_pos',self.mouse_spawn,10)
            self.spawned_players=[]
        self.start_movement_subscriber=self.create_subscription(String,'/start_movement',self.start_sim,10)

        # self.bot_state_subscriptions=[]
        self.bot_movement_publishers=[]
        self.bot_state_subscriptions=self.create_subscription(String, f'/bot/state',self.movement,5)
        self.movement_publisher=self.create_publisher(String, f'/all_bot/movement', 10)

        self.bot_mode_publishers=[]

        self.bot_aruco_id={}
        self.bot_aruco_pos={}
        for i in range(len(self.aruco_id)):
            self.bot_aruco_id[str(self.aruco_id[i])]=i
            self.bot_aruco_pos[i]=str(self.aruco_id[i])
        
        if self.num_of_robbers:
            self.chor_aruco_id=str(self.aruco_id[i])
        else:
            self.chor_aruco_id=None

        for aruco_id in self.aruco_id:
            
            self.bot_movement_publishers.append(self.create_publisher(String, f'/bot{aruco_id}/movement', 10))
            self.bot_mode_publishers.append(self.create_publisher(Int32, f'/bot{aruco_id}/mode', 10))
        initial_mode=Int32()
        initial_mode.data=0
        for bot_mode_pub in self.bot_mode_publishers:
            bot_mode_pub.publish(initial_mode)


        self.mapped_cells = set() 
        self.police_visited_cells = set()
        # self.get_logger().info(str(self.premapped))
        if self.premapped:
            for i in range(len(self.grid_cells)):
                self.mapped_cells.add(i)
                self.police_visited_cells.add(i)
            
        
        self.police_visible_cells = set()


        self.police_map={}
        self.closest_cell=None
        self.chor_grid_num=999
        self.chor_previous_move = None
        self.current_police_visible_cells=set()
        self.occupied_cells=set()
        self.pathed_cells=set()

        self.send_initial=False
        self.starttime=time.time()
        self.map_discovered=0
        self.total_map=self.rows*self.cols+0.0

        self.discovered_percentage=[0]
        self.map_timings=[0]
        self.mapping_time=time.time()
        self.time_increment=0
        self.next_chor_grid_num=None

        self.end_sim_state=Bool()
        self.end_sim_state.data=True
        self.end_sim_publisher=self.create_publisher(Bool,'/end_sim',10)
        self.data_frequency=0.2
        self.mapped=False

        self.log_folder="/media/tarun/XPG SSD/Ubuntu/Data_logs/Hardware"

        self.headings=["Config Parameters", "Values"]
        self.config_parameters={"Rows" : self.rows,
                       "Columns" : self.cols,
                       "Seed" : self.seed,
                       "Loop perecentage" : self.loop_percent,
                       "Ping Interval" : self.ping_sec,
                       "Premapped" : self.premapped,
                       "Number of Police Bots" : self.num_of_police,
                       "Number of Robber Bots" : self.num_of_robbers,
                      }
        self.config_data={'headings':self.headings,"config_parameters":self.config_parameters}

    def kill_node(self,msg):
        self.destroy_node()

    def generate_config_csv(self,config_data, path):
        file_name="config.csv"
        csv_file_path=os.path.join(path,file_name)
        
        with open(csv_file_path, mode='w', newline='') as file:
            writer = csv.writer(file)
            headings=config_data["headings"]
            config_parameters=config_data["config_parameters"]
            # Writing the headings
            writer.writerow(headings)

            # Writing the dictionary data (parameters and values)
            for param, value in config_parameters.items():
                writer.writerow([param, value])
        self.get_logger().info("Generated config csv file at "+csv_file_path)
        
    def generate_bot_csv(self,bot_data,path):
        
        for bot_id, data in bot_data.items():
        # CSV file name based on bot_id
            file_name = f"{bot_id}.csv"
            csv_file_path=os.path.join(path,file_name)

            # Open the CSV file for writing
            with open(csv_file_path, mode='w', newline='') as file:
                writer = csv.writer(file)

                # Write the header (keys)
                writer.writerow(data.keys())

                # Write each row of list values
                # Assuming all lists are of equal length
                for i in range(len(next(iter(data.values())))):  # Get the length of the first list
                    row = [data[key][i] for key in data.keys()]  # Extract the ith element of each list
                    writer.writerow(row)
            self.get_logger().info("Generated bot data csv file at "+csv_file_path)
        
        
    def generate_csv(self, config_data, bot_data,path):
        self.get_logger().info("Generating CSV files")
        folder_number=0
        folder_name=str(folder_number)
        while os.path.exists(os.path.join(path,folder_name)):
            folder_number+=1
            folder_name=str(folder_number)
    #         print(folder_number)
        folder_number-=1
        folder_name=str(folder_number)
        path=os.path.join(path,folder_name)
        if not os.path.exists(path):
            os.makedirs(path)
        # os.makedirs(path)
        
        
        self.generate_config_csv(config_data,path)
        sleep_delay=time.time()
        while time.time()-sleep_delay<1:
            pass
        self.generate_bot_csv(bot_data,path)

    def start_sim(self, click:String):

        self.bot_ids=[]
        self.bot_data={}
        for player in self.players:
            player.team=player.team+str(player.grid_num)
            if player.player_type==1:
                player.new_cell_discovered.add(player.grid_num)

            self.bot_data[player.team]={ "Distance Travelled (cells)" : [],
                     "Waiting time (s)" : [],"Catching status" : [], "Catching time (s)" : [], "Map discovered (%)" : [],
                     "Focus Time (s)" : [], "Visibility Status" : [], "Time (s)" : []}
        # self.get_logger().info(str(self.bot_data))

        for player in self.players:
            player.highlight()

        self.move_flag=True
        if self.ping_sec >0:
            self.ping_timer=self.create_timer(self.ping_sec,self.ping_chor)
            self.ping_publisher=self.create_publisher(String,'/ping_location',10)
        self.update_data=self.create_timer(self.data_frequency,self.log_data)
        self.start_log_time=time.time()
        self.log_active=True
        # self.current_log_time=0
    
    def log_data(self):
        if self.log_active:
            self.current_log_time=time.time()
            self.current_log_time=self.current_log_time-self.start_log_time
            
            for player in self.players:
                self.bot_data[player.team]["Distance Travelled (cells)"].append(player.distance)
                self.bot_data[player.team]["Waiting time (s)"].append(player.wait_time)
                
                self.bot_data[player.team]["Catching status"].append(player.caught_state)
                if player.caught_state:
                    self.bot_data[player.team]["Catching time (s)"].append(self.current_log_time)
                else:
                    self.bot_data[player.team]["Catching time (s)"].append(0)
                player.map_discovery=len(player.new_cell_discovered)/(self.rows*self.cols)*100
                self.bot_data[player.team]["Map discovered (%)"].append(player.map_discovery)


                self.bot_data[player.team]["Focus Time (s)"].append(player.focus_time)
                self.bot_data[player.team]["Visibility Status"].append(player.visibility)


                self.bot_data[player.team]["Time (s)"].append(self.current_log_time)
                
            
        if (player.caught_state and self.log_active) or self.mapped:
            self.update_data.cancel()
            self.log_active=False
            self.generate_csv(self.config_data, self.bot_data,self.log_folder)
            self.end_buffer_time=time.time()
            while time.time()-self.end_buffer_time<2:
                pass
            self.end_sim_publisher.publish(self.end_sim_state)

                # self.get_logger().info(str(self.bot_data))
        


            
            

        
    

    def mouse_spawn(self, pos:String):
        pos=pos.data
        if self.current_player_num < len(self.players) and self.click_spawn != 2:
            self.players[self.current_player_num].grid_num=int(pos)
            if self.players[self.current_player_num].player_type==0:
                self.players[self.current_player_num].next_grid_num=int(pos)
            
            # self.get_logger().info(str(self.players[self.current_player_num].player_type)+"  "+str(self.players[self.current_player_num].grid_num))
            move_cell=String()
            move_cell.data=str(pos)
            if self.players[self.current_player_num].player_type != 0:
                self.movement_publisher.publish(move_cell)
            self.bot_movement_publishers[self.bot_aruco_id[self.bot_aruco_pos[self.current_player_num]]].publish(move_cell)
            self.current_player_num+=1
            self.spawned_players.append(int(pos))
        
        elif self.click_spawn == 2:
            self.players[self.current_player_num].grid_num=int(pos)
            if self.players[self.current_player_num].player_type==0:
                self.players[self.current_player_num].next_grid_num=int(pos)
            
            # self.get_logger().info(str(self.players[self.current_player_num].player_type)+"  "+str(self.players[self.current_player_num].grid_num))
            move_cell=String()
            move_cell.data=str(pos)
            if self.players[self.current_player_num].player_type != 0:
                self.movement_publisher.publish(move_cell)
            self.bot_movement_publishers[self.bot_aruco_id[self.bot_aruco_pos[self.current_player_num]]].publish(move_cell)
            # self.current_player_num+=1
            self.spawned_players.append(int(pos))


    def ping_chor(self):
        if self.players[-1].player_type==0:
            chor_location=String()
            chor_location.data=str(self.players[-1].grid_num)
            self.ping_publisher.publish(chor_location)
            self.pinged=True

        
    
    def movement(self, bot_aruco:String):
        if self.move_flag:
            # self.get_logger().info(str(self.players[0].path))
            self.pathed_cells=set()
            if not self.send_initial and time.time()-self.starttime>1.5:
                for spawn_cell in self.spawned_players:
                    move_cell=String()
                    move_cell.data=str(spawn_cell)
                    self.movement_publisher.publish(move_cell)   
                if time.time()-self.starttime>2:
                    self.send_initial=True


            
            bot_aruco_id=bot_aruco.data

            self.current_police_visible_cells=set()
            for player1 in self.players:
                player1.chor_found_by_other_player = False

                if player1.path_cell:
                    self.pathed_cells.add(player1.path_cell)

            for player1 in self.players:
                    
                self.occupied_cells=set()

                for player123 in self.players:
                    if player123.player_type == 1:
                        if player123.grid_num not in self.police_visited_cells:
                            player123.new_cell_discovered.add(player123.grid_num)
                        self.police_visited_cells.add(player123.grid_num)   
                        self.mapped_cells.add(player123.grid_num)
                        # self.get_logger().info(str(player123.map_discovery))
                    else:
                        self.occupied_cells.add(player123.next_grid_num)
                    self.occupied_cells.add(player123.grid_num)
                    self.occupied_cells.add(player123.previous_grid_num)
                        
                self.police_map=generate_map(self.mapped_cells, self.grid_cells, self.maze_params)
                
                player_that_found_chor=None
                if self.pinged:
                    player1.chor_found_by_player=True
                    for p in self.players:
                        if p.player_type == 1:
                            p.ping=True
                            p.chor_grid_num=self.players[-1].grid_num
                    self.pinged=False
                
                
                
                for p in self.players:
                    # if p.player_type==1:
                    #     self.get_logger().info(str(p.visibility))
                    if p.player_type==1:
                        if p.mode==2:
                            if self.players[-1].player_type==0:
                                self.players[-1].mode=1
                    if p.chor_found_by_player == True:
                        player_that_found_chor = p.player_id
                        for p in self.players:
                            if p.player_id != player_that_found_chor:
                                p.chor_found_by_other_player=True
                        
                                
                # if player_that_found_chor == None:
                #     for p in self.players:
                #         p.chor_found_by_other_player=False
                #         p.chor_found_by_player="lost"
                
                    

                
                for player123 in self.players:

                    if player123.grid_num == self.chor_grid_num:
                        self.chor_grid_num = None
                        self.next_chor_grid_num=None
                    if player123.player_type==1:

                        for cell in player123.all_visible_cells:
                        
                            self.police_visible_cells.add(cell)
                            self.current_police_visible_cells.add(cell)
                    
                    if player1.grid_num in self.current_police_visible_cells:
                        if player1.player_type==0:
                            self.chor_grid_num = player1.grid_num
                            self.chor_previous_move = player1.previous_move
                    self.police_map=generate_map(self.mapped_cells, self.grid_cells, self.maze_params)
    
                for player1 in self.players:
                    if player1.grid_num in self.current_police_visible_cells:
                        if player1.player_type==0:
                            self.chor_grid_num = player1.grid_num
                            self.chor_previous_move = player1.previous_move


            player1=self.players[self.bot_aruco_id[bot_aruco_id]]
            move_cell=String()
            bot_mode=Int32()
            # self.get_logger().info(str(self.chor_grid_num)+" "+str(self.current_police_visible_cells))

                    
            # print("starting")
            # self.get_logger().info(str(player1.grid_num))
            closest_cell, move_cell.data,bot_mode.data = search_and_apprehend_movement_logic(player1, self.grid_cells,self.occupied_cells,self.police_visited_cells,self.chor_grid_num,self.chor_previous_move,self.mapped_cells,self.police_map,self.pathed_cells,self.premapped)            
            # self.get_logger().info(str(move_cell.data)+"  "+str(player1.grid_num))
            if player1.player_type==1:
                if closest_cell != None:
                    self.mapped_cells.add(closest_cell)
                    player1.path_cell=closest_cell
                for cell in player1.all_visible_cells:
                    self.mapped_cells.add(cell)
                    self.police_map=generate_map(self.mapped_cells, self.grid_cells, self.maze_params)
            # self.get_logger().info(str(self.police_visited_cells))
            if move_cell.data != "none":
                self.bot_movement_publishers[self.bot_aruco_id[bot_aruco_id]].publish(move_cell)
            
                # self.get_logger().info(str(bot_aruco_id) + "  " + str(self.aruco_id[-1]) + "  " str(self.num_of_robbers) )

                if int(bot_aruco_id) == self.aruco_id[-1] and int(self.num_of_robbers) !=0:
                    pass
                else:
                    self.movement_publisher.publish(move_cell)
            
        
            for p in self.players:
                    if p.player_type==1:
                        if p.mode==2:
                            if self.players[-1].player_type==0:
                                self.players[-1].mode=1

            if player1.prev_mode != player1.mode:
                player1.prev_mode=player1.mode
                bot_mode.data=player1.mode
                self.bot_mode_publishers[self.bot_aruco_id[bot_aruco_id]].publish(bot_mode)
            
        
            self.map_discovered=len(self.police_visited_cells)
            self.discovered_percentage.append(self.map_discovered/self.total_map*100)
            # self.map_timings.append(time.time()-self.mapping_time)
            if self.num_of_robbers==0:
                if not self.mapped and self.discovered_percentage[-1] >= 100:
                    self.mapped=True
        
            # if self.discovered_percentage[-1] >= 100:
            #     self.get_logger().info(
            #         f"Discovered_Percentages= [{', '.join(map(str, self.discovered_percentage))}]\n"
            #         f"Map_Timings= [{', '.join(map(str, self.map_timings))}]"
            #     )
            #     while True:
            #         pass
            # self.get_logger().info(str(player1.mode))
            if self.players[-1].player_type==0:
                if self.players[-1].movement_history[-1:-6:-1]==["none"]*5:

                    bot_mode=Int32()
                    bot_mode.data=3
                    for mode_pub in self.bot_mode_publishers:
                        if not self.robber_caught:
                            mode_pub.publish(bot_mode)
                            self.robber_caught=True
                            for player in self.players:
                                player.caught_state=True
                            
                    
                        
            #         t=time.time()-self.mapping_time
                    
            #         while 1:
            #             self.get_logger().info(str(t))

    
    def update_previous_grid_num(self, aruco_id:String):
        bot_aruco_id=aruco_id.data
        if bot_aruco_id != self.chor_aruco_id:
            self.players[self.bot_aruco_id[bot_aruco_id]].previous_grid_num=self.players[self.bot_aruco_id[bot_aruco_id]].grid_num
        else:
            self.players[self.bot_aruco_id[bot_aruco_id]].grid_num=self.players[self.bot_aruco_id[bot_aruco_id]].next_grid_num
        



    


def main(args=None):
    rclpy.init(args=args)

    test = MovementLogic()

    rclpy.spin(test)

    test.destroy_node()
    # cv2.destroyAllWindows()
    rclpy.shutdown()

if __name__ == '__main__':
    # time.sleep(5)
    main()
    


    



