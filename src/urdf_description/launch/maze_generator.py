import os
import argparse
import numpy as np
from numpy.random import choice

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

def maze_generator(maze_desc):
    # maze_desc=[8,1,1,0]
    maze_desc=eval(maze_desc)
    
    cols, rows, seed, loop_percent = maze_desc
    
    np.random.seed(seed)

    grid_cells = [Cell(col, row) for row in range(rows) for col in range(cols)]
    generate_maze_logic(grid_cells, cols, rows, loop_percent)

        
    arena_length = 2.3
    arena_width = 2.3
    max_cols=8
    max_rows=8

    tile_size = arena_length/max_cols




    urdf_file_name="maze.urdf"
    maze_gen_path=os.path.abspath(__file__)
    maze_gen_path=os.path.abspath(os.path.join(maze_gen_path,"..","..","..",".."))
    install_dir="share/urdf_description/"
    maze_gen_path=os.path.join(maze_gen_path,install_dir)
    package_path=maze_gen_path
    print(package_path)


    urdf_directory = os.path.join(package_path, "urdf")
    urdf_file_path = os.path.join(urdf_directory, urdf_file_name)
    os.makedirs(urdf_directory, exist_ok=True)

    if os.path.exists(urdf_directory) and os.path.isdir(urdf_directory):
        if os.path.exists(urdf_file_path):
            os.remove(urdf_file_path)

    origin_x = 0
    origin_y = 0

    start_x = origin_x - arena_length/2
    start_y = origin_y + arena_width/2

    wall_length = tile_size
    wall_width = tile_size/10
    wall_height = tile_size/2
    wall_size=ascii(str(wall_length)+" "+str(wall_width)+" "+str(wall_height))

    origin_xyz=ascii(str(start_x+wall_length/2)+" "+str(start_y)+" "+str(wall_height/2))

    link_string='\t<link name="link_name">\n\t\t<visual>\n\t\t\t<geometry>\n\t\t\t\t<box size="box_size" />\n\t\t\t</geometry>\n\t\t\t<origin rpy="orientation" xyz="pos" />\n\t\t</visual>\n\t\t<inertial>\n\t\t\t<mass value="10"/>\n\t\t\t<origin rpy="orientation" xyz="pos" />\n\t\t\t<inertia ixx="0.0001" ixy="0" ixz="0" iyy="0.0001" iyz="0" izz="0.0001"/>\n\t\t</inertial>\n\t</link>\n'

    link_string=link_string.replace('"box_size"',wall_size)

    joint_string='\t<joint name="joint_name" type="fixed">\n\t\t<parent link="parent_link"/>\n\t\t<child link="child_link"/>\n\t\t<origin xyz="0 0 0"/>\n\t</joint>\n'

    wall_name='"base_link"'

    def generate_cell(grid_num, grid_cells, given_wall_name, x,y, link_string, joint_string, wall_length, wall_width, wall_height,urdf_file):
        walls=grid_cells[grid_num].walls

        child_link=given_wall_name
        wall_name=given_wall_name
        parent_link="base_link"
        joint_name=parent_link+"_"+child_link+"_joint"
        start_x=x
        start_y=y
        counter=0
        for wall in walls:
            if walls[wall]:
                if counter!=0:
                    wall_name=given_wall_name
                    wall_name=wall_name+str(counter)
                    child_link=wall_name
                    parent_link="base_link"
                    joint_name=parent_link+"_"+child_link+"_joint"
                counter+=1


                if wall=="top":
                    wall_rpy='"0 0 0"'
                    wall_x=start_x+wall_length/2
                    wall_y=start_y
                    wall_z=wall_height/2
                    wall_xyz=str(wall_x)+" "+str(wall_y)+" "+str(wall_z)

                elif wall=="bottom":
                    wall_rpy='"0 0 0"'
                    wall_x=start_x+wall_length/2
                    wall_y=start_y-wall_length
                    wall_z=wall_height/2
                    wall_xyz=str(wall_x)+" "+str(wall_y)+" "+str(wall_z)
                
                elif wall=="left":
                    wall_rpy='"0 0 1.57"'
                    wall_x=start_x
                    wall_y=start_y-wall_length/2
                    wall_z=wall_height/2
                    wall_xyz=str(wall_x)+" "+str(wall_y)+" "+str(wall_z)

                elif wall=="right":
                    wall_rpy='"0 0 1.57"'
                    wall_x=start_x+wall_length
                    wall_y=start_y-wall_length/2
                    wall_z=wall_height/2
                    wall_xyz=str(wall_x)+" "+str(wall_y)+" "+str(wall_z)



                wall_link=link_string.replace('"link_name"', ascii(wall_name))
                wall_link=wall_link.replace('"orientation"', wall_rpy)
                wall_link=wall_link.replace('"pos"', ascii(wall_xyz))

                urdf_file.write(wall_link)
                
                if wall_name!="base_link":
                    wall_joint=joint_string.replace('"joint_name"',ascii(joint_name))
                    wall_joint=wall_joint.replace('"parent_link"',ascii(parent_link))
                    wall_joint=wall_joint.replace('"child_link"',ascii(child_link))
                    urdf_file.write(wall_joint)

    urdf_file=open(urdf_file_path,"w")
    urdf_file.write('<?xml version="1.0"?>\n')
    urdf_file.write('<robot name="maze">\n')
    urdf_file.write('\t<gazebo>\n')

    urdf_file.write('\t\t<static>1</static>\n')
    urdf_file.write('\t</gazebo>\n')
    # urdf_file.write('\t<kinematic>0</kinematic>\n')
    # urdf_file.write('\t<gravity>1</gravity>\n')


    counter=0
    
    for cell_num in range(len(grid_cells)):

        counter+=4
        if cell_num==0:
            given_wall_name="base_link"
            x=start_x
            y=start_y
        else:
            given_wall_name="wall"+str(counter)

        if cell_num!=0:
            if cell_num%cols:
                x+=wall_length
            else:
                x=start_x
                y-=wall_length
        
        generate_cell(cell_num, grid_cells,given_wall_name,x,y,link_string,joint_string,wall_length,wall_width,wall_height,urdf_file)


    urdf_file.write('</robot>\n')
    urdf_file.close()
    print("Maze_gen success")


if __name__ == '__main__':
    # Create an ArgumentParser object
    parser = argparse.ArgumentParser(description='Generate a maze and save it as a URDF file.')
    

    parser.add_argument('maze_params', type=str, help='Maze parameters')
    
    # Parse arguments
    args = parser.parse_args()
    
    # Call the maze_generator function with the parsed arguments
    maze_generator(args.maze_params)
    # maze_generator(None)

    
