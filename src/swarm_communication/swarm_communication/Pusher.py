import argparse
import asyncio
import websockets
import json
import uuid
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int64MultiArray
import subprocess
import socket  # For detecting the local IP address

clients = {}  # To store connected clients

class WebSocketServer(Node):
    def __init__(self, ip_address):
        super().__init__('websocket_server')
        self.pusher = self.create_publisher(Int64MultiArray, 'Swarm_starter', 10)
        self.ip_address = ip_address



    def generate_uuid(self):
        return str(uuid.uuid4())

    async def handle_client(self, websocket, path):
        client_id = self.generate_uuid()

        try:
            async for message in websocket:
                message = json.loads(message)

                if message.get('isf') == "t":  
                    await websocket.send(json.dumps({
                        'c': 't',  
                        'message': 'Connected'
                    }))
                    self.get_logger().info(f"Client {client_id} connected")

                elif message.get('isf') == "f":
                    msg = Int64MultiArray()
                    
                    # Extracting parameters (rows, cols, seed, percentage, bots, explorer)
                    rows = message.get('rows')
                    cols = message.get('cols')
                    seed = message.get('seed')
                    percentage = message.get('percentage')
                    bots = message.get('bots')
                    explorer = message.get('explorer')

                    # Log the received values
                    self.get_logger().info(f"Received parameters from client {client_id}:")
                    self.get_logger().info(f"  Rows: {rows}")
                    self.get_logger().info(f"  Columns: {cols}")
                    self.get_logger().info(f"  Seed: {seed}")
                    self.get_logger().info(f"  Wall percentage: {percentage}")
                    self.get_logger().info(f"  Number of bots: {bots}")
                    self.get_logger().info(f"  Explorer mode: {'On' if explorer else 'Off'}")

                    # Prepare the ROS2 message with the received data
                    msg.data = [rows, cols, seed, percentage, bots, int(explorer)]  # Convert explorer to int (0 or 1)
                    self.pusher.publish(msg)

                    # Determine number of police and robber bots
                    if explorer == 1:  # Explorer mode is on, so one bot is a robber
                        num_of_police = bots - 1
                        num_of_robber = 1
                    else:  # All bots are police
                        num_of_police = bots
                        num_of_robber = 0

                    if bots == 1:
                        bot_aruco_ids=[1]
                        num_of_police = 1
                        num_of_robber = 0

                    if bots == 2:
                        bot_aruco_ids=[1,2]
                    if bots == 3:
                        bot_aruco_ids=[1,2,3]
                    if bots == 4:
                        bot_aruco_ids=[1,2,3,7]

                    result = subprocess.run(
                    ['v4l2-ctl', '--list-devices'],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    check=True
                 )
                    
                    result=result.stdout.split("\n")
                    result=result[1]
                    result=int(result[-1])
                
                # Print the output
                    # print("Video Devices:")
                    # print(result.stdout)
                    self.get_logger().info("Camera Number:  "+str(result))


                    # Launch ROS2 command with updated parameters
                    launch_command = [
                        'ros2', 'launch', 'urdf_description', 'combined.launch.py',
                        'maze_state:=1',
                        f'maze_params:=[{rows},{cols},{seed},{percentage}]',
                        f'num_of_police:={num_of_police}',
                        f'num_of_robber:={num_of_robber}',
                        'premapped:=0',
                        'ping_sec:=0',
                        'click_spawn:=1',
                        f'cam_no:={result}',
                        f'bot_aruco_ids:={bot_aruco_ids}',
                    ]
                    self.get_logger().info(f"Launching: {' '.join(launch_command)}")
                    subprocess.Popen(launch_command)

                    # Respond back with acknowledgment to the client
                    await websocket.send(json.dumps({
                        'c': 'received',
                        'message': 'Parameters received',
                        'rows': rows,
                        'cols': cols,
                        'seed': seed,
                        'percentage': percentage,
                        'bots': bots,
                        'explorer': explorer
                    }))

        except websockets.ConnectionClosed:
            self.get_logger().warn(f"Client {client_id} disconnected")
        except Exception as e:
            self.get_logger().error(f"Error with client {client_id}: {e}")

    async def main(self):
        server = await websockets.serve(self.handle_client, self.ip_address, 3000)
        self.get_logger().info(f"Server is hosted on ws://{self.ip_address}:3000")
        await server.wait_closed()

def get_local_ip():
    """Get the local IP address of the machine."""
    try:
        # Connect to a public server (Google's DNS server) and get the local IP
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        local_ip = s.getsockname()[0]
        s.close()
        return local_ip
    except Exception as e:
        print(f"Could not get local IP address: {e}")
        return "127.0.0.1"  # Fallback to localhost

def main(args=None):
    rclpy.init(args=args)

    websocket_server = WebSocketServer(get_local_ip())  # Call the function

    try:
        asyncio.run(websocket_server.main())
    except KeyboardInterrupt:
        websocket_server.get_logger().info('WebSocket server stopped.')

    websocket_server.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
