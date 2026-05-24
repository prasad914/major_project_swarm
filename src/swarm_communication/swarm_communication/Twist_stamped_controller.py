import asyncio
import websockets
import json
import uuid
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

clients = {}  # To store clients and their metadata

# Variables to track device connections
mobile = "f"
ESP = "f"
pc = "f"

def generate_uuid():
    return str(uuid.uuid4())

def is_present(dev):
    if dev == "p":
        return pc == "t"
    if dev == "m":
        return mobile == "t"
    return False

async def notify_all_clients():
    global mobile, ESP, pc
    message = json.dumps({
        'c': 'nc',  # New connection
        'd': json.dumps({
            'm': mobile,
            'e': ESP,
            'p': pc
        })
    })
    for client in clients:
        await client.send(message)

class WebSocketToRosNode(Node):
    def __init__(self):
        super().__init__('websocket_to_ros')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)  # ROS publisher
        self.get_logger().info("WebSocket to ROS node has been initialized.")

    async def handle_client(self, websocket, path):
        global mobile, ESP, pc
        copy = False
        client_id = generate_uuid()
        device = None

        try:
            async for message in websocket:
                message = json.loads(message)
                if message['isf'] == "t":  # First connection
                    if is_present(message['d']) and message['d'] != "ESP":
                        await websocket.send(json.dumps({
                            'c': 'ac',  # Already connected
                            'd': json.dumps({
                                'm': mobile,
                                'e': ESP,
                                'p': pc
                            })
                        }))
                        await websocket.close()
                        copy = True
                    else:
                        device = message['d']
                        if device == "m":
                            mobile = "t"
                        elif device == "e":
                            ESP = "t"
                        elif device == "p":
                            pc = "t"

                        clients[websocket] = {'id': client_id, 'device': device}
                        await notify_all_clients()

                        await websocket.send(json.dumps({
                            'c': 't',  # Connected
                            'd': json.dumps({
                                'm': mobile,
                                'e': ESP,
                                'p': pc
                            })
                        }))
                        print(device)

                elif message['isf'] == "f":
                    if message['c'] == "cl":  # Close connection
                        await websocket.send(json.dumps({
                            'c': 'cl',
                            'd': json.dumps({
                                'm': mobile,
                                'e': ESP,
                                'p': pc
                            })
                        }))
                        await websocket.close()

                    elif message['d'] in ["m", "p"]:  # Speed and angle for control
                        speed = message['sp']  # speed
                        angle = message['m']  # angle
                        twist = self.convert_speed_angle_to_twist(speed, angle)
                        self.publisher_.publish(twist)  # Publish the message to ROS 2
                        self.get_logger().info(f"Published Twist: linear_x={twist.twist.linear.x}, linear_y={twist.twist.linear.y}")
                        print(message)

        except websockets.ConnectionClosed:
            print(f"{device} lost connection")
            if not copy:
                if device == "m":
                    mobile = "f"
                elif device == "p":
                    pc = "f"
                clients.pop(websocket, None)
                await notify_all_clients()
            else:
                copy = False

        except Exception as e:
            print(f"WebSocket error: {e}")
            if device == "m":
                mobile = "f"
            elif device == "p":
                pc = "f"
            clients.pop(websocket, None)
            await notify_all_clients()

    def convert_speed_angle_to_twist(self, speed, angle):
        # Create and return Twist message based on speed and angle
        twist = Twist()
        twist.twist.linear.x = speed * 1.0  # Scale speed as needed
        twist.twist.linear.y = angle * 1.0  # Convert angle to linear.y, scale if needed

        return twist

async def main():
    rclpy.init()  # Initialize ROS 2
    node = WebSocketToRosNode()

    # Start WebSocket server
    server = await websockets.serve(node.handle_client, "192.168.165.156", 3000)
    print("Server is hosted on ws://192.168.165.156:3000")

    try:
        await server.wait_closed()  # Keep the server running
    finally:
        rclpy.shutdown()  # Shutdown ROS 2 when done

# Start the WebSocket server and ROS 2 node
asyncio.run(main())
