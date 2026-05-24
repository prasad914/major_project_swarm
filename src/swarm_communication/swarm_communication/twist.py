import asyncio
import websockets
import json
import uuid
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import math

clients = {}
mobile = "f"
ESP = "f"
pc = "f"

class WebSocketROS2Node(Node):
    def __init__(self):
        super().__init__('websocket_ros2_node')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        self.get_logger().info("WebSocket to ROS2 Node initialized")
    
    def publish_twist(self, speed, angle):
        twist_msg = Twist()
        twist_msg.linear.x = speed*math.cos(math.radians(angle))/40
        twist_msg.linear.y = speed*math.sin(math.radians(angle))/40
        self.publisher_.publish(twist_msg)
        self.get_logger().info(f"Published Twist: speed={speed}, angle={angle}")

async def is_present(dev):
    global pc, mobile
    if dev == "p":
        return pc == "t"
    if dev == "m":
        return mobile == "t"
    return False

async def broadcast_state():
    global mobile, ESP, pc
    message = {
        'c': 'nc',  # New connection
        'd': json.dumps({
            'm': mobile,
            'e': ESP,
            'p': pc
        })
    }
    await asyncio.wait([client.send(json.dumps(message)) for client in clients])

async def handle_client(websocket, path, node):
    global mobile, ESP, pc
    copy = False
    device = None
    client_id = str(uuid.uuid4())

    try:
        async for message_as_string in websocket:
            message = json.loads(message_as_string)
            
            if message.get("isf") == "t":  # First connection
                if await is_present(message.get("d")) and message.get("d") != "ESP":
                    # Device is already connected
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
                    device = message.get("d")
                    clients[websocket] = {
                        'id': client_id,
                        'device': device
                    }
                    if device == "m":
                        mobile = "t"
                    elif device == "e":
                        ESP = "t"
                    elif device == "p":
                        pc = "t"

                    await broadcast_state()

                    # Notify the newly connected client
                    await websocket.send(json.dumps({
                        'c': 't',  # true
                        'd': json.dumps({
                            'm': mobile,
                            'e': ESP,
                            'p': pc
                        })
                    }))
                    print(device)

            elif message.get("isf") == "f":  # Following messages
                if message.get("c") == "cl":  # close
                    await websocket.send(json.dumps({
                        'c': 'cl',
                        'd': json.dumps({
                            'm': mobile,
                            'e': ESP,
                            'p': pc
                        })
                    }))
                    await websocket.close()
                
                elif message.get("c") in ["sp", "pt", "ep"]:  # Sending points
                    for client, meta in clients.items():
                        if meta.get('device') == message.get("tar"):
                            await client.send(json.dumps({
                                'c': message.get('c'),
                                'v1': message.get('v1'),
                                'v2': message.get('v2'),
                                'v3': message.get('v3'),
                                'v4': message.get('v4')
                            }))
                    print(message)
                
                # Publish speed and angle as Twist if device is "m" (mobile) or "p" (PC)
                elif message.get("d") in ["m", "p"]:
                    speed = message.get("sp")
                    angle = message.get("m")
                    node.publish_twist(speed, angle)
                    for client, meta in clients.items():
                        if meta.get('device') == message.get("tar"):
                            await client.send(json.dumps({
                                'c': "m",
                                'm': message.get("m"),
                                'sp': message.get("sp")
                            }))
                            print(meta.get('device'))

    except websockets.exceptions.ConnectionClosed:
        pass
    finally:
        if not copy:
            if device == "m":
                mobile = "f"
            elif device == "p":
                pc = "f"
            clients.pop(websocket, None)
            await broadcast_state()
            print(f"{device} lost connection")
        else:
            copy = False

async def websocket_server(node):
    async with websockets.serve(lambda ws, path: handle_client(ws, path, node), '192.168.165.156', 3000):
        print("Server is Hosted")
        await asyncio.Future()  # Run forever

def main(args=None):
    rclpy.init(args=args)
    node = WebSocketROS2Node()

    # Start asyncio loop for websockets in parallel with ROS
    loop = asyncio.get_event_loop()
    loop.run_until_complete(websocket_server(node))
    
    try:
        rclpy.spin(node)  # Keep the ROS node running
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
