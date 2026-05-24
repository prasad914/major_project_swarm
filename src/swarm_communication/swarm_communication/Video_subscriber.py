import asyncio
import websockets
import base64
import cv2
import threading
import logging
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import socket  # For detecting the local IP address
import subprocess

logging.basicConfig(level=logging.INFO)

def get_local_ip():
    """Get the local IP address of the machine."""
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        local_ip = s.getsockname()[0]
        s.close()
        return local_ip
    except Exception as e:
        logging.error(f"Could not get local IP address: {e}")
        return "127.0.0.1"  # Fallback to localhost

class VideoSubscriber(Node):
    def __init__(self, use_opencv=False, video_port=8765, position_port=8766, ip_address='192.168.177.76'):
        super().__init__('video_subscriber')
        self.bridge = CvBridge()
        self.frame = None
        self.use_opencv = use_opencv
        self.video_port = video_port
        self.position_port = position_port
        self.ip_address = ip_address
        self.websocket_video = None
        self.websocket_positions = None

        if not self.use_opencv:
            self.subscriber = self.create_subscription(Image, 'video', self.subscriber_callback, 10)
        else:
            self.cap = cv2.VideoCapture(0)

        self.bot_start_publisher = self.create_publisher(String, '/start_movement', 10)
        self.bot_pos_publisher = self.create_publisher(String, '/mouse_pos', 10)
        self.destroy_publishers = self.create_publisher(String, '/destroy', 10)



    def subscriber_callback(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, "rgb8")
        # self.frame = cv2.cvtColor(self.frame, cv2.COLOR_RGB2BGR)

    def capture_frame_opencv(self):
        ret, frame = self.cap.read()
        if ret:
            self.frame = frame
        else: 
            logging.error("Failed to capture frame from webcam")

    async def send_frame_over_websocket(self):
        if self.frame is not None:
            resized_frame = cv2.resize(self.frame, (240*3, 240))
            encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), 50]
            _, buffer = cv2.imencode('.jpg', resized_frame, encode_param)
            encoded_frame = base64.b64encode(buffer).decode('utf-8')

            if self.websocket_video is not None:
                await self.websocket_video.send(encoded_frame)
                # logging.info("Frame sent over video WebSocket")

    async def video_stream(self, websocket, path):
        self.websocket_video = websocket
        logging.info(f"Video client connected: {websocket.remote_address}")
        try:
            while True:
                if self.use_opencv:
                    self.capture_frame_opencv()
                await self.send_frame_over_websocket()
                await asyncio.sleep(0.066)
        except websockets.exceptions.ConnectionClosed as e:
            logging.warning(f"Video client disconnected: {websocket.remote_address}, Reason: {e}")
        finally:
            self.websocket_video = None
            logging.info("Stopped sending frames")

    async def receive_bot_positions(self, websocket, path):
        self.websocket_positions = websocket
        logging.info(f"Position client connected: {websocket.remote_address}")
        try:
            
            async for message in websocket:
                if message.startswith("START"):
                    start_message = "START command received"
                    self.bot_start_publisher.publish(String(data=start_message))
                    await websocket.send(start_message)
                    logging.info(f"Published start command: {start_message}")

                elif message == "STOP":
                    stop_message = "STOP command received"
                    self.destroy_publishers.publish(String(data=stop_message))
                    await websocket.send(stop_message)
                    logging.info(f"Published stop command: {stop_message}")

                elif message.startswith("SEND"):
                    positions = message.split(":")[1].split(",")
                    for pos in positions:
                        try:
                            self.bot_pos_publisher.publish(String(data=str(int(pos))))
                            await asyncio.sleep(2.0)
                            
                        except:
                            pass



                else:
                    logging.warning(f"Unknown command received: {message}")
        except websockets.exceptions.ConnectionClosed as e:
            logging.warning(f"Position client disconnected: {websocket.remote_address}, Reason: {e}")
        finally:
            self.websocket_positions = None
            logging.info("Stopped receiving bot positions")

    async def start_websocket_servers(self):
        video_server = await websockets.serve(self.video_stream, self.ip_address, self.video_port)
        logging.info(f"Video WebSocket server started on ws://{self.ip_address}:{self.video_port}")
        
        position_server = await websockets.serve(self.receive_bot_positions, self.ip_address, self.position_port)
        logging.info(f"Position WebSocket server started on ws://{self.ip_address}:{self.position_port}")
        
        await asyncio.gather(video_server.wait_closed(), position_server.wait_closed())

def ros_spin(node):
    rclpy.spin(node)

def start_ros_thread(node):
    ros_thread = threading.Thread(target=ros_spin, args=(node,))
    ros_thread.start()
    return ros_thread

def start_websocket_thread(node):
    ws_loop = asyncio.new_event_loop()
    asyncio.set_event_loop(ws_loop)
    ws_loop.run_until_complete(node.start_websocket_servers())
    ws_loop.run_forever()

def main(args=None):
    # Set default parameters directly
    use_opencv = False  # Set to True if you want to use OpenCV
    video_port = 8765
    position_port = 8766
    ip_address = get_local_ip()

    rclpy.init(args=args)
    video_subscriber = VideoSubscriber(use_opencv=use_opencv, 
                                       video_port=video_port, 
                                       position_port=position_port, 
                                       ip_address=ip_address)

    ros_thread = start_ros_thread(video_subscriber)
    ws_thread = threading.Thread(target=start_websocket_thread, args=(video_subscriber,))
    ws_thread.start()

    try:
        while ros_thread.is_alive() and ws_thread.is_alive():
            pass
    except KeyboardInterrupt:
        pass
    finally:
        video_subscriber.destroy_node()
        rclpy.shutdown()
        logging.info("ROS and WebSocket servers shut down")

if __name__ == '__main__':
    main()
