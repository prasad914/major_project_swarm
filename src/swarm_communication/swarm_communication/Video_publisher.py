from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2

class VideoPublisher(Node):
    def __init__(self):
        super().__init__('video_publisher') 
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, '/video', 10)
        self.timer_period = 0.066
        self.timer = self.create_timer(self.timer_period, self.timer_callback)
        self.video = cv2.VideoCapture(0)  # Use webcam feed
        self.frame = None
        self.counter = 0

    def timer_callback(self):
        if self.video.isOpened():
            ret, self.frame = self.video.read()
            if ret:  # If a frame is read successfully
                self.frame = cv2.cvtColor(self.frame, cv2.COLOR_BGR2RGB)
                image_message = self.bridge.cv2_to_imgmsg(self.frame, "rgb8")
                self.publisher.publish(image_message)
                self.counter += 1
                print(f"Frame published: {self.counter}")
            else:
                print("Failed to capture frame")
        else:
            print("Webcam not found")

def main(args=None):
    rclpy.init(args=args)
    video_publisher = VideoPublisher()
    rclpy.spin(video_publisher)
    video_publisher.destroy_node()  
    rclpy.shutdown()

if __name__ == '__main__':
    main()
