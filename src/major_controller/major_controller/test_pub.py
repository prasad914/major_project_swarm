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

class MovementLogic(Node):
    def __init__(self):
        super().__init__('MovementLogic')

        self.pub=self.create_publisher(Int32,"/send_topic",10)
        self.num=Int32()
        self.num.data=10

        while 1:
            self.pub.publish(self.num)
            self.num.data+=1



    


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
    


    



