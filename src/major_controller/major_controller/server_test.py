import matplotlib
import matplotlib.pyplot
import numpy as np
import rclpy
from rclpy.node import Node
from multi_bot_interfaces.msg import MultiBotPose,Vector3
from multi_bot_interfaces.srv import DetailedPathService
import matplotlib.pyplot as plt
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy



class MinimalService(Node):

    def __init__(self):
        super().__init__('minimal_service')
        self.declare_parameters(
            namespace='',
            parameters=
            [
                ('idx', 0),
                ('to', [0,0]),
            ])
        
        qos_profile_fast = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, #latest messages, everything may not reach
            durability=DurabilityPolicy.VOLATILE, #new subcribers dosen't get previous messages
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )


        self.srv = self.create_service(DetailedPathService, '/path', self.service_callback)
        self.feedback_camera = self.create_subscription(MultiBotPose,'/bots/pose',self.camera_callback,qos_profile_fast)

        

        self.to = self.get_parameter('to').value
        self.idx = self.get_parameter('idx').value

    def camera_callback(self, msg:MultiBotPose):
        self.allBotLocation = msg.bots
        pos = self.allBotLocation[self.idx] #get and set current location of bot
        self.current_x = pos.x
        self.current_y = pos.y

    def service_callback(self, request:DetailedPathService.Request, response:DetailedPathService.Response):
        idx = request.idx
        x2,y2 = self.to
        x2 += self.current_x
        y2 += self.current_y
        self.get_logger().info(str(self.current_x)+" "+str(self.current_y))
        response.path, response.cumulative_distance = linerPath(x2,y2)

        

        self.get_logger().info("jpihjgv")
        return response
    


def linerPath(x2,y2):
        x2=float(x2)
        y2=float(y2)

        cumulative = [0.0]
        point = []

        vect3 = Vector3()
        vect3.point = [x2, y2, 0.0]
        point.append(vect3)

        return point, cumulative


def main():
    rclpy.init()

    minimal_service = MinimalService()

    rclpy.spin(minimal_service)

    rclpy.shutdown()


if __name__ == '__main__':
    main()