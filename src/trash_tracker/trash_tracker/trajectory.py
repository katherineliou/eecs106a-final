import rclpy
import cv2
import os
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, Twist
from cv_bridge import CvBridge
import numpy as np

from tf2_ros import Buffer, TransformListener

class TrashTrajectoryNode(Node):
    def __init__(self):
        super().__init__('trash_trajectory_node')

        # Subscribe to detected ball position
        self.trash_sub = self.create_subscription(PointStamped, '/trash_position', 1)

        # Publisher to command bot :)
        self.bot_pub = self.create_publisher(Twist, '/cmd_vel',1)

        # Tweak these if there is an issue (Lab 4)
        self.K1 = 0.3
        self.K2 = 1.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.get_logger().info('TrashTrajectoryNode initialized')

        self.timer = self.create_timer(0.1, self.trajectory_callback)

    def trajectory_callback(self, msg):
        self.get_logger(msg.frame_id)
        self.get_logger(self.frame_id)
        # convert ball position frame to the robot frame
        transform = self.tf_buffer.lookup_transform(
            self.target_frame,
            msg.header.frame_id,
            rclpy.time.Time()
        )

        control_cmd = Twist()
        control_cmd.linear.x = self.K1*transform.translation.x
        control_cmd.linear.y = self.K2*transform.translation.y

        self.bot_pub.publish(control_cmd)

def main(args=None):
    rclpy.init(args=args)
    node = TrashTrajectoryNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
