import rclpy
import cv2
import os
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import numpy as np
from ament_index_python.packages import get_package_share_directory
# from ultralytics import YOLO

class ItemTrackerSubscriber(Node):
    def __init__(self):
        super().__init__('item_tracker_subscriber')

        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/image_raw', self.image_callback, 1)
        self.trash_position_pub = self.create_publisher(PointStamped, '/trash_position', 1)
        
        # TODO: Please check the color....
        lower = [5, 70, 70]
        upper = [30, 255, 255]
        
        # self.camera_info_sub = self.create_subscription(CameraInfo, '/camera_info', self.camera_info_callback, 1)
        self.camera_intrinsics = None

        self.get_logger().info('Image Subscriber Node initialized')

    def image_callback(self, msg):
        if self.camera_intrinsics is None:
            return
        # convert image to rgb8
        # options for desired_enconding are: passthrough (used for depth); rgb8, bgr8, mono8, rgba8
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        # converts bgr8 to hsv (should be better then bgr detection)
        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv_image, self.lower, self.upper)
        
        y_index, x_index = np.nonzero(mask)

        if len(x_index) > 0:
            x = x_index.mean()
            y = y_index.mean()

            ball = PointStamped()
            ball.header.stamp = self.get_clock().now().to_msg()
            ball.point.x = x
            ball.point.y = y
            ball.point.z = 0.0
            self.pub.publish(ball)

        

    def camera_info_callback(self, msg):
        # -------------------------------------------
        # TODO: Extract camera intrinsic parameters! 
        # -------------------------------------------
        K = np.array(msg.k).reshape(3,3)
        self.camera_intrinsics = {
            "fx": K[0, 0],
            "fy": K[1, 1],
            "cx": K[0, 2],
            "cy": K[1, 2],
            "K": K,
        }
        self.get_logger().info("Recieved Camera Info")
        

def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ItemTrackerSubscriber()
    rclpy.spin(image_subscriber)
    rclpy.shutdown()

if __name__ == '__main__':
    main()