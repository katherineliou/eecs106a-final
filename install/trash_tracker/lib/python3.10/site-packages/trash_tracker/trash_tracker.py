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
        self.lower = np.array([15, 210, 106])
        self.upper = np.array([35, 255, 255])

        self.get_logger().info('Image Subscriber Node initialized')
        # self.image_callback

        #self.create_timer(0.01, self.image_callback)

    def image_callback(self, msg):
        print('Work')
        # convert image to rgb8
        # options for desired_enconding are: passthrough (used for depth); rgb8, bgr8, mono8, rgba8
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        # converts bgr8 to hsv (should be better then bgr detection)
        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv_image, self.lower, self.upper)
<<<<<<< HEAD
        print('0')
=======
>>>>>>> 94f4b0b29b18b57d06231520008f9ad694e5ad91
        y_index, x_index = np.nonzero(mask)
        if len(x_index) > 10:
            x = x_index.mean()
            y = y_index.mean()
            ball = PointStamped()
            ball.header.stamp = self.get_clock().now().to_msg()
            ball.header.frame_id = msg.header.frame_id # SUSPICIOUS
            ball.point.x = x
            ball.point.y = y
            ball.point.z = 0.0
            self.trash_position_pub.publish(ball)
            self.get_logger().info(f"Published trash position at pixel({x:.1f}, {y:.1f}) in frame {ball.header.frame_id}")

            ball_image_diameter = min((max(x_index) - min(x_index), max(y_index) - min(y_index)))
            self.get_logger().info(f"Here is the diameter: {ball_image_diameter}")
            (X, Y, Z) = self.TwoD_to_ThreeD(x, y, ball_image_diameter)
            self.get_logger().info(f"Published trash position at pixel({X:.1f}, {Y:.1f}, {Z:.1f}) in world frame")

    def TwoD_to_ThreeD(self, center_x, center_y, pixel_diameter):
        real_diameter = 0.04

        focal_x = 1185
        focal_y = 1185
        cx = 1920 / 2
        cy = 1080 / 2
        K = np.array([[focal_x, 0, cx], [0, focal_y, cy], [0, 0, 1]])

        u, v = center_x, center_y
        z = focal_x * real_diameter / pixel_diameter

        X = z * (u - cx)/focal_x
        Y = z * (v - cy)/focal_y
        Z = z
        self.get_logger().info(f"Depth: {Z}")
        return (X, Y, Z)
    
def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ItemTrackerSubscriber()
    rclpy.spin(image_subscriber)
    rclpy.shutdown()

if __name__ == '__main__':
    main()