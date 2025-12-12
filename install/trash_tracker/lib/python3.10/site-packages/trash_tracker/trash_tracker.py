import rclpy
import cv2
import os
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, PoseStamped
from cv_bridge import CvBridge
import transforms3d.euler as euler
import numpy as np
import tf2_ros
import tf2_geometry_msgs
import time
from ament_index_python.packages import get_package_share_directory
# from ultralytics import YOLO

class ItemTrackerSubscriber(Node):
    def __init__(self):
        super().__init__('item_tracker_subscriber')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, 'camera1/image_raw', self.image_callback, 1)
        self.trash_position_pub = self.create_publisher(PoseStamped, '/trash_position', 1)
        
        self.cam_info_sub = self.create_subscription(CameraInfo, 'camera1/camera_info', self.camera_info_callback, 1)
        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        # TODO: Please check the color....
        self.lower = np.array([15, 210, 106])
        self.upper = np.array([35, 255, 255])

        self.get_logger().info('Image Subscriber Node initialized')
        # self.image_callback

        #self.create_timer(0.01, self.image_callback)
    
    def camera_info_callback(self, msg: CameraInfo):
        if getattr(self, "got_camera_info", False):
            return
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]

        self.get_logger().info(f'Camera intrinsics: fx={self.fx}, fy={self.fy}, cx={self.cx}, cy={self.cy}')
        self.got_camera_info = True

    def image_callback(self, msg):
        if self.fx is None:     # cannot calculate without camera intrinsics
            return

        # convert image to rgb8
        # options for desired_enconding are: passthrough (used for depth); rgb8, bgr8, mono8, rgba8
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        # converts bgr8 to hsv (should be better then bgr detection)
        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv_image, self.lower, self.upper)
        y_index, x_index = np.nonzero(mask)
        if len(x_index) > 10:
            x = x_index.mean()
            y = y_index.mean()
            ball_image_diameter = min((max(x_index) - min(x_index), max(y_index) - min(y_index)))
            self.get_logger().info(f"Here is the diameter: {ball_image_diameter}")
            (X, Y, Z) = self.TwoD_to_ThreeD(x, y, ball_image_diameter)
            ball = PointStamped()
            ball.header.stamp = self.get_clock().now().to_msg()
            ball.header.frame_id = msg.header.frame_id # SUSPICIOUS
            ball.point.x = X
            ball.point.y = Y
            ball.point.z = Z

            print(ball.header.frame_id)
            print(ball.header.stamp)
            
            try: 
                self.get_logger().info(f"Published trash position at pixel({X:.3f}, {Y:.3f}, {Z:.3f}) in camera frame")
                # ball.header.stamp = rclpy.time.Time().to_msg()         # added
                transform = self.tf_buffer.lookup_transform('ar_marker_1', ball.header.frame_id, rclpy.time.Time())

                #q = transform.transform.rotation #why is this here?
                pose = PoseStamped()
                pose.header.stamp = transform.header.stamp
                pose.header.frame_id = transform.header.frame_id
                pose.pose.position.x = X
                pose.pose.position.y = Y
                pose.pose.position.z = Z
                pose.pose.orientation = transform.transform.rotation
                ball_from_bot_pos = tf2_geometry_msgs.do_transform_pose(pose.pose, transform)
                '''
                roll, pitch, yaw = euler.quat2euler([q.w, q.x, q.y, q.z])
                transX = transform.transform.translation.x
                transY = transform.transform.translation.y

                R = np.array([
                    [np.cos(yaw), -np.sin(yaw)],
                    [np.sin(yaw), np.cos(yaw)]
                ])
                p = np.array([[transX], [transY]])
                way
                '''
                ball_pos = PoseStamped()
                ball_pos.header.stamp = transform.header.stamp
                ball_pos.header.frame_id = transform.header.frame_id
                ball_pos.pose = ball_from_bot_pos


                self.trash_position_pub.publish(ball_pos)
                
                self.get_logger().info(f"Published trash position at pixel({ball_from_bot_pos.position.x:.3f}, {ball_from_bot_pos.position.y:.3f}, {ball_from_bot_pos.position.z:.3f}) in aruco frame")
            except tf2_ros.TransformException as e:
                self.get_logger().error(f"Could not get transform: {e}")

    def TwoD_to_ThreeD(self, center_x, center_y, pixel_diameter):
        real_diameter = 0.04

        Z = (self.fx * real_diameter) / pixel_diameter
        X = Z * ((center_x - self.cx) / self.fx)
        Y = Z * ((center_y - self.cy) / self.fy)

        # focal_x = 1185
        # focal_y = 1185
        # cx = 1920 / 2
        # cy = 1080 / 2
        # K = np.array([[focal_x, 0, cx], [0, focal_y, cy], [0, 0, 1]])

        # u, v = center_x, center_y
        # z = focal_x * real_diameter / pixel_diameter

        # X = z * (u - cx)/focal_x
        # Y = z * (v - cy)/focal_y
        # Z = z
        self.get_logger().info(f"Depth: {Z}")
        return np.array([X, Y, Z])
    
def main(args=None):
    rclpy.init(args=args)
    image_subscriber = ItemTrackerSubscriber()
    rclpy.spin(image_subscriber)
    rclpy.shutdown()

if __name__ == '__main__':
    main()