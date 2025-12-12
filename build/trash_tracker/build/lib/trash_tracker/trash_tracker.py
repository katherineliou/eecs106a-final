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
        # self.lower = np.array([15, 210, 106])
        # self.upper = np.array([35, 255, 255])

        self.lower = np.array([10, 200, 90])
        self.upper = np.array([40, 255, 255])


        self.get_logger().info('Image Subscriber Node initialized')

        # initialize filtering (added)
        self.filtered_point = None
        self.alpha = 0.4            # smoothing factor 0=smooth, 1=raw
        self.max_jump = 0.5         # reject jumps >0.5m between frames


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

        # added
        kernel = np.ones((3,3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        # mask = cv2.erode(mask, kernel, iterations=1)
        # mask = cv2.dilate(mask, kernel, iterations=2)

        y_index, x_index = np.nonzero(mask)
        
        print(len(x_index))
        if len(x_index) > 10:
            x = x_index.mean()
            y = y_index.mean()
            ball_image_diameter = min((max(x_index) - min(x_index), max(y_index) - min(y_index)))
            self.get_logger().info(f"Here is the diameter: {ball_image_diameter}")
            (X, Y, Z) = self.TwoD_to_ThreeD(x, y, ball_image_diameter)
            
            '''
            ball = PointStamped()
            ball.header.stamp = self.get_clock().now().to_msg()
            ball.header.frame_id = msg.header.frame_id # SUSPICIOUS
            ball.point.x = X
            ball.point.y = Y
            ball.point.z = Z
            '''
            
            # katherine was here
            ball_cam = PoseStamped()
            ball_cam.header.stamp = rclpy.time.Time().to_msg()
            ball_cam.header.frame_id = msg.header.frame_id
            ball_cam.pose.position.x = X
            ball_cam.pose.position.y = Y
            ball_cam.pose.position.z = Z
            ball_cam.pose.orientation.w = 1.0

            
            try: 
                self.get_logger().info(f"Published trash position at pixel({X:.3f}, {Y:.3f}, {Z:.3f}) in camera frame")
                # ball.header.stamp = rclpy.time.Time().to_msg()         # added
                transform = self.tf_buffer.lookup_transform('ar_marker_1', ball_cam.header.frame_id, rclpy.time.Time())

                
                # katherine again
                ball_in_robot = tf2_geometry_msgs.do_transform_pose(ball_cam.pose, transform)

                Xr = ball_in_robot.position.x
                Yr = ball_in_robot.position.y
                Zr = ball_in_robot.position.z
                
                Xf, Yf, Zf = self.filter_point(Xr, Yr, Zr)
                
                final_pose = PoseStamped()
                final_pose.header.stamp = ball_cam.header.stamp
                final_pose.header.frame_id = "ar_marker_1"
                final_pose.pose.position.x = Xf
                final_pose.pose.position.y = Yf
                final_pose.pose.position.z = Zf
                final_pose.pose.orientation.w = 1.0
                
                self.trash_position_pub.publish(final_pose)



                '''
                pose = PoseStamped()
                pose.header.stamp = transform.header.stamp
                pose.header.frame_id = transform.header.frame_id
                pose.pose.position.x = X
                pose.pose.position.y = Y
                pose.pose.position.z = Z
                pose.pose.orientation = transform.transform.rotation
                ball_from_bot_pos = tf2_geometry_msgs.do_transform_pose(pose.pose, transform)

                ball_pos = PoseStamped()
                ball_pos.header.stamp = transform.header.stamp
                ball_pos.header.frame_id = transform.header.frame_id
                ball_pos.pose = ball_from_bot_pos
                '''

                # self.trash_position_pub.publish(ball_pos)
                
                self.get_logger().info(f"Published trash position at pixel({final_pose.pose.position.x:.3f}, {final_pose.pose.position.y:.3f}, {final_pose.pose.position.z:.3f}) in aruco frame")
            except tf2_ros.TransformException as e:
                self.get_logger().error(f"Could not get transform: {e}")
        # return ball_pos


    def filter_point(self, X, Y, Z):
        new = np.array([X, Y, Z], dtype=float)

        if Z < -0.2 or Z > 5.0:
            self.get_logger().warn("impossible depth")
            return self.filtered_point if self.filtered_point is not None else new


        if self.filtered_point is None:
            self.filtered_point = new
            return new

        old = self.filtered_point
        delta = new - old
        dist = np.linalg.norm(delta)

        big_motion_thresh = 1.0 # meters allegedly
        noise_thresh = 0.2      # flicker?

        forward_dir = abs(delta[0]) > abs(delta[1]) * 0.3       # motion mainly forward OR away from camera

        if dist > big_motion_thresh and forward_dir:
            self.get_logger().warn("accept far movement")
            self.filtered_point = new
            return new

        if dist > big_motion_thresh:
            self.get_logger().warn("reject flicker jump")
            return old

        if dist > noise_thresh and not forward_dir:
            self.get_logger().warn("reject medium flicker")
            return old
        
        self.filtered_point = self.alpha * new + (1 - self.alpha) * old
        return self.filtered_point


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