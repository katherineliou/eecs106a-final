import rclpy
import numpy as np
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

class TrajectorySubscriber(Node):
    def __init__(self):
        super().__init__('trajectory_subscriber')

        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, '/camera1/image_raw', self.image_callback, 1)
        self.trajectory_pub = self.create_publisher(MarkerArray, '/trajectory_marker_array', 1)
        
        self.positions = []  # To store positions (X, Y, Z)
        self.timestamps = []  # To store timestamps of when the positions were recorded
        self.marker_array = MarkerArray()  # To hold the markers
        
        self.get_logger().info('Trajectory Subscriber Node initialized')

    def add_position(self, position, timestamp):
        """Adds a new position and its timestamp to the trajectory."""
        self.positions.append(position)
        self.timestamps.append(timestamp)

    def update_markers(self):
        """Creates or updates markers in the MarkerArray to represent the trajectory."""
        self.marker_array.markers.clear()  # Clear previous markers
        
        for i, pos in enumerate(self.positions):
            marker = Marker()
            marker.header.frame_id = "world"  # Reference frame for RViz
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = i  # Unique ID for each marker
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = pos[0]
            marker.pose.position.y = pos[1]
            marker.pose.position.z = pos[2]
            marker.scale.x = 0.04  # Size of the sphere
            marker.scale.y = 0.04
            marker.scale.z = 0.04
            marker.color = ColorRGBA(1.0, 0.0, 0.0, 1.0)  # Red color for trajectory points
            self.marker_array.markers.append(marker)

        # Publish the MarkerArray to RViz
        self.trajectory_pub.publish(self.marker_array)

    def image_callback(self, msg):
        """Callback function to process image frames."""
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv_image, np.array([15, 210, 106]), np.array([35, 255, 255]))
        
        y_index, x_index = np.nonzero(mask)
        if len(x_index) > 10:
            x = x_index.mean()
            y = y_index.mean()

            # Convert 2D coordinates to 3D world coordinates
            ball_image_diameter = min((max(x_index) - min(x_index), max(y_index) - min(y_index)))
            (X, Y, Z) = self.TwoD_to_ThreeD(x, y, ball_image_diameter)

            # Get the current timestamp
            timestamp = self.get_clock().now().to_msg().sec
            
            # Add the new position to the trajectory
            self.add_position((X, Y, Z), timestamp)

            # Update and publish the markers
            self.update_markers()

    def TwoD_to_ThreeD(self, center_x, center_y, pixel_diameter):
        """Convert 2D pixel coordinates to 3D world coordinates."""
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
        return (X, Y, Z)

def main(args=None):
    rclpy.init(args=args)
    trajectory_subscriber = TrajectorySubscriber()
    rclpy.spin(trajectory_subscriber)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
