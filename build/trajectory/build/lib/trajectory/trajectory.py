import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import numpy as np

class KalmanFilter:
    def __init__(self, initial_state, initial_covariance, process_noise, measurement_noise):
        # State vector [position, velocity]
        self.state = np.array(initial_state)
        # Covariance matrix
        self.P = np.array(initial_covariance)
        # Process noise covariance (assumed for now as constant)
        self.Q = np.array(process_noise)
        # Measurement noise covariance
        self.R = np.array(measurement_noise)
        # Identity matrix
        self.I = np.eye(len(self.state))
        
    def predict(self, delta_time):
        """Prediction step."""
        F = np.array([[1, delta_time], [0, 1]])  # Position and velocity
        self.state = np.dot(F, self.state)  # Predict state
        self.P = np.dot(F, np.dot(self.P, F.T)) + self.Q  # Predict covariance
        
    def update(self, measurement):
        """Measurement update step."""
        # Measurement matrix (we observe position)
        H = np.array([1, 0]).reshape(1, 2)  # Just position (ignoring velocity)
        # Calculate the Kalman gain
        S = np.dot(H, np.dot(self.P, H.T)) + self.R  # Innovation covariance
        K = np.dot(self.P, H.T) / S  # Kalman gain
        
        # Update state estimate
        y = measurement - np.dot(H, self.state)  # Innovation (difference between measurement and prediction)
        self.state = self.state + np.dot(K, y)  # Updated state estimate
        
        # Update covariance estimate
        self.P = np.dot(self.I - np.dot(K, H), self.P)
        
        return self.state[0]  # Return the updated position

class TrajectorySubscriber(Node):
    def __init__(self):
        super().__init__('trajectory_subscriber')

        # Subscribe to 3D position published by your detector node
        self.pos_sub = self.create_subscription(PointStamped, '/trash_position', self.position_callback, 10)

        # Publisher for RViz markers
        self.trajectory_pub = self.create_publisher(MarkerArray, '/trajectory_marker_array', 10)

        self.positions = []  # [(x, y, z), ...]
        self.timestamps = []  # [timestamp, ...]
        self.marker_array = MarkerArray()

        # Kalman Filter setup
        initial_state = [0, 0]  # Initial position = 0, initial velocity = 0
        initial_covariance = [[1, 0], [0, 1]]  # Initial uncertainty
        process_noise = [0.1, 0.1]  # Assumed small process noise
        measurement_noise = [1]  # Assume a bit more noise for measurement
        
        # Initialize Kalman filter for each axis (x, y, z)
        self.kf_x = KalmanFilter(initial_state, initial_covariance, process_noise, measurement_noise)
        self.kf_y = KalmanFilter(initial_state, initial_covariance, process_noise, measurement_noise)
        self.kf_z = KalmanFilter(initial_state, initial_covariance, process_noise, measurement_noise)

        self.smoothing_factor = 0.2  # 0.0 = no smoothing, 1.0 = full smoothing

        self.get_logger().info("Trajectory Visualizer Node started.")

    def position_callback(self, msg: PointStamped):
        """Receive 3D points and update trajectory markers."""
        
        X = msg.point.x
        Y = msg.point.y
        Z = msg.point.z

        # Use Kalman filter to get the smoothed positions
        delta_time = 1.0  # Assume a fixed timestep (can be calculated based on timestamps)

        smoothed_X = self.kf_x.update(X)  # Update and get smoothed X
        smoothed_Y = self.kf_y.update(Y)  # Update and get smoothed Y
        smoothed_Z = self.kf_z.update(Z)  # Update and get smoothed Z

        # Save smoothed point + timestamp
        self.positions.append((smoothed_X, smoothed_Y, smoothed_Z))
        self.timestamps.append(msg.header.stamp)

        # Update markers
        self.update_markers(frame_id=msg.header.frame_id)

    def update_markers(self, frame_id="camera1"):
        """Create a sphere marker for each recorded position."""
        
        self.marker_array.markers.clear()

        for i, pos in enumerate(self.positions):
            marker = Marker()
            marker.header.frame_id = frame_id
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = pos[0]
            marker.pose.position.y = pos[1]
            marker.pose.position.z = pos[2]

            marker.scale.x = 0.04
            marker.scale.y = 0.04
            marker.scale.z = 0.04

            marker.color = ColorRGBA()
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0

            self.marker_array.markers.append(marker)

        # Publish to RViz
        self.trajectory_pub.publish(self.marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = TrajectorySubscriber()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
