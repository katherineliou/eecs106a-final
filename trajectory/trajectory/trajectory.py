import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import numpy as np

class TrajectorySubscriber(Node):
    def __init__(self):
        super().__init__('trajectory_subscriber')

        # Subscribe to 3D position published by your detector node
        self.pos_sub = self.create_subscription(
            PointStamped,
            '/trash_position',
            self.position_callback,
            10
        )

        # Publisher for RViz markers
        self.trajectory_pub = self.create_publisher(
            MarkerArray,
            '/trajectory_marker_array',
            10
        )

        self.positions = []       # [(x, y, z), ...]
        self.timestamps = []      # [timestamp, ...]
        self.marker_array = MarkerArray()

        self.smoothing_factor = 0.2  # 0.0 = no smoothing, 1.0 = full smoothing

        self.get_logger().info("Trajectory Visualizer Node started.")

    def position_callback(self, msg: PointStamped):
        """Receive 3D points and update trajectory markers."""

        X = msg.point.x
        Y = msg.point.y
        Z = msg.point.z

        # Smoothing (recommended)
        if len(self.positions) > 0:
            prev = np.array(self.positions[-1])
            curr = np.array([X, Y, Z])
            smoothed = prev * (1 - self.smoothing_factor) + curr * self.smoothing_factor
            X, Y, Z = smoothed.tolist()

        # Save point + timestamp
        self.positions.append((X, Y, Z))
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

            marker.color = ColorRGBA(1.0, 0.0, 0.0, 1.0)  # red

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
