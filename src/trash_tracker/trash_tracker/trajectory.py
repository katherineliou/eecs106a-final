import rclpy
import cv2
import os
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, Twist
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
from std_msgs.msg import Float32

class TrashTrajectoryNode(Node):
    def __init__(self):
        super().__init__('trash_Trajectory_node')
        self.trash_pos_subscriber = self.create_subscription(PoseStamped, '/trash_position', self.predict_ball_pos, 1)
        self.prev_point = None
        self.prev_time = None
        self.robot_speed = 0.5
        self.lin_vel_subscriber = self.create_subscription(Float32, '/linear_velocity', self.linear_velocity_callback, 1)
        self.final_prediction_pub = self.create_publisher(PoseStamped, '/final_trajectory_prediction', 1)
        self.get_logger().info("TrashTrajectoryNode running.")

    def linear_velocity_callback(self, msg):
        self.robot_speed = float(msg.data)

    def get_curr_ball_position(self, msg):
        # Extracts a position from a PoseStamped

        return np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])

    def get_curr_time(self, msg):
        # Get time from a poseStamped
        return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) *1e-9

    def compute_velocity(self, prev_point, prev_time, curr_point, curr_time):
        # Calculates the velocity based on two positions
        time_diff = curr_time - prev_time
        if time_diff < 1e-6:
            self.get_logger().warn(f"Small time difference: {time_diff:.6f}s, skipping velocity calculation")
            return np.array([0.0, 0.0])  # Return zero velocity to prevent further issues
    
        return (curr_point - prev_point) / time_diff

    def estimate_interception_time(self, robot_pos, ball_pos):
        dist = np.linalg.norm(ball_pos - robot_pos)
        time = dist / self.robot_speed
        return float(np.clip(time, 0.2, 1.5))

    def predict_pos(self, ball_pos, ball_vel, time):
        if np.any(np.isnan(ball_vel)) or np.any(np.isinf(ball_vel)) or np.isnan(time) or np.isinf(time):
            self.get_logger().warn(f"Invalid ball velocity or time: ball_vel={ball_vel}, time={time}")
            return ball_pos[:2]
        ball_vel = np.append(ball_vel, 0.0)
        p_future = ball_pos + ball_vel * time
        return p_future[:2]
    
    def predict_ball_pos(self, msg):
        self.curr_point = self.get_curr_ball_position(msg)
        self.curr_time = self.get_curr_time(msg)

        if self.prev_point is None:
            self.prev_point = self.curr_point
            self.prev_time = self.curr_time
            return

        velocity = self.compute_velocity(self.prev_point, self.prev_time, self.curr_point, self.curr_time)
        # This should be replaced by the legit position
        robot_pos = np.array([0.0, 0.0])

        if np.any(np.isnan(velocity)) or np.any(np.isinf(velocity)):
            self.get_logger().warn(f"Invalid velocity: {velocity}")
            return

        time = self.estimate_interception_time(robot_pos, self.curr_point[:2])
        target_xy = self.predict_pos(self.curr_point, velocity, time)

        self.get_logger().info(
            f"ball_xy=({self.curr_point[0]:.2f},{self.curr_point[1]:.2f}) "
            f"v_xy=({velocity[0]:.2f},{velocity[1]:.2f}) T={time:.2f} -> target_xy=({target_xy[0]:.2f},{target_xy[1]:.2f})"
        )

        self.prev_point = self.curr_point
        self.prev_time = self.curr_time

        out = PoseStamped()
        out.header.frame_id = msg.header.frame_id
        out.header.stamp = msg.header.stamp
        out.pose.position.x = float(target_xy[0])
        out.pose.position.y = float(target_xy[1])
        out.pose.position.z = 0.0

        self.final_prediction_pub.publish(out)

def main(args=None):
    rclpy.init(args=args)
    node = TrashTrajectoryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
