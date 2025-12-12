#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
import tf2_ros
import numpy as np
import transforms3d.euler as euler
from geometry_msgs.msg import TransformStamped, PoseStamped, Twist, PointStamped
from tf2_geometry_msgs.tf2_geometry_msgs import do_transform_pose
import time
#from trash_tracker.trash_tracker import trash_tracker

class TurtleBotController(Node):
    def __init__(self):
        super().__init__('turtlebot_controller')
        
        self.ar_frame = "ar_marker_1"
        self.camera_frame = "camera1"

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 1)

        self.sub = self.create_subscription(PoseStamped, '/final_trajectory_prediction', self.controller, 1)
        # self.timer = self.create_timer(0.1, self.controller)
        
        self.Kp = np.diag([2.0, 0.8])
        self.Kd = np.diag([-0.5, 0.5])
        self.Ki = np.diag([-0.1, 0.1])

    # ------------------------------------------------------------------
    # Main waypoint controller
    # ------------------------------------------------------------------
    def controller(self, msg: PoseStamped):
        x = msg.pose.position.x
        y = msg.pose.position.y

        yaw_err = np.arctan2(y, x)

        distance = math.sqrt(x*x + y*y)

        K1 = -0.3
        #ang_vel = K1 * yaw_err

        K2 = 1.0
        #lin_vel = K2 * distance * np.cos(yaw_err)

        # something suspicious from kat
        yaw_thresh = 0.25
        dist_thresh = 0.10

        print(f"x={x:.3f}, y={y:.3f}, yaw_err={yaw_err:.3f}, dist={distance:.3f}")

        if distance < dist_thresh:
            control_cmd = Twist()
            control_cmd.linear.x = 0.0
            control_cmd.angular.z = 0.0
            self.pub.publish(control_cmd)
            return
        # if abs(yaw_err) > yaw_thresh:
        #     lin_vel = 0.0
        #     ang_vel = K1 * yaw_err
        else:
            lin_vel = K2 * distance * np.cos(yaw_err)
            ang_vel = K1 * yaw_err
        print(f"lin_vel={lin_vel:.3f}, ang_vel{ang_vel:.3f}")
        
        print(f"x={x:.3f}, y={y:.3f}, yaw_err={yaw_err:.3f}, dist={distance:.3f}")

        control_cmd = Twist()
        control_cmd.linear.x = lin_vel
        control_cmd.angular.z = ang_vel
        self.pub.publish(control_cmd)
'''
    # ------------------------------------------------------------------
    # Callback when goal point is published
    # ------------------------------------------------------------------
    def planning_callback(self, msg: PointStamped):
        # try:
        #     goal_odom = self.tf_buffer.transform(msg, 'odom')
        # except Exception as e:
        #     self.get_logger().warn(f"Transform failed: {e}")
        #     self.goal_valid = False
        #     return
        self.goal = (msg.point.x, msg.point.y)
        self.goal_valid = True
        
        # trajectory = self.plan_curved_trajectory((msg.point.x, msg.point.y))

        # for waypoint in trajectory:
        #     self.get_logger().info(f"Waypoint: X: {waypoint[0]}, Y: {waypoint[1]}")
        #     self.controller(waypoint)

    def plan_curved_trajectory(self, goal):
        print(f"{goal}")
        curr_pos = self.get_current_position()
        waypoints = []P, '/trash_p
        num_waypoints = 5
        for i in range(num_waypoints):
            split = (i + 1) / (num_waypoints)
            waypoint_x = curr_pos[0] + split * (goal[0] - curr_pos[0])
            waypoint_y = curr_pos[1] + split * (goal[1] - curr_pos[1])
            waypoints.append((waypoint_x0.0, waypoint_y))
        return waypoints
    
    def get_current_position(self):
        print("curr")
        trans = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
        x = trans.transform.translation.x
        y = trans.transform.translation.y
        return (x, y)

    # ------------------------------------------------------------------
    # Utility
    # ------------------------------------------------------------------
    @staticmethod
    def _quat_from_yaw(yaw):
        """Return quaternion (x, y, z, w) from yaw angle."""
        return [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]
'''

# ----------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = TurtleBotController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
