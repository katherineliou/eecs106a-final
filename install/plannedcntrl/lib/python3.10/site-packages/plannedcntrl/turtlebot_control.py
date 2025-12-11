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

class TurtleBotController(Node):
    def __init__(self):
        super().__init__('turtlebot_controller')

        # Publisher and TF setup
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Controller gains
        self.Kp = np.diag([2.0, 0.8])
        self.Kd = np.diag([-0.5, 0.5])
        self.Ki = np.diag([-0.1, 0.1])

        # added
        self.Kp_lin = 0.8
        self.Kp_ang = 2.0
        self.goal = None
        self.goal_valid = False

        # Subscriber
        self.create_subscription(PointStamped, '/trash_position', self.planning_callback, 10)

        # added
        self.create_timer(0.05, self.controller)

        self.get_logger().info('TurtleBot controller node initialized.')

    # ------------------------------------------------------------------
    # Main waypoint controller
    # ------------------------------------------------------------------
    def controller(self):
        if not self.goal_valid or self.goal is None:
            self.pub.publish(Twist())       # stop if no ball detected
            return 

        try:
            trans = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
            return
        
        x1 = trans.transform.translation.x
        y1 = trans.transform.translation.y
        q = trans.transform.rotation

        roll, pitch, yaw = euler.quat2euler([q.w, q.x, q.y, q.z])
        targ_x, targ_y = self.goal

        dx = targ_x - x1
        dy = targ_y - y1

        x_err = dx * np.cos(yaw) + dy * np.sin(yaw)
        y_err = -dx * np.sin(yaw) + dy * np.cos(yaw)
        yaw_err = math.atan2(y_err, x_err)

        if abs(x_err) < 0.03 and abs(yaw_err) < 0.2:
            self.pub.publish(Twist())
            self.get_logger().info("Waypoint reached, moving to next.")
            return

        lin_vel = self.Kp_lin * x_err
        ang_vel = self.Kp_ang * yaw_err
        
        # clamp to reasonable speeds
        lin_vel = float(np.clip(lin_vel, -0.15, 0.15))
        ang_vel = float(np.clip(ang_vel, -1.0, 1.0))

        if x_err < 0:
            lin_vel = 0.0
        
        cmd = Twist()
        cmd.linear.x = lin_vel
        cmd.angular.z = ang_vel
        self.pub.publish(cmd)

        '''
        print("at all")
        x_err = 0
        yaw_err = 0

        # added
        Kp_lin = 0.8
        Kp_ang = 2.0


        while rclpy.ok():
            print("where")
            rclpy.spin_once(self, timeout_sec=0.1)
            # TODO: Transform the waypoint from the odom/world frame into the robot's base_link frame 
            # before computing errors — you'll need this so x_err and yaw_err are in the robot's coordinate system.
            print('0')
            trans = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            print('1')
            x1 = trans.transform.translation.x
            y1 = trans.transform.translation.y
            q = trans.transform.rotation

            # transforms3d expects [w, x, y, z]
            roll, pitch, yaw = euler.quat2euler([q.w, q.x, q.y, q.z])

            print("Waypoint", waypoint)
            targ_x, targ_y = waypoint
            # transformation = np.array([[np.cos(yaw), -np.sin(yaw), -x1],
            #                     [np.sin(yaw), np.cos(yaw), -y1],
            #                     [0, 0, 1]])
            # new_p = transformation @ np.array([targ_x, targ_y, 1])

            # added
            dx = targ_x - x1
            dy = targ_y - y1
            x_err = dx * np.cos(yaw) + dy * np.sin(yaw)
            y_err = -dx * np.sin(yaw) + dy * np.cos(yaw)
            yaw_err = math.atan2(y_err, x_err)

            print('error:', x_err, yaw_err)
            #TODO: Calculate x and yaw errors! 
            # x_err, dx_err = new_p[0], x_err - new_p[0]
            # yaw_err, dyaw_err = yaw, yaw_err - yaw


            if abs(x_err) < 0.03 and abs(yaw_err) < 0.2:
                self.get_logger().info("Waypoint reached, moving to next.")
                return

            # delta_vec = np.array([x_err, yaw_err])
            # d_err = np.array([dx_err, dyaw_err])
            # output_vec = self.Kp @ delta_vec + self.Kd @ d_err

            # added
            lin_vel = Kp_lin * x_err
            ang_vel = Kp_ang * yaw_err
            
            # clamp to reasonable speeds
            lin_vel = float(np.clip(lin_vel, -0.15, 0.15))
            ang_vel = float(np.clip(ang_vel, -1.0, 1.0))
            

            control_cmd = Twist()
            # control_cmd.linear.x = output_vec[0]
            # control_cmd.angular.z = output_vec[1]

            # added
            control_cmd.linear.x = lin_vel
            control_cmd.angular.z = ang_vel


            self.pub.publish(control_cmd)

            time.sleep(0.1)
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
        waypoints = []
        num_waypoints = 5
        for i in range(num_waypoints):
            split = (i + 1) / (num_waypoints)
            waypoint_x = curr_pos[0] + split * (goal[0] - curr_pos[0])
            waypoint_y = curr_pos[1] + split * (goal[1] - curr_pos[1])
            waypoints.append((waypoint_x, waypoint_y))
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
