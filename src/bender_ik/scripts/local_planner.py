#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import PoseStamped, Point
import tf_transformations as tf
from utils import bender_solution
import numpy as np
from scipy.spatial.transform import Rotation as R

class LocalPlanner(Node):
    def __init__(self):
        super().__init__('local_planner')

        self._fk_publisher = self.create_publisher(PoseStamped, 'eef_pose', 1)

        # Subscriber for joint states
        self._joint_state_subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_states_callback,
            1)
        

        # Subscriber for joint states
        self.plan_subscription = self.create_subscription(
            Float64MultiArray,
            '/goal_pos',
            self.ik_solution,
            1)
        

        self._joint_states = None

        self.expected_order = [
            "l1l_to_base_link", 
            "l2l_to_l1l", 
            "l3l_to_l2l", 
            "l4l_to_l3l", 
            "l5l_to_l4l", 
            "l6l_to_l5l"
        ]

        self.bender = bender_solution()
        self.current_goal = None
        
    def _joint_states_callback(self, msg):
        name_to_index = {name: i for i, name in enumerate(msg.name)}

        try:
            ordered_positions = [msg.position[name_to_index[joint]] for joint in self.expected_order]
        except KeyError as e:
            self.get_logger().error(f"Missing joint in JointState: {e}")
            return
        
        self._joint_states = ordered_positions
        self.bender.update(self._joint_states)
        self.pub_pose()

    def ik_solution(self,msg):
        if len(msg.data) != 6:
            self.get_logger().warn("Goal must be a list of 6 floats (x, y, z, pitch, roll, yaw)")
            return
        
        goal_pos = tuple(msg.data)
        print(goal_pos)
        
        if self.current_goal == goal_pos:
            self.get_logger().info("Same goal as current, ignoring")
            return

        self.current_goal = goal_pos

        goal_config = self.bender.compute_ik(goal_pos[0:3],goal_pos[3:6])

        print(goal_config)

    def pub_pose(self):

        if self._joint_states is None:
            return 

        self.eef_position, self.eef_quaternion = self.bender.get_pose()

        eef_pose = PoseStamped()
        eef_pose.header.stamp = self.get_clock().now().to_msg()
        eef_pose.header.frame_id = "base_link" 

        eef_pose.pose.position.x = self.eef_position[0]
        eef_pose.pose.position.y = self.eef_position[1]
        eef_pose.pose.position.z = self.eef_position[2]

        eef_pose.pose.orientation.x = self.eef_quaternion[0]
        eef_pose.pose.orientation.y = self.eef_quaternion[1]
        eef_pose.pose.orientation.z = self.eef_quaternion[2]
        eef_pose.pose.orientation.w = self.eef_quaternion[3]

        self._fk_publisher.publish(eef_pose)


def main(args=None):
    rclpy.init(args=args)

    lp = LocalPlanner()

    rclpy.spin(lp)

    lp.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
