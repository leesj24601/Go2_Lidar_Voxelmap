#!/usr/bin/env python3
"""
ROS 2 node that reads robot state from shared file and publishes JointState/Odometry/TF.
This runs with system Python to use ROS 2 Humble libraries.

Usage:
    source /opt/ros/humble/setup.bash
    /usr/bin/python3 robot_state_publisher_node.py
"""

import json
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class RobotStatePublisherNode(Node):
    def __init__(self):
        super().__init__('go2_state_publisher')

        # Publishers
        self.joint_state_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # State file path
        self.state_file = "/dev/shm/go2_robot_state.json"

        # Timer for publishing (50 Hz)
        self.timer = self.create_timer(0.02, self.publish_state)

        self.get_logger().info("Go2 State Publisher started")
        self.get_logger().info(f"Reading from: {self.state_file}")

    def publish_state(self):
        try:
            with open(self.state_file, 'r') as f:
                state = json.load(f)
        except (FileNotFoundError, json.JSONDecodeError):
            return

        now = self.get_clock().now().to_msg()

        # Publish JointState
        js = JointState()
        js.header.stamp = now
        js.header.frame_id = "base"
        js.name = state["joint_names"]
        js.position = state["joint_pos"]
        js.velocity = state["joint_vel"]
        js.effort = [0.0] * len(js.name)
        self.joint_state_pub.publish(js)

        # Publish Odometry
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base"

        # Position
        odom.pose.pose.position.x = state["root_pos"][0]
        odom.pose.pose.position.y = state["root_pos"][1]
        odom.pose.pose.position.z = state["root_pos"][2]

        # Orientation (Isaac uses [w, x, y, z], but sometimes [x, y, z, w]. Try [x,y,z,w] fix)
        quat = state["root_quat"]
        
        # Quaternion Swap Fix: Assume input is [x, y, z, w]
        odom.pose.pose.orientation.x = quat[0]
        odom.pose.pose.orientation.y = quat[1]
        odom.pose.pose.orientation.z = quat[2]
        odom.pose.pose.orientation.w = quat[3]

        # Velocity
        odom.twist.twist.linear.x = state["root_lin_vel"][0]
        odom.twist.twist.linear.y = state["root_lin_vel"][1]
        odom.twist.twist.linear.z = state["root_lin_vel"][2]
        odom.twist.twist.angular.x = state["root_ang_vel"][0]
        odom.twist.twist.angular.y = state["root_ang_vel"][1]
        odom.twist.twist.angular.z = state["root_ang_vel"][2]

        self.odom_pub.publish(odom)

        # Publish TF: odom -> base
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base"

        t.transform.translation.x = state["root_pos"][0]
        t.transform.translation.y = state["root_pos"][1]
        t.transform.translation.z = state["root_pos"][2]

        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]

        self.tf_broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = RobotStatePublisherNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
