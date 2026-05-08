#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry


class PerimeterGoalPublisher(Node):
    def __init__(self):
        super().__init__('perimeter_goal_publisher')

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # 绕房间一圈的目标点，根据 room_world_open.world 设置
        self.waypoints = [
            (6.0, 2.5),
            (6.0, -4.0),
            (-7.0, -4.0),
            (-7.0, 2.5),
            (6.0, 2.5),
        ]

        self.current_index = 0
        self.goal_sent = False

        self.current_x = 0.0
        self.current_y = 0.0
        self.has_odom = False

        self.goal_tolerance = 0.3

        # 延迟几秒，等 Gazebo、odom、VFH 节点启动完成
        self.timer = self.create_timer(2.0, self.timer_callback)

        self.get_logger().info('Perimeter goal publisher started.')

    def yaw_to_quaternion(self, yaw):
        qz = math.sin(yaw * 0.5)
        qw = math.cos(yaw * 0.5)
        return qz, qw

    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.has_odom = True

    def publish_goal(self):
        if self.current_index >= len(self.waypoints):
            self.get_logger().info('All perimeter goals finished.')
            return

        x, y = self.waypoints[self.current_index]

        # 朝向下一个目标点
        if self.current_index < len(self.waypoints) - 1:
            next_x, next_y = self.waypoints[self.current_index + 1]
            yaw = math.atan2(next_y - y, next_x - x)
        else:
            yaw = 0.0

        qz, qw = self.yaw_to_quaternion(yaw)

        goal = PoseStamped()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = 'odom'

        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = 0.0

        goal.pose.orientation.x = 0.0
        goal.pose.orientation.y = 0.0
        goal.pose.orientation.z = qz
        goal.pose.orientation.w = qw

        self.goal_pub.publish(goal)
        self.goal_sent = True

        self.get_logger().info(
            f'Published goal {self.current_index + 1}/{len(self.waypoints)}: '
            f'x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}'
        )

    def timer_callback(self):
        if not self.has_odom:
            self.get_logger().info('Waiting for odom...')
            return

        if self.current_index >= len(self.waypoints):
            return

        if not self.goal_sent:
            self.publish_goal()
            return

        goal_x, goal_y = self.waypoints[self.current_index]
        dist = math.hypot(goal_x - self.current_x, goal_y - self.current_y)

        self.get_logger().info(
            f'Current goal {self.current_index + 1}: '
            f'robot=({self.current_x:.3f}, {self.current_y:.3f}), '
            f'goal=({goal_x:.3f}, {goal_y:.3f}), '
            f'dist={dist:.3f}, tolerance={self.goal_tolerance:.3f}'
        )

        if dist <= self.goal_tolerance:
            self.get_logger().info(
                f'Reached goal {self.current_index + 1}, distance={dist:.3f}'
            )

            self.current_index += 1
            self.goal_sent = False

            if self.current_index >= len(self.waypoints):
                self.get_logger().info('Perimeter loop completed.')
                return
            
            self.publish_goal()


def main(args=None):
    rclpy.init(args=args)
    node = PerimeterGoalPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
