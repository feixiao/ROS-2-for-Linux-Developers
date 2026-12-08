#!/usr/bin/env python3
"""
Gazebo Simulation Demo: Sensor Bridge Node
Bridges Gazebo sensors (Camera, Lidar, IMU) to ROS 2 topics.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan, Imu
from geometry_msgs.msg import Twist
from std_msgs.msg import Header


class GazeboSensorBridge(Node):
    """Bridge Gazebo sensors to ROS 2 topics."""

    def __init__(self):
        super().__init__('gazebo_sensor_bridge')

        # Camera publisher
        self.camera_pub = self.create_publisher(Image, 'camera/image_raw', 10)

        # Lidar publisher
        self.lidar_pub = self.create_publisher(LaserScan, 'scan', 10)

        # IMU publisher
        self.imu_pub = self.create_publisher(Imu, 'imu/data', 10)

        # Command subscriber
        self.cmd_sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.get_logger().info('Gazebo Sensor Bridge started')

    def cmd_vel_callback(self, msg):
        """Handle velocity command."""
        self.get_logger().info(
            f'Velocity command: linear={msg.linear.x:.2f}, angular={msg.angular.z:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = GazeboSensorBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()