#!/usr/bin/env python3
"""
Integration test for Gazebo simulation demo.
Verifies that sensor topics are published and robot can be controlled.
"""

import unittest
import rclpy
from sensor_msgs.msg import Image, LaserScan, Imu
from geometry_msgs.msg import Twist


class TestGazeboIntegration(unittest.TestCase):
    """Test Gazebo sensor integration."""

    def setUp(self):
        """Initialize ROS 2 node."""
        rclpy.init()
        self.node = rclpy.create_node('test_gazebo_integration')

    def tearDown(self):
        """Shutdown ROS 2 node."""
        self.node.destroy_node()
        rclpy.shutdown()

    def test_camera_topic(self):
        """Test that camera topic is published."""
        cache = {}

        def camera_callback(msg):
            cache['last_msg'] = msg

        sub = self.node.create_subscription(Image, 'camera/image_raw', camera_callback, 10)

        # Wait for message
        import time
        time.sleep(1.0)

        self.assertIn('last_msg', cache)
        self.assertEqual(cache['last_msg'].width, 640)

    def test_lidar_topic(self):
        """Test that Lidar topic is published."""
        cache = {}

        def lidar_callback(msg):
            cache['last_msg'] = msg

        sub = self.node.create_subscription(LaserScan, 'scan', lidar_callback, 10)

        # Wait for message
        import time
        time.sleep(1.0)

        self.assertIn('last_msg', cache)
        self.assertEqual(len(cache['last_msg'].ranges), 360)

    def test_imu_topic(self):
        """Test that IMU topic is published."""
        cache = {}

        def imu_callback(msg):
            cache['last_msg'] = msg

        sub = self.node.create_subscription(Imu, 'imu/data', imu_callback, 10)

        # Wait for message
        import time
        time.sleep(1.0)

        self.assertIn('last_msg', cache)
        self.assertTrue(hasattr(cache['last_msg'], 'orientation'))

    def test_command_velocity(self):
        """Test that velocity command can be published."""
        cache = {}

        def cmd_callback(msg):
            cache['last_msg'] = msg

        sub = self.node.create_subscription(Twist, 'cmd_vel', cmd_callback, 10)

        # Wait for message
        import time
        time.sleep(1.0)

        self.assertIn('last_msg', cache)
        self.assertEqual(cache['last_msg'], 0.0)


if __name__ == '__main__':
    unittest.main()
