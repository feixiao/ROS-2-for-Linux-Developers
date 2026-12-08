#!/usr/bin/env python3
"""
Sensor plugin configuration for Gazebo simulation.
Loads camera, lidar, and IMU plugins.
"""

PLUGIN_CONFIG = {
    'camera': {
        'plugin': 'libgazebo_ros_camera.so',
        'topic': 'camera/image_raw',
        'rate': 30.0
    },
    'lidar': {
        'plugin': 'libgazebo_ros_ray_sensor.so',
        'topic': 'scan',
        'rate': 10.0
    },
    'imu': {
        'plugin': 'libgazebo_ros_imu_sensor.so',
        'topic': 'imu/data',
        'rate': 50.0
    }
}

def load_plugins():
    """Load Gazebo sensor plugins."""
    return PLUGIN_CONFIG
