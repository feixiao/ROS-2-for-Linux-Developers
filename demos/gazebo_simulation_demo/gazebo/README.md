# Gazebo Simulation Demo Plugins

This directory contains Gazebo plugin configurations for the simulation demo.

## Plugin Configuration

The demo uses three main Gazebo plugins:

1. **Camera Plugin** (`libgazebo_ros_camera.so`)
   - Publishes `sensor_msgs/Image` on `camera/image_raw`
   - 30 Hz update rate, 640x480 resolution

2. **Lidar Plugin** (`libgazebo_ros_ray_sensor.so`)
   - Publishes `sensor_msgs/LaserScan` on `scan`
   - 10 Hz update rate, 360 samples, 12m max range

3. **IMU Plugin** (`libgazebo_ros_imu_sensor.so`)
   - Publishes `sensor_msgs/Imu` on `imu/data`
   - 50 Hz update rate

## Plugin Loading

Plugins are loaded via the URDF/xacro configuration in `config/robot.urdf.xacro`.
