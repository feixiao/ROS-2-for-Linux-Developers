# 第 23 章：Gazebo 仿真深度集成 — 物理引擎、传感器仿真与 ROS 2 桥接

> **前置要求**：已掌握第 20 章（仿真框架选型与 MuJoCo/Isaac Lab 桥接）与第 13 章（ros2_control 硬件抽象层）。
>
> **本章定位**：第 20 章教你在四引擎矩阵中做选型决策，本章深入 Gazebo（gz-sim）的完整工作流——从 SDF/URDF 模型构建、传感器插件配置、到 `ros2_control` 实时闭环控制。与 MuJoCo 的"共享库即硬件"不同，Gazebo 采用**进程间通信**架构：仿真器作为独立进程运行，通过 ROS 2 话题/服务/动作与控制器交互，形成完整的"仿真→控制→决策"闭环。

---

## 23.1 Gazebo 架构：gz-sim 进程模型与插件体系

### 23.1.1 三层层级：物理引擎 → 仿真器 → ROS 2 桥接

Gazebo（现称 `gz-sim`，Ignition Gazebo）采用经典的**客户端-服务器**架构，但与传统 ROS 2 的"节点图"模型不同，它引入了**仿真世界（World）**与**模型（Model）**的显式层级。Gazebo 的物理引擎（gz physics）支持多种后端：ODE、Bullet、Dart，可插拔切换。

```
+-----------------------------------------------------------+
|          Gazebo 进程模型（gz-sim 独立进程）                 |
|  World (SDF/URDF)                                         |
|    ├─ Model (Link + Joint + Sensor)                        |
|    │   ├─ Link: base_link, wheel_left, wheel_right           |
|    │   ├─ Joint: continuous (wheel), fixed (sensor mount)    |
|    │   └─ Sensor: camera, lidar, imu, gps                   |
|    └─ Plugin: gz-sim-physics, gz-sim-rendering              |
+-----------------------------------------------------------+
                ↕  ROS 2 话题/服务/动作 桥接
+-----------------------------------------------------------+
|          ROS 2 控制层（rclpy / rclcpp 节点）                |
|  Controller Manager → SystemInterface → Hardware Interface  |
+-----------------------------------------------------------+
```

**关键区别**：
- **MuJoCo**：编译为 `libmujoco.so`，通过 `dlopen` 加载，控制器代码直接调用 `mj_step()` 函数，**零 IPC 开销**。
- **Gazebo**：独立进程运行，通过 DDS/RTPS 话题通信，**有约 1–2 ms 的序列化延迟**，但生态更成熟（原生 ROS 2 插件、Nav2/MoveIt 无缝集成）。

**选型黄金法则**：
- 做 **RL 策略训练**（需要高频步进、GPU 并行）→ MuJoCo 或 Isaac Lab。
- 做 **全系统集成测试**（Nav2 导航、传感器时间戳、TF 树）→ Gazebo（ROS 2 原生生态）。

**传感器仿真（sensor simulation）**：Gazebo 原生支持 Camera、Lidar、IMU 等传感器仿真（gz sensor），通过插件发布标准 ROS 2 消息类型。渲染引擎（gz rendering）支持 EGL 离屏渲染（offscreen）与 Xvfb 软件渲染。

### 23.1.2 SDF vs URDF：模型描述语言对比

Gazebo 支持两种模型描述格式，二者各有优劣：

| 特性 | SDF (Simulation Description Format) | URDF (Unified Robot Description Format) |
|---|---|---|
| **语法复杂度** | 复杂（XML 嵌套深、属性多） | 简洁（扁平化、易读） |
| **物理属性** | 原生支持（惯性张量、摩擦力、阻尼） | 需扩展（`<gazebo>` 标签） |
| **传感器建模** | 原生支持（camera, lidar, imu） | 需插件（`gazebo_ros_camera` 等） |
| **ROS 2 生态** | 原生（gz-sim 直接加载） | 需转换（`urdf2sdf` 或运行时解析） |

**工程实践**：
- **快速原型**：用 URDF（与 ROS 2 生态兼容性好，`xacro` 宏支持参数化）。
- **生产部署**：用 SDF（物理属性更精确，传感器仿真更完整）。

**转换工具**：
```bash
# URDF → SDF
gz sdf -p robot.urdf > robot.sdf

# SDF → URDF（需安装 `sdf2urdf` 工具）
sdf2urdf robot.sdf > robot.urdf
```

---

## 23.2 World File 语法：场景构建与物理属性

### 23.2.1 World File 结构：模型、光照与物理引擎

World file（`.world` 文件）定义仿真场景（world building），包含三类元素：
1. **模型（Model）**：机器人、障碍物、地形。
2. **光照（Light）**：点光源、方向光、环境光。
3. **物理引擎（Physics）**：ODE、Bullet、Dart 可插拔。

**最小可用 World File**：
```xml
<?xml version="1.0"?>
<sdf version="1.6">
  <world name="default">
    <!-- 1. 物理引擎配置 -->
    <physics type="ode">
      <max_step_size>0.001</max_step_size>  <!-- 1kHz 步进频率 -->
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <!-- 2. 地面（无限大平面） -->
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <script>
              <uri>file://media/materials/scripts/Gazebo.material</uri>
              <name>Gazebo/Grey</name>
            </script>
          </material>
        </visual>
      </link>
    </model>

    <!-- 3. 光源 -->
    <include>
      <uri>model://sun</uri>
    </include>
  </world>
</sdf>
```

### 23.2.2 地形与障碍物：Terrain 与 Obstacle 建模

**地形（Terrain）**：
- **平面地形**：使用 `<plane>` 几何体（如上例）。
- **起伏地形**：使用 `<heightmap>` 几何体，支持 DEM（数字高程模型）导入。

```xml
<link name="terrain">
  <collision name="collision">
    <geometry>
      <heightmap>
        <uri>file://path/to/dem.png</uri>  <!-- 灰度图，白色=高，黑色=低 -->
        <size>100 100 10</size>           <!-- x, y, z 缩放（米） -->
        <pos>0 0 0</pos>
      </heightmap>
    </geometry>
  </collision>
</link>
```

**障碍物（Obstacle）**：
- **静态障碍物**：`<static>true</static>`，不受力矩影响。
- **动态障碍物**：`<static>false</static>`，可被推动或受重力影响。

```xml
<model name="obstacle">
  <static>false</static>  <!-- 动态障碍物 -->
  <link name="link">
    <collision name="collision">
      <geometry>
        <box>
          <size>0.5 0.5 1.0</size>
        </box>
      </geometry>
    </collision>
    <inertial>
      <mass>10.0</mass>  <!-- kg -->
      <inertia>
        <ixx>0.83</ixx>
        <iyy>0.83</iyy>
        <izz>0.83</izz>
      </inertia>
    </inertial>
  </link>
</model>
```

---

## 23.3 传感器仿真：Camera、Lidar、IMU 插件配置

### 23.3.1 Camera 插件：`gz-sim-camera` 与图像发布

Gazebo 原生支持 Camera 传感器仿真（camera plugin），发布 `sensor_msgs/Image` 话题。Lidar plugin 和 IMU plugin similarly 提供激光扫描与惯性测量数据。

Gazebo 原生支持 Camera 传感器仿真，发布 `sensor_msgs/Image` 话题。

**URDF 中的 Camera 配置**：
```xml
<gazebo reference="camera_link">
  <sensor type="camera" name="camera_sensor">
    <update_rate>30.0</update_rate>
    <camera>
      <horizontal_fov>1.047</horizontal_fov>  <!-- 60 度 -->
      <image>
        <width>640</width>
        <height>480</height>
      </image>
      <clip>
        <near>0.1</near>
        <far>100</far>
      </clip>
    </camera>
    <plugin name="camera_controller" filename="libgazebo_ros_camera.so">
      <robotNamespace>/</robotNamespace>
      <cameraName>camera</cameraName>
      <imageTopicName>image_raw</imageTopicName>
      <cameraInfoTopicName>camera_info</cameraInfoTopicName>
      <frameName>camera_link</frameName>
    </plugin>
  </sensor>
</gazebo>
```

**Launch 文件中的 Camera 插件加载**：
```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-file', 'robot.urdf', '-entity', 'my_robot'],
            output='screen'
        )
    ])
```

### 23.3.2 Lidar 插件：`gz-sim-gpu-lidar` 与激光扫描

Gazebo 支持 2D/3D Lidar 仿真，发布 `sensor_msgs/LaserScan` 或 `sensor_msgs/PointCloud2` 话题。

**2D Lidar 配置**：
```xml
<gazebo reference="lidar_link">
  <sensor type="ray" name="lidar_sensor">
    <pose>0 0 0.1 0 0 0</pose>  <!-- x y z roll pitch yaw -->
    <visualize>false</visualize>
    <update_rate>10</update_rate>  <!-- 10 Hz -->
    <ray>
      <scan>
        <horizontal>
          <samples>360</samples>  <!-- 360 线 -->
          <resolution>1</resolution>
          <min_angle>-3.14159</min_angle>
          <max_angle>3.14159</max_angle>
        </horizontal>
      </scan>
      <range>
        <min>0.1</min>
        <max>12.0</max>  <!-- 最大探测距离 12m -->
        <resolution>0.01</resolution>
      </range>
    </ray>
    <plugin name="gz::sim::plugins::RaySensorComponent" filename="libgazebo_ros_ray_sensor.so">
      <robotNamespace>/</robotNamespace>
      <topicName>scan</topicName>
      <frameName>lidar_link</frameName>
    </plugin>
  </sensor>
</gazebo>
```

**3D Lidar（GPU 加速）**：
```xml
<sensor type="gpu_ray" name="gpu_lidar">
  <ray>
    <scan>
      <horizontal><samples>1024</samples></horizontal>
      <vertical><samples>64</samples></vertical>
    </scan>
    <range><min>0.5</min><max>30.0</max></range>
  </ray>
  <plugin name="gpu_lidar" filename="libgazebo_ros_gpu_lidar.so"/>
</sensor>
```

### 23.3.3 IMU 插件：`gz-sim-imu` 与姿态估计

IMU（惯性测量单元）发布 `sensor_msgs/Imu` 话题，包含角速度与线加速度。

```xml
<gazebo reference="imu_link">
  <sensor type="imu" name="imu_sensor">
    <update_rate>50</update_rate>  <!-- 50 Hz -->
    <imu>
      <angular>
        <x><noise><type> gaussian </type><mean>0.0</mean><stddev>0.0002</stddev></noise></x>
        <y><noise><type> gaussian </type><mean>0.0</mean><stddev>0.0002</stddev></noise></y>
        <z><noise><type> gaussian </type><mean>0.0</mean><stddev>0.0002</stddev></noise></z>
      </angular>
      <linear>
        <x><noise><type> gaussian </type><mean>0.0</mean><stddev>0.01</stddev></noise></x>
        <y><noise><type> gaussian </type><mean>0.0</mean><stddev>0.01</stddev></noise></y>
        <z><noise><type> gaussian </type><mean>0.0</mean><stddev>0.01</stddev></noise></z>
      </linear>
    </imu>
    <plugin name="imu_plugin" filename="libgazebo_ros_imu_sensor.so">
      <robotNamespace>/</robotNamespace>
      <topicName>imu/data</topicName>
      <frameName>imu_link</frameName>
    </plugin>
  </sensor>
</gazebo>
```

---

## 23.4 ros2_control 桥接：SystemInterface 与硬件抽象

### 23.4.1 架构：Gazebo 作为"虚拟硬件接口"

Gazebo 通过 `ros2_control` 的 `SystemInterface` 插件与控制器交互，形成完整的控制闭环：

```
+-----------------------------------------------------------+
|          Gazebo 仿真进程                                 |
|  Physics Engine (ODE/Bullet/Dart)                        |
|    ├─ State: joint_position, joint_velocity               |
|    └─ Command: joint_effort (力矩指令)                     |
+-----------------------------------------------------------+
                ↕  ros2_control 桥接
+-----------------------------------------------------------+
|          ROS 2 控制层                                    |
|  Controller Manager                                       |
|    ├─ JointStateController (位置/速度控制)                 |
|    ├─ DifferentialDriveController (差速转向)               |
|    └─ AckermannDriveController (阿克曼转向)                |
+-----------------------------------------------------------+
```

**关键接口**：
- **`hardware_interface::SystemInterface`**：Gazebo 实现此接口，暴露关节状态与力矩指令。
- **`joint_state_publisher`**：发布 `sensor_msgs/JointState` 话题，供控制器读取当前关节状态。

### 23.4.2 URDF 中的 `ros2_control` 配置

```xml
<robot name="diff_bot">
  <!-- 1. 基础刚体结构 -->
  <link name="base_link">
    <visual>
      <geometry>
        <box size="0.6 0.4 0.2"/>
      </geometry>
    </visual>
  </link>

  <!-- 2. ros2_control 硬件抽象 -->
  <ros2_control name="GazeboSimSystem" type="system">
    <hardware>
      <plugin>gazebo_ros/OpenHardware</plugin>
    </hardware>
    <joint name="left_wheel_joint">
      <command_interface name="velocity">
        <param name="min">-10.0</param>
        <param name="max">10.0</param>
      </command_interface>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
    <joint name="right_wheel_joint">
      <command_interface name="velocity">
        <param name="min">-10.0</param>
        <param name="max">10.0</param>
      </command_interface>
      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
</robot>
```

### 23.4.3 Launch 文件：启动 Gazebo 与控制器

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. 启动 Gazebo 仿真
        ExecuteProcess(
            cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_init.so',
                 '-s', 'libgazebo_ros_factory.so', 'world.sdf'],
            output='screen'
        ),

        # 2. 生成机器人
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=['-file', 'robot.urdf', '-entity', 'my_robot'],
            output='screen'
        ),

        # 3. 启动控制器
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[{'diff_bot': {
                'ros__parameters': {
                    'left_wheel_joint': {'command_interface': 'velocity'},
                    'right_wheel_joint': {'command_interface': 'velocity'}
                }
            }}],
            output='screen'
        )
    ])
```

---

## 23.5 Headless 渲染：EGL、Xvfb 与 NVIDIA Container Toolkit

### 23.5.1 无头渲染的三种方案

在生产环境中，Gazebo 常需在无显示器的服务器上运行（Headless），有三种方案：

| 方案 | 适用场景 | 性能 | 复杂度 |
|---|---|---|---|
| **EGL (NVIDIA)** | GPU 加速渲染（Isaac Sim、Omniverse） | ⚡⚡⚡ 最高 | 中（需 NVIDIA Container Toolkit） |
| **Xvfb (软件渲染)** | CPU 渲染（轻量级测试） | ⚡ 低 | 低（纯软件） |
| **OSMesa (离屏渲染)** | 服务器批量渲染 | ⚡⚡ 中 | 高（需编译 Mesa） |

### 23.5.2 EGL 无头渲染配置（NVIDIA GPU）

**Dockerfile 示例**：
```dockerfile
FROM nvidia/cuda:11.8-devel-ubuntu22.04

# 1. 安装 Gazebo 与 NVIDIA 驱动
RUN apt-get update && apt-get install -y \
    gazebo \
    nvidia-container-toolkit \
    libegl1-mesa-dev

# 2. 设置环境变量
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics
ENV __GLX_VENDOR_LIBRARY_NAME=nvidia
ENV EGL_PLATFORM=surfaceless

# 3. 启动 Gazebo（无头模式）
CMD ["gazebo", "--verbose", "-s", "libgazebo_ros_init.so"]
```

**docker-compose.yml 示例**：
```yaml
version: '3.8'
services:
  gazebo:
    image: gazebo-sim:latest
    runtime: nvidia  # 启用 NVIDIA GPU
    environment:
      - NVIDIA_VISIBLE_DEVICES=all
      - DISPLAY=  # 清空 DISPLAY，强制无头
    volumes:
      - ./worlds:/root/.gazebo/models
    command: gazebo --verbose world.sdf
```

### 23.5.3 Xvfb 软件渲染配置（CPU）

**安装 Xvfb**：
```bash
sudo apt-get install -y xvfb
```

**启动 Gazebo（通过 Xvfb）**：
```bash
# 1. 启动虚拟帧缓冲
Xvfb :99 -screen 0 1024x768x24 &

# 2. 设置 DISPLAY 环境变量
export DISPLAY=:99

# 3. 启动 Gazebo
gazebo --verbose world.sdf
```

**注意事项**：
- Xvfb 使用软件渲染（CPU），性能较低（约 10–20 FPS）。
- 适用于轻量级测试（如单元测试、CI/CD 流水线）。

---

## 23.6 Spawn Robot 工作流：从 URDF 到仿真

### 23.6.1 Spawn 流程：加载模型 → 初始化物理 → 启动控制器

**完整 Spawn 工作流**：
```bash
# 1. 启动 Gazebo（加载 World）
gazebo world.sdf &

# 2. 等待 Gazebo 启动完成
sleep 5

# 3. Spawn 机器人（从 URDF/SDF 文件）
ros2 run gazebo_ros spawn_entity.py \
  -file robot.urdf \
  -entity my_robot \
  -x 0 -y 0 -z 1.0  # 初始位置 (x, y, z)

# 4. 启动控制器
ros2 run controller_manager ros2_control_node \
  --param-file controllers.yaml
```

### 23.6.2 `spawn_entity.py` 脚本详解

`gazebo_ros` 包提供 `spawn_entity.py` 脚本，用于将 URDF/SDF 模型加载到 Gazebo 中。

**核心逻辑**：
```python
#!/usr/bin/env python3
import sys
import rclpy
from gazebo_msgs.srv import SpawnEntity

def main():
    rclpy.init()
    node = rclpy.create_node('spawn_entity')
    client = node.create_client(SpawnEntity, '/spawn_entity')

    # 等待服务可用
    client.wait_for_service()

    # 构造请求
    request = SpawnEntity.Request()
    request.name = 'my_robot'
    request.xml = open('robot.urdf').read()
    request.initial_pose.position.x = 0.0
    request.initial_pose.position.y = 0.0
    request.initial_pose.position.z = 1.0

    # 调用服务
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)

    if future.result() is not None:
        print('Spawn successful')
    else:
        print('Spawn failed')

if __name__ == '__main__':
    main()
```

### 23.6.3 `joint_state_publisher` 与状态发布

`joint_state_publisher` 发布 `sensor_msgs/JointState` 话题，供控制器读取当前关节状态。

**Launch 文件中的配置**：
```python
Node(
    package='joint_state_publisher',
    executable='joint_state_publisher',
    parameters=[{'rate': 50.0}],  # 50 Hz 发布频率
    output='screen'
)
```

**输出的消息格式**：
```yaml
# sensor_msgs/JointState
header:
  stamp: 12345.67890
  frame_id: base_link
name: ['left_wheel_joint', 'right_wheel_joint']
position: [0.0, 0.0]
velocity: [1.0, 1.0]
effort: [0.0, 0.0]
```

---

## 23.7 本章总结

### 23.7.1 核心要点回顾

1. **架构**：Gazebo 采用进程间通信，通过 ROS 2 话题/服务/动作与控制器交互，有约 1–2 ms 的序列化延迟。
2. **模型描述**：SDF（原生、物理属性精确）vs URDF（简洁、ROS 2 生态兼容）。
3. **传感器仿真**：Camera、Lidar、IMU 插件发布标准 ROS 2 消息类型。
4. **ros2_control 桥接**：通过 `SystemInterface` 插件暴露关节状态与力矩指令。
5. **Headless 渲染**：EGL（GPU 加速）、Xvfb（软件渲染）、OSMesa（离屏渲染）。
6. **Spawn 工作流**：加载模型 → 初始化物理 → 启动控制器。

### 23.7.2 选型决策矩阵

| 需求 | 推荐方案 |
|---|---|
| **RL 策略训练**（高频步进、GPU 并行） | MuJoCo 或 Isaac Lab |
| **全系统集成测试**（Nav2、传感器时间戳、TF 树） | Gazebo（ROS 2 原生生态） |
| **快速原型验证**（5 分钟上手） | PyBullet |
| **生产部署**（工业级稳定性） | Gazebo（社区成熟、文档完善） |

### 23.7.3 进阶学习路径

1. **深入物理引擎**：阅读 ODE/Bullet/Dart 的官方文档，理解接触力学与摩擦模型。
2. **传感器噪声建模**：学习高斯噪声、偏置漂移、温度补偿的仿真方法。
3. **多机器人仿真**：掌握 Gazebo 的命名空间隔离与 TF 树管理。
4. **Sim2Real 迁移**：研究域随机化（Domain Randomization）与系统辨识（System Identification）。