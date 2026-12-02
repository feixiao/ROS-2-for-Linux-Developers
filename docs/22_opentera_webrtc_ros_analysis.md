# 第 22 章：开源方案拆解——`opentera-webrtc-ros` 架构、实现与时延评估

> **调研对象**：[`introlab/opentera-webrtc-ros`](https://github.com/introlab/opentera-webrtc-ros)（默认分支 `ros2`，适配 ROS 2 Humble；`ros1` 分支适配 Noetic）及其核心依赖 [`introlab/opentera-webrtc`](https://github.com/introlab/opentera-webrtc)。
>
> **项目背景**：由加拿大舍布鲁克大学 IntRoLab 实验室主导开发，隶属 OpenTera 远程康复与远程临场（Telepresence / Teleoperation）微服务生态，Apache-2.0 开源（其中 `OpenteraWebrtcNativeGStreamer` 组件为 LGPLv3）。

---

## 1. 整体定位与系统架构

`opentera-webrtc-ros` 是一套面向**远程临场 / 遥操作移动机器人**的 ROS 2 完整软件栈。其核心设计思路为：

- **传输层**：基于 Google 原生 C++ `libwebrtc`（封装于 `opentera-webrtc`），提供多路音视频流与 DataChannel 双向通信，并可选接入 GStreamer 硬件编解码。
- **控制与感知层**：通过标准 ROS 2 Topic / Service / Action 串联 RTAB-Map 建图定位、Nav2 导航、ODAS 声源定位、实时人脸跟踪裁剪、机载 Qt 触摸屏 UI 与 OpenTera 云端会话管理。
- **2D 地图轻量化遥操作**：不依赖 `rosbridge_suite` 或前端重型栅格/3D 渲染，而是由 `map_image_generator` 将地图、路径、雷达、地标、声源合成为一张 `BGR8` 图像，直接复用一条 WebRTC 视频流推送到浏览器。

```mermaid
flowchart LR
    subgraph Cloud["云端 / 信令与前端"]
        OT["OpenTera Cloud\n(opentera-teleop-service)"]
        SIG["WebRTC Signaling Server\n(Python, opentera-webrtc)"]
        WEB["Web 遥操作前端\n(Vue/TS, teleop-frontend)"]
    end

    subgraph Bridge["WebRTC 桥接层 (opentera_webrtc_ros)"]
        CLI["opentera_client_ros\n(aiohttp + Protobuf)"]
        SB["topic_streamer\n(RosStreamBridge)"]
        DC["data_channel_bridge\n(RosDataChannelBridge)"]
        JH["json_data_handler\n(RosJsonDataHandler)"]
    end

    subgraph Robot["机器人功能层 (ROS 2)"]
        MAP["map_image_generator\n(OpenCV + tf2)"]
        NAV["goal_manager / labels_manager\n(Nav2 Action + YAML DB)"]
        SLAM["RTAB-Map / Nav2 / ODAS"]
        FC["face_cropping\n(OpenCV / LibTorch + Kalman)"]
        GUI["opentera_webrtc_robot_gui\n(Qt5 Widgets/Charts)"]
        STAT["robot_status.py\n(psutil / iwconfig)"]
    end

    OT <-->|"HTTPS + WebSocket\n(Protobuf-JSON)"| CLI
    CLI -->|"OpenTeraEvent\n(Join/StopSession)"| SB
    CLI -->|"OpenTeraEvent"| DC
    WEB <-->|"信令 / SDP / ICE"| SIG
    SIG <-->|"IXWebSocket + HTTP ICE"| SB
    SIG <-->|"IXWebSocket + HTTP ICE"| DC
    WEB <-->|"WebRTC 音视频流\n(含 2D 地图视频流)"| SB
    WEB <-->|"WebRTC DataChannel\n(JSON 指令/状态)"| DC

    DC --> JH
    JH -->|"cmd_vel / waypoints / labels\nRTAB-Map & 地图视图服务"| NAV
    JH -->|"change_map_view / mode"| MAP
    NAV <-->|"NavigateToPose Action"| SLAM
    NAV <-->|"image_goal_to_map_goal"| MAP
    SLAM -->|"OccupancyGrid / Path / Scan / ODAS"| MAP
    MAP -->|"sensor_msgs/Image\n(地图视频流)"| SB
    SB <-->|"PeerImage / Image"| FC
    FC <--> GUI
    STAT -->|"RobotStatus / JSON"| GUI
    STAT --> DC
    STAT --> CLI
```

---

## 2. 仓库包与 Git Submodule 全景

仓库包含 **8 个 ROS 2 功能包**和 **3 个 Git Submodule**：

| 包 / Submodule | 语言 | 核心职责 | 底层技术 / 关键依赖 |
| :--- | :--- | :--- | :--- |
| `opentera_webrtc_ros` | C++17 / Python | WebRTC 音视频/数据桥接、JSON 指令分发、航点与语义标签导航 | `opentera-webrtc` (`libwebrtc` + GStreamer + `IXWebSocket` + `cpp-httplib` + BoringSSL), `nlohmann/json`, `cv_bridge`, `nav2_msgs` |
| `opentera_webrtc_ros_msgs` | IDL | 24 个 `.msg` + 3 个 `.srv` 接口定义 | `rosidl_default_generators`, `sensor_msgs`, `geometry_msgs`, `audio_utils_msgs` |
| `opentera_client_ros` | Python | OpenTera 云端设备客户端（登录、事件监听、状态上报、会话控制） | `aiohttp` (`asyncio` HTTP/WebSocket), `google.protobuf`, `opentera_protobuf_messages` |
| `opentera_protobuf_messages` | CMake / Proto | 编译 OpenTera Protobuf 协议为 Python 模块 | `protoc`, submodule `introlab/opentera_messages` |
| `map_image_generator` | C++17 | 渲染 2D 态势地图图像并完成像素↔地图坐标转换 | `OpenCV`, `tf2_ros`, `image_transport`, `rtabmap_msgs`, `odas_ros_msgs` |
| `face_cropping` | C++17 / Python | 实时最大人脸检测、卡尔曼平滑裁剪与亮度调节（含训练管线） | `OpenCV` (Haar/LBP), `LibTorch` + `TorchVision` (`small_yunet`), `OpenMP`/CUDA, PyTorch + MMDetection `SimOTA` |
| `opentera_webrtc_robot_gui` | C++17 | 机载端图形界面（多路视频通话、画中画、状态监控、硬件控制） | `Qt5` (`Core`, `Widgets`, `Gui`, `OpenGL`, `Charts`), `rclcpp` |
| `opentera_webrtc_demos` & `turtlebot3_beam_description` | XML / Python / URDF | 离线/在线/ODAS 演示、本机状态采集、仿真机器人模型 | Gazebo, TurtleBot3 Waffle, `rtabmap_ros`, `nav2`, `odas_ros`, `audio_utils`, `cv_camera`, `psutil`, submodule `opentera-webrtc-teleop-frontend` (Vue/TS) |

---

## 3. 各核心模块功能与底层实现

### 3.1 WebRTC 音视频与数据通道桥接（`opentera_webrtc_ros`）

底层通信全部基于 submodule `opentera-webrtc`，在 `CMakeLists.txt` 中默认启用 `OPENTERA_WEBRTC_ENABLE_GSTREAMER=ON`，链接 `OpenteraWebrtcNativeClient`、`OpenteraWebrtcNativeGStreamer`、`libwebrtc`、`BoringSSL`、`IXWebSocket` 与 `cpp-httplib`。

- **统一基类与双连接模式（`RosWebRTCBridge<T>`）**：
  - `is_stand_alone=true`（离线/独立模式）：按 ROS 参数直连本地 Python 信令服务器（`server_url` / `room_name` / `room_password`），启动时通过 HTTP 拉取 ICE 服务器列表后建立 WebRTC 连接。
  - `is_stand_alone=false`（云端模式）：订阅 `/events`（`OpenTeraEvent`），收到 `JoinSessionEvent` 时解析 `session_url` 动态加入会话，收到 `StopSessionEvent` 时断开连接。
- **音视频桥接节点 `topic_streamer`（`RosStreamBridge`）**：
  - **视频上/下行**：`RosVideoSource` 接收 `sensor_msgs/Image`，通过 `cv_bridge` 转为 `bgr8`（若为浮点深度图/单通道浮点图则以 `cv::minMaxIdx` 归一化到 8-bit 灰度再转 BGR，逻辑借鉴自 `RobotWebTools/webrtc_ros`）送入 `VideoSource::sendFrame`；远端视频帧回调封装为 `opentera_webrtc_ros_msgs/PeerImage`（带 `sender.id` 和 `sender.name`）发布至 `webrtc_image`。
  - **音频上/下行**：`RosAudioSource` 订阅 `audio_utils_msgs/AudioFrame`，**硬编码要求 48 kHz、单声道、`signed_16`**，通过 `AudioSourceConfiguration` 暴露 `libwebrtc` 音频处理参数（回声消除 AEC、自动增益 AGC、降噪 NS、高通滤波 HPF、声道交换、瞬态抑制、声卡延时补偿 `sound_card_total_delay_ms`，默认 40 ms）；远端音频分别输出按 Peer 区分的 `webrtc_audio`（`PeerAudio`）和混音后的 `audio_mixed`（`AudioFrame`）。
  - **硬件编解码加速**：通过 `OpenteraWebrtcNativeGStreamer` 提供自定义 GStreamer 编解码工厂，支持 Jetson（`nvv4l2h264enc`/`nvv4l2vp8enc`/`nvv4l2decoder`）、Raspberry Pi 4（`v4l2h264enc`/`v4l2h264dec`）、VA-API（`vaapi*`）及 macOS VideoToolbox（`vtenc_h264`/`vtdec`）。
- **数据通道桥接节点 `data_channel_bridge`（`RosDataChannelBridge`）**：
  - 封装 `opentera::DataChannelClient`，将 `webrtc_data_outgoing`（`std_msgs/String`）广播到所有已连接 Peer，同时将远端 DataChannel 文本消息包装为 `PeerData` 发布到 `webrtc_data_incoming`。

### 3.2 JSON 遥操作指令分发与导航/标签系统（`opentera_webrtc_ros`）

- **`json_data_handler`（`RosJsonDataHandler`）**：基于 `nlohmann/json` 监听 `webrtc_data`，按 `type` 字段解析并派发：
  - `velCmd` → 乘 `linear_multiplier` / `angular_multiplier`（默认 `0.15`）发布 `cmd_vel`（`geometry_msgs/Twist`）。
  - `start` / `stop` → 发布布尔控制话题启停导航。
  - `waypointArray` / `addLabel` / `editLabel` / `removeLabel` / `goToLabel` → 转发给导航与标签管理节点。
  - `action` / `changeMapView` → 异步调用 ROS 服务：`do_docking`、`/rtabmap/rtabmap/set_mode_localization`、`/rtabmap/rtabmap/set_mode_mapping`、`set_movement_mode`、`do_movement`、`change_map_view`，并内置 2 秒超时服务请求清理器。
  - `micVolume` / `enableCamera` / `volume` → 发布媒体控制话题。
- **`goal_manager.py` & `labels_manager.py`（复用 `libnavigation.py`）**：
  - `WaypointNavigationClient` 使用 `rclpy.action.ActionClient` 调用 Nav2 的 `navigate_to_pose`（`nav2_msgs/action/NavigateToPose`），顺序执行多航点任务；每到达一个航点即向前端回传 `{"type":"waypointReached", "waypointNumber": N}` 并通知地图移除该目标点。
  - `labels_manager.py` 使用 `YamlDatabase`（默认存储于 `~/.ros/labels.yaml`）持久化地标名称、描述及 `map` 帧位姿，周期性发布 `stored_labels`（给地图绘制）、`stored_labels_marker`（给 RViz）与 `stored_labels_text`（JSON 列表给 Web 前端），支持按名称发起导航。
  - 前端点击地图产生的是图像像素坐标，统一通过 `PoseWaypointConverter` 调用 `map_image_generator` 的 `image_goal_to_map_goal` 服务转换为 `map` 帧 `PoseStamped`。

### 3.3 2D 态势地图图像化与坐标反算（`map_image_generator`）

- **分层 OpenCV 渲染管线（`MapImageGenerator`）**：以配置刷新率循环绘制 7 个有序图层并经 `image_transport` 发布 `map_image`：
  1. `OccupancyGridImageDrawer`（占据栅格地图）
  2. `GlobalPathImageDrawer`（全局导航路径）
  3. `RobotImageDrawer`（基于 `tf2` 的机器人当前位姿）
  4. `LabelImageDrawer`（语义地标）
  5. `GoalImageDrawer`（待执行目标点）
  6. `LaserScanImageDrawer`（实时激光扫描点）
  7. `SoundSourceImageDrawer`（订阅 `odas_ros_msgs` 绘制声源方位）
- **视图模式与逆变换（`GoalConverter`）**：支持机器人居中随动（`centeredRobot=true`）与全局固定地图两种模式（经 `ChangeMapView` 服务切换）；收到像素坐标目标后，按当前模式反算至 `robot` 或 `map` 坐标系并通过 `tf2_ros::Buffer::transform` 对齐到 `map` 帧。

### 3.4 实时人脸检测与卡尔曼平滑裁剪（`face_cropping`）

- **双节点形态**：
  - `face_cropping_node`：订阅/发布单路 `sensor_msgs/Image`，用于本地相机发出流裁剪。
  - `face_cropping_webrtc_node`：订阅/发布 `PeerImage`，按 `sender.id` 维护独立的 `FaceCropper` 实例，并在收到 `STATUS_REMOTE_STREAM_REMOVED` 时自动释放。
- **检测模型与训练体系**：
  - **OpenCV 级联分类器**：`haarcascade_frontalface_default.xml`、`lbpcascade_frontalface_improved.xml`（零 LibTorch 依赖）。
  - **LibTorch 轻量检测器（`small_yunet_*`）**：基于 `YuNet` 裁剪并针对画面中较大目标优化（宽度倍率 0.25/0.5 × 输入分辨率 160/320/640）。`dnn_training/` 包含完整 PyTorch 训练代码：ImageNet 知识蒸馏 backbone、WIDER FACE（过滤小脸）检测训练、复用 MMDetection 的 `SimOTA` 正负样本分配器、EIoU + Sigmoid Focal Loss，以及 TorchScript 导出脚本。CMake 在 `x86_64` 平台自动拉取 LibTorch 与 TorchVision，Jetson 平台自动探测 NVIDIA PyTorch，支持 OpenMP 与 `FACE_CROPPER_USE_CUDA`。
- **帧间平滑机制（`FaceCropper`）**：每 2 帧执行一次人脸检测，选取面积最大且满足最小尺寸阈值的人脸，使用 4 个独立一维位置-速度卡尔曼滤波器（`FaceCropKalmanFilter` 滤波 `xCenter, yCenter, width, height`）消除裁剪框抖动；连续 10 帧丢失目标后重置跟踪状态，支持可选自动亮度补偿。

### 3.5 OpenTera 云端设备接入（`opentera_client_ros` & `opentera_protobuf_messages`）

- `opentera_protobuf_messages` 在构建期调用 `protoc` 编译 `opentera_messages/proto/*.proto` 生成 Python Protobuf 模块。
- `opentera_client_ros.py` 在独立线程中运行 `asyncio` 事件循环，使用 `aiohttp` 携带 JWT `client_token` 登录 `/api/device/login` 获取 `websocket_url` 并建立长连接：
  - 下行解析 Protobuf-JSON 封装的 9 类 `Any` 事件（`JoinSessionEvent`、`StopSessionEvent`、`DeviceEvent`、`ParticipantEvent`、`UserEvent`、`LeaveSessionEvent`、`JoinSessionReplyEvent`、`DatabaseEvent`、`LogEvent`），转换并发布为 ROS `OpenTeraEvent`。
  - 上行订阅 `/robot_status` 定时向 `/api/device/status` 上报遥测，订阅 `manage_session` 向 `/robot/api/session/manager` 发送会话停止请求。

### 3.6 机载端 Qt 图形界面（`opentera_webrtc_robot_gui`）

- 基于 Qt 5.12+（`Core`, `Widgets`, `Gui`, `OpenGL`, `Charts`）实现，`rclcpp` 回调线程与 Qt 主线程通过 `Qt::QueuedConnection` 信号槽解耦：
  - **视频布局**：空闲时全屏显示本地相机（`/front_camera/image_raw`）；收到 `STATUS_CLIENT_CONNECTED` 进入通话后，本地画面切换为可拖拽、可缩放、可调透明度的画中画窗口（`LocalCameraWindow`），主画面动态平铺所有远端 `PeerImage`（`ROSCameraView`）。
  - **遥测与控制**：订阅 `/robot_status` 显示电量、Wi-Fi 信号图标及 `QtCharts` 统计弹窗（`Statistics`）；工具栏按钮直接发布 `enable_face_cropping`、`mic_volume`、`enable_camera`、`volume`、`call_all`、`manage_session`；支持通过 `DeviceProperties.json` 按屏幕分辨率和物理对角线尺寸自适配 UI。

### 3.7 演示环境与外设生态（`opentera_webrtc_demos` & `turtlebot3_beam_description`）

- `opentera_webrtc_demos/CMakeLists.txt` 在构建时自动对 submodule `opentera-webrtc-teleop-frontend`（Vue + TypeScript）执行 `npm install && npm run build`，产物由本地信令服务器托管。
- 提供 `demo_offline`（独立信令）、`demo_online`（接入 OpenTera 云）和 `demo_odas`（接入 `odas_ros` + ReSpeaker 4 麦阵列 + PulseAudio 回声消除 `echocancel.sh`）三套完整启动编排。
- `robot_status.py` 利用 `psutil`、`os.statvfs`、`iwgetid`/`iwconfig`/`ip` 采集系统 CPU/内存/磁盘/Wi-Fi 速率（电池电量在演示脚本中为模拟循环值），同时发布至 `/robot_status`（供 Qt GUI 与云端）和 `/webrtc_data_outgoing`（供 Web 前端）。

---

## 4. 测试数据与视频传输时延评估

### 4.1 官方测试数据现状

经核查 `opentera-webrtc-ros`、`opentera-webrtc` 两个仓库的代码、README、CI 测试及 OpenTera 论文（[JOSS 2023, `10.21105/joss.05497`](https://joss.theoj.org/papers/10.21105/joss.05497.pdf) 及 `opentera-webrtc` 的 `joss-paper` 分支草稿）：

1. **官方未发布 WebRTC 视频/音频端到端传输时延 benchmark 数据**：
   - `opentera-webrtc` 内仅包含功能性单元测试/集成测试（GoogleTest C++、pytest Python、浏览器测试）以及一个 DataChannel 可靠性压测示例（`examples/cpp-data-channel-client-reliability-tests`）。
   - 用于辅助精确测量视频帧传输延迟的 NTP 时间戳回调参数需求（[`opentera-webrtc#151`](https://github.com/introlab/opentera-webrtc/issues/151)：*Add ntp time ms as video callback parameter*）目前仍停留在未合入分支/Open Issue 状态。
2. **仓库内唯一包含官方量化测试数据的模块是 `face_cropping`**（来源：`face_cropping/README.md`，测试平台：AMD Ryzen 7 3700X @ 30 Hz，评估集：WIDER FACE 中人脸宽/高均 ≥10% 的子集）：

| 模型 | 依赖 LibTorch | CPU 占用（%，100%=1核） | 内存（MB） | AP@0.25 | AP@0.50 | AP@0.75 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `haarcascade` | 否 | 220.4 | 299.7 | 0.5973 | 0.5649 | 0.0314 |
| `lbpcascade` | 否 | 154.7 | 299.1 | 0.4141 | 0.4014 | 0.0705 |
| `small_yunet_0.25_160` | 是 | 11.4 | 273.9 | 0.6896 | 0.4940 | 0.1298 |
| `small_yunet_0.25_320` | 是 | 16.7 | 276.4 | 0.7969 | 0.7019 | 0.2669 |
| `small_yunet_0.25_640` | 是 | 34.3 | 297.4 | 0.8266 | 0.7601 | 0.4237 |
| `small_yunet_0.5_160` | 是 | 12.7 | 274.4 | 0.7930 | 0.6834 | 0.3183 |
| `small_yunet_0.5_320` | 是 | 20.2 | 282.2 | 0.8622 | 0.8034 | 0.4840 |
| `small_yunet_0.5_640` | 是 | 50.1 | 315.8 | 0.8780 | 0.8466 | 0.6018 |

### 4.2 社区第三方视频传输时延实测

目前公开可查的端到端视频传输时延实测来自 [`opentera-webrtc-ros#95`](https://github.com/introlab/opentera-webrtc-ros/issues/95)（明尼苏达大学 CAV 车联网团队，FLIR Blackfly S GigE 工业相机，商用 5G + 公网 IP，经 `topic_streamer` 推流至远端操控台）：

| 方案 | 分辨率与帧率 | 实测单帧网络时延 | 备注 |
| :--- | :--- | :---: | :--- |
| **`opentera-webrtc-ros` (`topic_streamer`)** | 640×360 @ 20 FPS | **150 – 200 ms** | 经 ROS 2 原始图像话题 + `topic_streamer` |
| **浏览器 JS WebRTC 对照组** | 1024×768 @ 20 FPS | **50 – 60 ms** | 同相机、同 5G 网络环境，时延约为前者 1/3 |

> 注：该 Issue 处于 Open 状态，维护团队尚未给出官方回复。

### 4.3 源码级时延瓶颈拆解与优化空间

150–200 ms 并非 `libwebrtc` 协议栈的能力上限，直接核查 `RosStreamBridge.cpp`、`RosVideoSource.cpp`、`VideoSource.cpp`、`GStreamerEncoderPipeline.cpp`、`GStreamerVideoEncoder.cpp` 与 `H264GStreamerVideoEncoders.cpp`，可见 5 处明确的优化空间：

| 层级 | 源码现状 | 引入的问题 | 优化方式 | 预估收益 `[INFERENCE]` |
| :--- | :--- | :--- | :--- | :---: |
| **1. ROS 2 订阅 QoS 与 IPC** | `RosStreamBridge.cpp` 订阅 `ros_image` 仅传 `videoQueueSize()`（默认 `RELIABLE` QoS）；独立进程运行 | 原始图像经 DDS 序列化/反序列化，拥塞或抖动时触发可靠重传与排队 | 改用 `rclcpp::SensorDataQoS().keep_last(1)`（BestEffort）；与相机驱动合并为 **ComposableNode 进程内零拷贝**（或启用 Iceoryx 共享内存） | 10–30 ms |
| **2. CPU 色彩转换与多次深拷贝** | `RosVideoSource.cpp` 先 `cv_bridge` 转 `bgr8` → `VideoSource.cpp` 用 OpenCV 单线程 `COLOR_BGR2YUV_I420` → `webrtc::I420Buffer::Copy` → `GStreamerVideoEncoder.cpp` 再 `libyuv::I420Copy` 进 `GstBuffer` | 单帧经历 **3–4 次整帧拷贝 + 两次色彩空间转换**；且不支持直接订阅 `CompressedImage`（见 [`#92`](https://github.com/introlab/opentera-webrtc-ros/issues/92)） | 相机直接输出 `NV12`/`I420`/`YUYV`，在 `RosVideoSource` 用 `libyuv` 单次转入 `I420Buffer`（绕过 `bgr8` 与 `cv::cvtColor`）；或直接向 `GstBuffer` 零拷贝投喂 | 10–25 ms |
| **3. 编解码器与零延迟参数** | `RosNodeParameters.cpp` 默认 `force_gstreamer_hardware_acceleration=false`；`H264GStreamerVideoEncoders.cpp` 中：`vaapih264enc` 缺 `max-bframes=0`/`rate-control=cbr`，`nvv4l2h264enc` 缺 `preset-level=1`/`maxperf-enable=true`/`poc-type=2`，`vtenc_h264` 缺 `realtime=true`/`allow-frame-reordering=false`，`x264enc` 缺 `speed-preset=ultrafast`；且 4 个硬编码器 `GetEncoderInfo()` 均误将 `is_hardware_accelerated` 硬编码为 `false` | 软编码耗时长；若硬件编码默认开 B 帧或 lookahead，**20 FPS 下每攒 1 帧即 +50 ms** | 开启硬编码并强制 `H264`；补齐各平台**禁用 B 帧 / 低延迟 preset / 周期插 SPS-PPS**参数，并修正 `is_hardware_accelerated = true` | 30–80 ms |
| **4. GStreamer 队列与时钟对齐** | `GStreamerEncoderPipeline.cpp` 拼接了两个默认无上限 `queue`（默认最多缓冲 200 buffer / 1 s）；`RosVideoSource.cpp` 直接用 `msg->header.stamp` 喂给 `AdaptFrame` | 编码抖动时帧在 `queue` 内堆积；ROS 时钟域与 `libwebrtc` 的 `rtc::TimeMicros()` 不一致会抬高平滑与 JitterBuffer 估算 | 两个 `queue` 改为 `queue max-size-buffers=1 leaky=downstream`；帧时间戳经 `rtc::TimestampAligner` 对齐至单调时钟 | 10–30 ms |
| **5. 帧率底噪与接收端缓冲** | Issue #95 仅 20 FPS（帧间隔 50 ms）；Web 端默认走音画同步 JitterBuffer | 低帧率拉高采/编/解节拍；浏览器默认保留几十 ms 抗抖动缓冲 | 相机与编码提至 **30–60 FPS**；纯视频遥操作流在浏览器侧设置 `receiver.playoutDelayHint = 0` 与 `track.contentHint = 'motion'` | 20–50 ms |

**不同改造深度的预期收敛区间**：
- **仅调参（零改代码）**：开启 `force_gstreamer_hardware_acceleration:=true`、`forced_codecs:=['H264']`、`video_queue_size:=1`、`needs_denoising:=false` 并提至 30 FPS，可先消除软编码大头，但仍可能受硬件编码器默认 B 帧与队列影响。
- **小改 `opentera-webrtc-ros` + `opentera-webrtc`**：落实上表 1–5 项后，在 5G 自身 RTT 25–40 ms 约束下，端到端时延可压至 **60–90 ms**（接近同网 JS WebRTC 水平）`[INFERENCE]`。
- **架构级优化（< 60 ms / 多路高清 / 多监控端）**：视频绕开 ROS 2 原始图像 Topic 与纯 P2P Mesh，改为相机直连 GStreamer 硬件零拷贝管线 + SFU（如第 17 章 LiveKit 方案），ROS 2 仅负责控制指令与状态闭环。

### 4.4 为什么这些低延迟优化不是默认方案？

上游默认配置并非疏忽，而是由**业务定位、兼容性取舍与历史迁移**共同决定的：

1. **场景定位不同（远程康复/临场 vs. 高动态遥操）**：OpenTera 面向医院/养老远程康复与室内慢速临场机器人（见 JOSS 2023 论文），对 150–200 ms 时延容忍度高，更看重**音画同步、弱网不卡顿、画质稳定与开箱即用**。
2. **跨平台硬件加速碎片化**：Jetson（`nvv4l2`）、Intel/AMD（`vaapi`）、树莓派（`v4l2`）、macOS（`vtenc`）与无 GPU 开发机/容器差异极大，且不同 JetPack/驱动版本历史上频繁出现兼容问题（如 `#126`、`#128`）。默认关闭硬加速走 `libwebrtc` 软编解码，可保证任何环境编译完即可运行。
3. **通用接口优先于零拷贝**：`topic_streamer` 需同时承接普通相机、OpenCV 渲染的 `map_image_generator`、`face_cropping` 及浮点深度图。`opentera-webrtc` 将 `cv::Mat`（`BGR8`）定为统一 C++/Python 入口，用 2–3 次内存拷贝换取了接入任意图像源的低门槛；视频继续走 ROS Topic 也是为了保留在 ROS 计算图中随时插入 `face_cropping`、机载 Qt GUI 预览或 `rosbag2` 录制的灵活性。
4. **浏览器低延迟缓冲的副作用**：强压 `playoutDelayHint = 0` 会削弱抗抖动能力、增大弱网花屏/卡顿概率，且容易破坏有声通话的唇音同步，因此不适合作为通用视频会议默认项。
5. **历史迁移与上游移植遗留**：`RosStreamBridge` 传整数 `queue_size` 导致默认 `RELIABLE` QoS，源自从 ROS 1（`ros1` 分支）迁移到 ROS 2（`#82`）的直译写法；`GStreamerEncoderPipeline` 的双无界 `queue` 与各硬编码器未补齐零 B 帧参数（以及 `is_hardware_accelerated = false` 误写），则来自早期从 Apple WebCore 移植 GStreamer 编解码封装时的样板遗留。

---

## 5. 工程选型参考

- **值得直接复用/借鉴的设计**：
  - `map_image_generator`（2D 地图视频流 + 像素坐标反算服务）：在浏览器端极简实现交互式导航与地标管理，避开复杂 Web 3D/栅格同步。
  - `face_cropping`（蒸馏 `small_yunet` + 4 维卡尔曼平滑裁剪）：CPU 占用低至 11%~20%（单核占比），适合室内服务/临场机器人画面聚焦。
  - `OpenteraWebrtcNativeGStreamer` 思路：为原生 `libwebrtc` 注入 Jetson/VA-API/RPi4 硬件编解码工厂。
- **不建议直接照搬的场景**：
  - **高实时遥操作 / 自动驾驶接管（要求玻璃到玻璃时延 < 100 ms）**：应避免走 `ROS 2 原始图像 Topic → cv_bridge → BGR → I420` 长链路，优先采用第 17 章方案——相机直连 GStreamer 硬件零拷贝管线 + SFU（LiveKit）或可控低延迟 WebRTC 推流，同时单独保留 ROS 2 DataChannel / 控制闭环。
