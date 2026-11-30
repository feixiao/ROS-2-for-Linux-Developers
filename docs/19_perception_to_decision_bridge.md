# 第 19 章：从感知到决策 — 深度学习模型在 ROS 2 中的生产级集成

> **前置要求**：已掌握第 11 章（tf2 + 视觉管道 V4L2/DMABUF）与第 13 章（ros2_control 实时控制），以及第 3 章（Topic/Service/Action 通信范式）。
>
> **本章定位**：第 11 章教你把图像从相机传到 GPU 显存（零拷贝管道），第 13 章教你把速度指令写入电机（实时闭环）。本章填补中间的**黑盒**——**当 GPU 推理完成、模型输出检测框 / 语义分割 / 控制量时，如何以工业级可靠性将这些决策信号注入 ROS 2 控制层？**

---

## 19.1 推理引擎的 ROS 2 集成架构

在 Linux 系统工程师眼中，一个部署在机器人上的目标检测或语义分割模型**不是一个独立的算法脚本，而是一个具有确定性延迟与资源约束的生产服务**。

```
+-----------------------------------------------------------+
|              业务调度系统 / 决策层 (非实时)                 |
|  Nav2 / 行为树 / 策略网络 (1~20 Hz)                       |
+-----------------------------------------------------------+
                             | 推理请求 (Service / Action)
                             v
+-----------------------------------------------------------+
|          推理服务节点 (Inference Server Node)             |
|  - ONNX Runtime / TensorRT / OpenVINO 推理引擎           |
|  - 模型预热、显存池、预热 Batch 队列                      |
|  - 推理结果 → geometry_msgs/PolygonStamped 等标准化输出    |
+-----------------------------------------------------------+
                             |
          +-------------------+------------------+
          v                   v                  v
+-----------------+  +------------------+  +------------------+
| 目标检测 (YOLO)  |  | 语义分割 (DeepLab)|  | 策略网络 (RL/VLA)|
| ONNX / TensorRT |  | ONNX Runtime     |  | TorchScript / ONNX|
+-----------------+  +------------------+  +------------------+
          |                   |                  |
          +-------------------+------------------+
                              |
                              v
+-----------------------------------------------------------+
|              ros2_control 控制接口层 (1kHz)                |
|  - JointTrajectoryController / DiffDriveController          |
|  - 决策信号 → 关节命令指针 / cmd_vel 话题                   |
+-----------------------------------------------------------+
```

### 关键系统约束

| 约束 | 数值 | 对 ROS 2 架构的影响 |
|---|---|---|
| 推理延迟 | 3~50 ms (GPU) | 不能阻塞 1kHz 控制循环，必须异步 |
| 推理抖动 (Jitter) | ±5~20 ms | 必须做时间戳对齐 (tf2::MessageFilter) |
| GPU 显存 | 4~8 GB (Jetson) | 多模型共存需做显存池管理 (mmap) |
| 帧率吞吐 | 15~60 FPS | 需做异步批处理 (Batching Queue) |
| 电源约束 | 15~45W (嵌入式) | CPU 利用率直接影响散热风扇噪音与功耗 |

### 19.1.1 模型加载策略：延迟初始化与显存管理

工业级部署**绝不**在节点构造函数中加载模型。原因：

1. **冷启动耗时**：ONNX Runtime 加载模型 + 构建执行会话需 500ms~3s，阻塞整个节点生命周期。
2. **显存碎片**：频繁热加载/卸载模型会导致 CUDA 显存碎片化，长期运行后 OOM。
3. **生命周期管理**：模型应在 `on_configure` 阶段加载，在 `on_cleanup` 阶段释放（与 Lifecycle Node 状态机对齐）。

```cpp
#include <rclcpp/lifecycle/lifecycle_node.hpp>
#include <onnxruntime_cxx_api.h>

class InferenceNode : public rclcpp::LifecycleNode {
public:
  void on_configure(const rclcpp::LifecycleNode::CallbackHandle& handle) override {
    // 模型加载耗时 500ms~3s，放在生命周期配置阶段执行
    auto model_path = get_parameter("model_path").as_string();
    session_ = std::make_unique<Ort::Session>(
      env_, model_path.c_str(), Ort::SessionOptions{});

    // 预取输入/输出张量的元数据 (名、形状、维度)
    input_names_.resize(session_->GetInputCount());
    output_names_.resize(session_->GetOutputCount());
    for (size_t i = 0; i < session_->GetInputCount(); ++i) {
      input_names_[i] = session_->GetInputNameAllocated(i, allocator_).get();
    }
  }

  // 激活：准备推理缓冲区 (预分配避免运行时分配)
  void on_activate(const rclcpp::LifecycleNode::CallbackHandle&) override {
    const auto& input_shape = session_->GetInputTypeInfo(0).GetTensorTypeInfo().GetShape();
    // 预分配 GPU 缓存区 (假设固定输入尺寸 640x640x3)
    const size_t buffer_size = 640 * 640 * 3 * sizeof(float);
    cudaMalloc(&input_buffer_, buffer_size);
    cudaMalloc(&output_buffer_, output_size_);
  }

  void on_cleanup(const rclcpp::LifecycleNode::CallbackHandle&) override {
    cudaFree(input_buffer_);
    cudaFree(output_buffer_);
    session_.reset();
  }

  // 释放：清理所有资源
  void on_deactivate(const rclcpp::LifecycleNode::CallbackHandle&) override {}
  void on_shutdown(const rclcpp::LifecycleNode::CallbackHandle&) override {}

private:
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "inference_node"};
  std::unique_ptr<Ort::Session> session_;
  Ort::AllocatorWithDefaultOptions allocator_;
  std::vector<std::string> input_names_, output_names_;
  void* input_buffer_ = nullptr;
  void* output_buffer_ = nullptr;
};
```

### 19.1.2 异步推理服务：避免阻塞 ROS 2 事件循环

推理节点必须在独立的异步线程池中进行推理，**绝不**在 ROS 2 的 Executor 回调中同步阻塞推理：

```cpp
#include <rclcpp/callback_group.hpp>
#include <std_srvs/srv/trigger.hpp>

class AsyncInferenceNode : public rclcpp::Node {
public:
  AsyncInferenceNode() : Node("async_inference_node") {
    // 创建独立回调组：推理服务与数据订阅解耦
    inference_callback_group_ = create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

    // 推理服务（异步响应，不阻塞调用方）
    serve_trigger_ = create_service<std_srvs::srv::Trigger>(
      "/run_inference",
      std::bind(&AsyncInferenceNode::on_inference_request, this, _1, _2),
      rclcpp::ServiceOptions{}
        .callback_group(inference_callback_group_));

    // 图像订阅：推入异步推理队列，由独立线程池处理
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", 10,
      std::bind(&AsyncInferenceNode::on_image_received, this, _1));

    // 发布检测结果（Topic，高频推送）
    detection_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/detections", 10);

    // 启动异步推理线程池（2 个线程，对应 Jetson 的 2 个 GPU 引擎）
    for (int i = 0; i < 2; ++i) {
      inference_workers_.emplace_back(&AsyncInferenceNode::inference_loop, this);
    }
  }

private:
  void on_image_received(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
    // 入队：零拷贝，仅传递共享指针 + 时间戳
    inference_queue_.push(InferenceTask{
      .image = msg,
      .enqueue_time = now(),
      .frame_id = msg->header.frame_id
    });
  }

  void on_inference_request(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    // 同步调用：直接取队列最新帧推理 (用于手动触发)
    auto task = inference_queue_.try_pop_latest();
    if (!task) {
      res->success = false;
      res->message = "No image in queue";
      return;
    }
    res->success = process_image(*task);
  }

  void inference_loop() {
    while (rclcpp::ok()) {
      auto task = inference_queue_.try_pop();
      if (task) {
        process_image(*task);
      } else {
        std::this_thread::yield(); // 空转时让出 CPU
      }
    }
  }

  bool process_image(const InferenceTask& task) {
    // 1. CPU → GPU 拷贝 (DMA/DMABUF 直通)
    // 2. ONNX/TensorRT 推理 (3~50ms)
    // 3. 后处理：NMS 过滤、坐标转换回原始图像空间
    // 4. 构建检测结果并发布
    auto markers = build_detection_markers(task);
    detection_pub_->publish(std::move(markers));
    return true;
  }

  // 异步推理队列：无锁环形队列（与第 13 章 SPSC 队列同一原理）
  struct InferenceTask {
    sensor_msgs::msg::Image::ConstSharedPtr image;
    rclcpp::Time enqueue_time;
    std::string frame_id;
  };

  LockFreeQueue<InferenceTask> inference_queue_;
  std::vector<std::thread> inference_workers_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr serve_trigger_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr detection_pub_;
  rclcpp::CallbackGroup::SharedPtr inference_callback_group_;
};
```

**核心设计原则**：

- **图像入队是异步非阻塞的**：相机回调在 50ms 内返回，绝不等待推理完成。
- **推理线程池独立于 Executor**：推理线程与 ROS 2 Executor 线程完全隔离，推理卡顿不会影响控制循环。
- **结果以 Topic 发布**：检测框以 `visualization_msgs::MarkerArray` 推送，下游决策节点按需消费。

---

## 19.2 多传感器融合感知：时空对齐与联合推理

单个传感器（相机或激光雷达）的感知是不充分的。工业级方案采用**多传感器前融合（Early Fusion）**，将多路传感器数据在输入层对齐后送入多模态模型。

### 19.2.1 时间对齐：message_filters 联合订阅

激光雷达 10Hz、相机 30Hz，两个数据流的时间戳不可能完全重合。使用 `message_filters` 实现**最接近时间戳的联合订阅**：

```cpp
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>

class MultiSensorFusionNode : public rclcpp::Node {
public:
  MultiSensorFusionNode() : Node("multisensor_fusion_node") {
    // 1. 原始订阅适配器
    image_sub_.subscribe(this, "/camera/image_raw", 10);
    pointcloud_sub_.subscribe(this, "/lidar/points", 10);

    // 2. 最接近时间戳同步器：允许 5ms 时间窗口对齐
    using SyncPolicy = message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::Image, sensor_msgs::msg::PointCloud2>;
    synchronizer_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
      SyncPolicy(5), // 5ms 时间窗口
      image_sub_, pointcloud_sub_);

    // 3. 联合订阅回调：保证图像与点云在同一时刻采集
    synchronizer_->registerCallback(
      std::bind(&MultiSensorFusionNode::on_fused_input, this, _1, _2));
  }

private:
  void on_fused_input(
      const sensor_msgs::msg::Image::ConstSharedPtr img,
      const sensor_msgs::msg::PointCloud2::ConstSharedPtr pc) {
    // 输入层融合：将点云投影到图像像素 → (x, y, z, r, g, b) 张量
    auto tensor = project_pc_to_image(*pc, *img);
    // 送入推理引擎...
  }

  message_filters::Subscriber<sensor_msgs::msg::Image> image_sub_;
  message_filters::Subscriber<sensor_msgs::msg::PointCloud2> pointcloud_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> synchronizer_;
};
```

### 19.2.2 空间对齐：tf2 坐标系的联合投影

时间对齐后，必须处理**空间坐标变换**。相机与激光雷达安装在不同位置，同一障碍物在两个传感器中的坐标不同：

```cpp
// 将点云中的障碍物点投影到相机图像平面
cv::Mat project_pc_to_image(
    const sensor_msgs::msg::PointCloud2& pc,
    const sensor_msgs::msg::Image& img) {

  // 1. 查找该时刻激光雷达到相机的坐标变换
  tf2::Stamped<tf2::Transform> transform;
  tf_buffer_->lookupTransform(
    "camera_link", "laser_frame",
    pc.header.stamp, transform);

  // 2. 逐点投影 (SIMD 优化)
  auto output = cv::Mat::zeros(img.height, img.width, CV_8UC3);
  for (const auto& pt : get_points(pc)) {
    // 雷达坐标 → 相机坐标
    tf2::Vector3 point3D(pt.x, pt.y, pt.z);
    point3D = transform * point3D;

    // 相机内参投影 (K 矩阵)
    float u = K_(0,0) * point3D.x() / point3D.z() + K_(0,2);
    float v = K_(1,1) * point3D.y() / point3D.z() + K_(1,2);

    if (u >= 0 && u < img.width && v >= 0 && v < img.height) {
      output.at<cv::Vec3b>(static_cast<int>(v), static_cast<int>(u)) =
        cv::Vec3b(img.data[v * img.step + u * 3],
                  img.data[v * img.step + u * 3 + 1],
                  img.data[v * img.step + u * 3 + 2]);
    }
  }
  return output;
}
```

### 19.2.3 多传感器前融合架构

将激光雷达的深度信息（$x, y, z$）与相机的 RGB 信息（$r, g, b$）在输入层合并为 6 通道张量：

```
原始输入 → 张量拼接 (6 通道) → 卷积神经网络 → 检测/分割输出
  RGB        RGB                    ?
  Depth      Depth
```

- **输入层**：$640 \times 640 \times 6$ 张量（RGB + Depth）。
- **卷积层**：多尺度特征提取（FPN 架构）。
- **检测头**：YOLO 检测框 $(x, y, w, h, \text{class}, \text{conf})$。

这种融合方式在自动驾驶、仓储 AGV 和扫地机器人中已得到广泛验证。

---

## 19.3 决策注入控制层：从推理结果到 ros2_control 执行器

推理完成不是终点——**推理结果的执行必须通过 ros2_control 注入物理世界**。这是感知→决策闭环中最关键也最容易被忽视的一环。

### 19.3.1 目标检测 → 路径重规划

典型场景：机器人正在导航，检测器发现前方有**新障碍物**（如临时堆放的货物箱）。

```cpp
class DetectionToNavigationBridge : public rclcpp::Node {
public:
  DetectionToNavigationBridge() : Node("detection_to_nav_bridge") {
    // 订阅检测结果（Topic，由推理节点发布）
    detection_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      "/detections", 10,
      std::bind(&DetectionToNavigationBridge::on_detections, this, _1));

    // 发布重新规划请求（Action，通知 Nav2 重新搜索路径）
    nav_action_client_ = nav2_actions::ActionClient::make_shared_ptr(this);
  }

private:
  void on_detections(const visualization_msgs::msg::MarkerArray::ConstSharedPtr msg) {
    for (const auto& marker : msg->markers) {
      // 从检测框提取障碍物中心点
      float obstacle_x = (marker.points[0].x + marker.points[1].x) / 2.0f;
      float obstacle_y = (marker.points[0].y + marker.points[1].y) / 2.0f;

      // 发布到 Nav2 的代价地图更新接口
      update_costmap_with_obstacle(obstacle_x, obstacle_y);

      // 请求全局重新规划（Action，异步可取消）
      auto goal = nav2_msgs::action::NavigateToPose::Goal();
      goal.pose.header.frame_id = "map";
      goal.pose.pose.position.x = obstacle_x;
      goal.pose.pose.position.y = obstacle_y;
      nav_action_client_->async_send_goal(goal,
        [](const rclcpp::ActionClient<nav2_msgs::action::NavigateToPose>::WrappedGoal& wg) {
          // 确认规划已接受
        },
        [](const rclcpp::ActionClient<nav2_msgs::action::NavigateToPose>::WrappedFeedback& wf) {
          // 更新导航进度反馈
        },
        [](const rclcpp::ActionClient<nav2_msgs::action::NavigateToPose>::WrappedResult& wr) {
          // 导航完成或中断处理
        });
    }
  }

  void update_costmap_with_obstacle(float x, float y) {
    // 向 Nav2 代价地图注入临时障碍物（Keep-out 区域）
    auto request = std::make_shared<nav2_msgs::srv::UpdateCostmap::Request>();
    request->obstacle_x = x;
    request->obstacle_y = y;
    request->radius = 0.5f; // 障碍物影响半径
    costmap_client_->async_send_request(request);
  }

  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr detection_sub_;
  rclcpp::ActionClient<nav2_msgs::action::NavigateToPose>::SharedPtr nav_action_client_;
  rclcpp::Client<nav2_msgs::srv::UpdateCostmap>::SharedPtr costmap_client_;
};
```

### 19.3.2 策略网络 → ros2_control 关节命令注入

这是**从感知到决策到执行的完整闭环**：策略网络（如 PPO 训练出的控制策略）的推理输出直接写入 ros2_control 的命令接口指针。

```cpp
// 策略推理 → ros2_control 联合节点
class PolicyControllerNode : public rclcpp::Node {
public:
  PolicyControllerNode() : Node("policy_controller_node") {
    // 1. 订阅决策信号（如目标位置 / 视觉检测的障碍物信息）
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/detected_goal", 5,
      std::bind(&PolicyControllerNode::on_goal, this, _1));

    // 2. 订阅传感器状态（tf2 转换后的当前位姿）
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 50,
      std::bind(&PolicyControllerNode::on_odometry, this, _1));

    // 3. 高频执行控制策略 (20Hz 非实时控制循环)
    controller_timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&PolicyControllerNode::control_loop, this));

    // 4. 通过 ros2_control 接口发布命令 (通过 Service 或话题下发)
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
  }

private:
  void control_loop() {
    // 1. 获取当前机器人位姿 (通过 tf2 时间旅行查询)
    auto tf = tf_buffer_->lookupTransform("base_link", "map",
      rclcpp::Time(0), rclcpp::Duration::from_seconds(0.5));

    // 2. 构建观测向量 (State Vector)
    Eigen::VectorXd state(6);
    state << tf.transform.translation.x,
             tf.transform.translation.y,
             tf.transform.translation.z,
             tf.transform.rotation.w, // 四元数
             tf.transform.rotation.x,
             tf.transform.rotation.y;

    // 3. 策略网络推理 → 输出控制量 (action)
    auto action = policy_model_.forward(state.data());

    // 4. 构建 Twist 消息 → 写入 ros2_control 控制器
    auto cmd = geometry_msgs::msg::TwistStamped();
    cmd.header.frame_id = "base_link";
    cmd.header.stamp = now();
    cmd.twist.linear.x = std::clamp(action[0], -1.0, 1.0);  // 线速度
    cmd.twist.angular.z = std::clamp(action[1], -2.0, 2.0);  // 角速度

    cmd_pub_->publish(cmd);
  }

  void on_goal(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
    target_goal_ = *msg;
  }

  void on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    current_odom_ = *msg;
  }

  // 策略模型（TorchScript / ONNX）
  PolicyModel policy_model_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr controller_timer_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Buffer::SharedPtr tf_buffer_;

  geometry_msgs::msg::PoseStamped target_goal_;
  nav_msgs::msg::Odometry current_odom_;
};
```

### 19.3.3 直接注入 ros2_control 命令接口指针

在**实时控制回路**中，策略网络可以**直接操作 ros2_control 的命令接口指针**，绕过 ROS 2 话题序列化开销：

```cpp
// 实时策略注入节点 (在 ros2_control 硬件插件内部调用)
class RealtimePolicyInjector : public hw::SystemInterface {
public:
  bool init(const std::string& robot_hw_name,
            const xmlrpcpp::XmlRpc::XmlRpcValue& config) override {
    // 从 URDF 获取命令接口指针 (与 ros2_control 生命周期对齐)
    velocity_cmd_ = get_command_interface("left_wheel_joint/velocity");
    position_state_ = get_state_interface("left_wheel_joint/position");
    return velocity_cmd_ != nullptr && position_state_ != nullptr;
  }

  void update(const rclcpp::Time& time, const rclcpp::Duration& period) override {
    // 1. 读当前状态 (非实时线程通过 SPSC 队列下发策略输出)
    double current_pos = position_state_ ? position_state_->get().value : 0.0;

    // 2. 策略推理 (轻量化轻量策略，< 0.5ms 推理)
    double target_vel = policy_model_.forward(current_pos);

    // 3. 直接写入 ros2_control 命令接口指针 (零序列化)
    if (velocity_cmd_) {
      velocity_cmd_->get().value = std::clamp(target_vel, -10.0, 10.0);
    }
  }

private:
  ros2_control::hw::InterfaceConfiguration* velocity_cmd_ = nullptr;
  ros2_control::hw::InterfaceConfiguration* position_state_ = nullptr;
  LightweightPolicyModel policy_model_;
};
```

**注意**：在 `update()` 方法中执行策略推理必须极其轻量（< 0.5ms），否则会影响 1kHz 控制循环。对于重型模型（如 YOLO），应通过非实时线程将推理结果经 SPSC 队列下发，由策略节点在控制循环外处理。

---

## 19.4 推理即服务：资源管理与错误恢复

工业场景中，推理服务需要像其他后台服务一样具备**生命周期管理、健康检查和自动恢复**能力。

### 19.4.1 推理服务的生命周期与自动重启

```cpp
class RobustInferenceNode : public rclcpp::Node {
public:
  RobustInferenceNode() : Node("robust_inference_node") {
    // 提供推理服务 (Service)，供其他节点调用
    serve_model_ = create_service<my_robot_interfaces::srv::RunInference>(
      "/run_inference",
      std::bind(&RobustInferenceNode::on_run_inference, this, _1, _2));

    // 健康检查服务
    serve_health_ = create_service<std_srvs::srv::Trigger>(
      "/inference_health",
      std::bind(&RobustInferenceNode::on_health_check, this, _1, _2));

    // 自动重启机制：推理失败时自动恢复
    health_timer_ = create_wall_timer(
      std::chrono::seconds(30),
      std::bind(&RobustInferenceNode::health_check_loop, this));
  }

private:
  void on_run_inference(
      const std::shared_ptr<my_robot_interfaces::srv::RunInference::Request> req,
      std::shared_ptr<my_robot_interfaces::srv::RunInference::Response> res) {
    try {
      // 执行推理
      res->result = run_model(req->data);
      res->success = true;
      last_inference_time_ = now();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Inference failed: %s", e.what());
      res->success = false;
      res->error_message = e.what();
    }
  }

  void on_health_check(
      const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
    // 检查模型会话状态、显存使用、最近推理时间
    auto info = session_->GetModelMetadata();
    res->success = (now() - last_inference_time_).seconds() < 60.0;
    res->message = res->success ? "OK" : "Model stale";
  }

  void health_check_loop() {
    // 每 30 秒检查一次：模型是否仍在运行
    // 如果推理节点崩溃或模型会话失效，尝试自动重启模型
    if (!session_ || !is_model_loaded_) {
      RCLCPP_WARN(get_logger(), "Model not loaded, attempting reload...");
      try_reload_model();
    }
  }

  void try_reload_model() {
    try {
      session_ = std::make_unique<Ort::Session>(env_, current_model_path_, Ort::SessionOptions{});
      is_model_loaded_ = true;
      RCLCPP_INFO(get_logger(), "Model reloaded successfully: %s", current_model_path_.c_str());
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "Model reload failed, will retry in 30s");
    }
  }

  rclcpp::Service<my_robot_interfaces::srv::RunInference>::SharedPtr serve_model_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr serve_health_;
  rclcpp::TimerBase::SharedPtr health_timer_;
  rclcpp::Time last_inference_time_;
  bool is_model_loaded_ = false;
  std::string current_model_path_;
};
```

### 19.4.2 GPU 资源管理与多模型共存

在嵌入式 GPU（如 Jetson Orin NX，8GB 显存）上运行多个模型（检测 + 分割 + 策略），必须做**显存隔离管理**：

```bash
# 使用 CUDA_VISIBLE_DEVICES 隔离推理容器的 GPU 访问
docker run --gpus '"device=0"' \
  -e CUDA_VISIBLE_DEVICES=0 \
  ros2_inference_node

# 或使用 cgroups 限制 GPU 显存使用上限
sudo cgcreate -g gpu:/inference
echo 4096 > /sys/fs/cgroup/gpu/inference/memory.limit_in_bytes
```

### 19.4.3 推理超时与降级策略

当推理服务不可用时，机器人必须能**降级运行**，而非完全失控：

| 推理状态 | 降级策略 |
|---|---|
| **正常运行** | 正常执行决策注入 ros2_control |
| **推理延迟 > 200ms** | 使用上一帧推理结果（Hold Last Result） |
| **推理连续失败 3 次** | 切换到安全模式：降低速度，保持当前航向 |
| **模型加载失败** | 完全退出安全模式：紧急制动 + 上报远程监控 |

---

## 19.5 端到端 VLA 推理集成：视觉语言行动模型在 ROS 2 中的部署

Vision-Language-Action (VLA) 模型（如 OpenVLA、ACT、π₀）是具身智能的前沿架构，直接从传感器输入（图像 + 语言指令）输出控制信号（机械臂关节角度 / 底盘速度）。在 ROS 2 中部署 VLA 模型需要特别处理**流式输入**和**高频控制**之间的矛盾。

### 19.5.1 VLA 推理服务节点架构

```
+-----------------------------------------------------------+
|              用户下达语言指令 (Topic)                      |
|  "Pick up the red block" (std_msgs/String)                |
+-----------------------------------------------------------+
                             |
                             v
+-----------------------------------------------------------+
|          VLA 推理节点 (VLA Inference Node)                |
|  - 订阅图像 (sensor_msgs/Image) + 语言指令 (std_msgs/String)|
|  - 文本编码 (Tokenizer) + 视觉编码 (ViT)                   |
|  - 多模态融合 (Cross-Attention)                            |
|  - 控制信号解码 (MLP Head) → Twist / JointTrajectory       |
+-----------------------------------------------------------+
                             |
                             v
+-----------------------------------------------------------+
|              ros2_control 控制接口 (1kHz)                 |
|  控制信号以 10Hz 下发，ros2_control 以 1kHz 执行           |
+-----------------------------------------------------------+
```

### 19.5.2 VLA 推理节点的 ROS 2 集成

```cpp
class VLADeploymentNode : public rclcpp::Node {
public:
  VLADeploymentNode() : Node("vla_deployment_node") {
    // 1. 图像订阅（高频输入，30Hz）
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/camera/image_raw", 10,
      std::bind(&VLADeploymentNode::on_image, this, _1));

    // 2. 语言指令订阅（低频事件，< 1Hz）
    command_sub_ = create_subscription<std_msgs::msg::String>(
      "/language_command", 10,
      std::bind(&VLADeploymentNode::on_command, this, _1));

    // 3. 控制信号发布（10Hz 控制频率，ros2_control 1kHz 执行）
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

    // 4. 控制循环：将 VLA 推理结果以 10Hz 频率下发
    control_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&VLADeploymentNode::control_loop, this));

    // 初始化 VLA 模型 (ONNX Runtime)
    init_vla_model();
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg) {
    // 缓存最新图像 (用于下次推理)
    latest_image_ = msg;
  }

  void on_command(const std_msgs::msg::String::ConstSharedPtr msg) {
    // 语言指令到达：触发推理
    current_command_ = msg->data;
    needs_inference_ = true;
  }

  void control_loop() {
    if (!needs_inference_ || !latest_image_ || current_command_.empty()) {
      return; // 没有新指令或图像，跳过
    }

    // 1. VLA 推理 (耗时 50~200ms)
    auto control_output = vla_model_.forward(*latest_image_, current_command_);

    // 2. 构建控制信号
    auto cmd = geometry_msgs::msg::TwistStamped();
    cmd.header.frame_id = "base_link";
    cmd.header.stamp = now();
    cmd.twist.linear.x = control_output[0];
    cmd.twist.angular.z = control_output[1];

    // 3. 发布到 ros2_control 控制器
    cmd_pub_->publish(cmd);

    needs_inference_ = false; // 推理完成，等待下一条指令
  }

  void init_vla_model() {
    // 加载 VLA 模型 (TorchScript 或 ONNX)
    // VLA 模型通常较大 (GB 级别)，需要充足的 GPU 显存
    vla_model_ = LoadVLAModel("/models/openvla_onnx/model.onnx");
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  sensor_msgs::msg::Image::ConstSharedPtr latest_image_;
  std::string current_command_;
  bool needs_inference_ = false;

  VLAModel vla_model_;
};
```

### 19.5.3 VLA 部署的关键系统问题

| 问题 | 方案 |
|---|---|
| VLA 模型大（GB 级） | 使用 ONNX 导出，控制内存占用；推理前预热模型 |
| 推理延迟高（50~200ms） | 控制频率降为 10Hz（与人类语言指令频率匹配） |
| 推理抖动 | 使用固定频率的推理服务，非实时线程处理 |
| 显存不足（Jetson 8GB） | 多模型共存时，按需加载/卸载模型；推理服务独占 GPU |
| 语言理解不一致 | 增加指令预处理模块（LLM 摘要 / 规则化） |

---

## 19.6 Linux 排错工具集：推理服务的可观测性

推理服务的调试不同于普通 ROS 2 节点——它涉及到 **GPU 资源、深度学习框架、模型权重、推理性能**等多个维度。

### 19.6.1 推理服务诊断 CLI 工具

```bash
# 1. 查看推理服务节点的推理统计 (如果模型实现了 Prometheus Exporter)
curl http://localhost:9100/metrics | grep inference

# 推理结果
# inference_latency_seconds_sum 0.123
# inference_latency_seconds_count 12

# 2. 检查 GPU 显存占用与模型加载状态
nvidia-smi -q | grep -A 5 "Application GPUs"

# 3. 查看推理服务最近推理耗时（通过 ROS 2 日志）
ros2 log --level INFO --node inference_node

# 4. 查看推理结果是否按预期发布
ros2 topic echo /detections --no-strinfo

# 5. 检查推理服务的健康状态 (Service 调用)
ros2 service call /inference_health std_srvs/srv/Trigger

# 6. 查看推理节点的资源限制 (cgroups)
cat /sys/fs/cgroup/cpu/inference_node/cpu.cfs_quota_us

# 7. 检查 CUDA 驱动版本与推理框架兼容性
python3 -c "import torch; print(f'CUDA: {torch.cuda.is_available()}, Version: {torch.version.cuda}')"
```

### 19.6.2 推理服务常见问题排查树

```
推理服务异常
    │
    ├─ 模型加载失败
    │   ├─ 检查模型文件路径：ros2 param get /inference_node model_path
    │   ├─ 检查模型文件格式：file model.onnx (确认是 ONNX v7+)
    │   └─ 检查依赖库版本：ldd libonnxruntime.so
    │
    ├─ 推理延迟过高 (> 200ms)
    │   ├─ 检查 GPU 利用率：nvidia-smi dmon -s u
    │   ├─ 检查模型大小：ls -lh model.onnx (> 500MB 需优化)
    │   └─ 检查是否做了 TensorRT 优化：trtexec --onnx=model.onnx --saveEngine=model.plan
    │
    ├─ 检测结果异常
    │   ├─ 检查输入图像格式：ros2 topic echo /camera/image_raw --no-strinfo
    │   ├─ 检查图像尺寸与模型输入是否一致：ros2 param get /inference_node input_size
    │   └─ 检查归一化参数：ros2 param get /inference_node mean/std
    │
    └─ 推理节点崩溃
        ├─ 检查 Core Dump 文件：ls -l ~/.ros/log/core.*
        ├─ 查看崩溃日志：ros2 log --node inference_node --level ERROR
        └─ 检查显存：nvidia-smi --query-gpu=memory.used --format=csv
```

---

## 19.7 本章总结

- 推理引擎（ONNX Runtime / TensorRT / OpenVINO）在 ROS 2 中应视为**异步推理服务**，在 Lifecycle Node 的生命周期管理下加载/释放模型，避免阻塞 Executor 事件循环。
- 图像入队推理与推理线程池完全隔离，**推理线程池独立于 ROS 2 Executor**，确保控制循环不受推理卡顿影响。
- 多传感器前融合使用 **`message_filters::Synchronizer`** 实现最接近时间戳联合订阅，通过 **tf2 坐标变换**实现空间对齐与点云投影。
- 决策注入 ros2_control 有三种路径：通过 Topic 通知上层控制器（Nav2）、通过 Service 接口查询、或通过**直接操作命令接口指针**实现实时注入。
- 推理服务应具备**健康检查、自动重启、降级策略**，与第 10 章的 Systemd 守护进程和 Prometheus 可观测性无缝集成。
- VLA 模型在 ROS 2 中通过**控制信号发布 → ros2_control 执行**的桥接方式，将人类语言指令转化为物理动作。

---

*本章参考 [datawhalechina/dive-into-embodied-ai](https://github.com/datawhalechina/dive-into-embodied-ai) 的 RL / VLA / 控制器系列教程，将具身智能教程中的算法理论与你已有手册中第 11 章（tf2 + 视觉管道）、第 13 章（ros2_control）、第 3 章（通信范式）建立工程集成桥梁。*
