# 第 3 章：三大核心通信范式深度剖析：Topic、Service 与 Action

在分布式机器人系统中，不同的数据交互场景对实时性、可靠性与交互拓扑有着截然不同的诉求。
ROS 2 提供了三种核心通信机制：
1. **Topic（话题）**：单向、松耦合、多对多的流式数据管道。
2. **Service（服务）**：双向、同步/异步、一对一的 RPC 远程调用。
3. **Action（动作）**：带反馈、可取消、面向长时间执行任务的状态机交互。

本章从 Linux 系统编程视角深入解构它们的设计意图、底层交互机制与避坑指南。

---

## 3.1 范式选型决策矩阵

| 通信机制 | Linux / 网络对应物 | 典型交互模式 | 实时性/控制 | 典型应用场景 |
| :--- | :--- | :--- | :--- | :--- |
| **Topic** | UDP 组播 / Unix Domain Socket 流 | 单向连续推流 (1:N, N:M) | 极高，支持丢包容忍或可靠重传 | 激光雷达点云、IMU、轮速计、图像数据流 |
| **Service** | HTTP REST / gRPC 一问一答 | 双向原子调用 (1:1 Client-Server) | 中等，阻塞等待结果，不适宜耗时任务 | 相机标定触发、参数查询、模式切换、机械臂使能 |
| **Action** | 带取消与进度的后台 Worker 任务 | 双向状态机 (Goal/Cancel/Feedback/Result) | 面向过程监控，异步非阻塞 | 导航到指定经纬度、机械臂轨迹规划执行、建图任务 |

```mermaid
flowchart TD
    Start[需要交换数据] --> Q1{是否需要等待响应?}
    Q1 -- 否 (连续流/通知) --> Topic[选择 Topic 话题]
    Q1 -- 是 --> Q2{任务执行耗时是否很短且不可中断?}
    Q2 -- 是 (毫秒级原子查询/控制) --> Service[选择 Service 服务]
    Q2 -- 否 (耗时 > 1秒, 需进度反馈或支持取消) --> Action[选择 Action 动作]
```

---

## 3.2 话题机制（Topic）与 QoS 配置策略

Topic 是基于 DDS 的发布-订阅抽象。数据通过 CDR（Common Data Representation）序列化后通过底层网络（UDP）或共享内存（SHM）发送。

### QoS（服务质量）是 ROS 2 的灵魂
Linux 开发者熟悉 TCP（绝对可靠但存在队头阻塞和高延迟）与 UDP（无连接极速但可能丢包）。
ROS 2 的 **QoS** 允许你在应用层针对每个 Topic 细粒度调控传输语义：

1. **Reliability（可靠性策略）**：
   - `RELIABLE`：保证数据包不丢失。底层 DDS 使用 NACK/ACK 重传机制（类似 TCP）。
   - `BEST_EFFORT`：尽最大努力交付。底层直接发 UDP，不重传（极低延迟，适合 100Hz IMU、60Hz 视频帧）。
2. **Durability（持久性策略）**：
   - `VOLATILE`：易失性，新订阅者上线不会收到之前的任何历史数据。
   - `TRANSIENT_LOCAL`：瞬态本地持久化。发布者在本地保留最新 N 帧，**晚加入的订阅者上线后立即补发**（极其适合机器人地图 `/map`、静态配置）。
3. **History 与 Depth（历史队列深度）**：
   - `KEEP_LAST` + `depth`：仅保留最近 `depth` 条数据，溢出覆盖最旧数据（防止接收端处理过慢导致内存无限膨胀）。
   - `KEEP_ALL`：保留全部数据（受底层物理内存限制）。

### QoS 不兼容性陷阱（Incompatible QoS）
> **黄金法则**：订阅者的 QoS 要求不能苛刻于发布者的供给能力。
> - 如果发布者是 `BEST_EFFORT`，而订阅者配置了 `RELIABLE`，**DDS 发现阶段将拒绝握手，订阅者将永远收不到消息**！
> - 调试命令：`ros2 topic info /my_topic --verbose`，可清晰排查 Publisher 与 Subscriber 的 QoS 协商失败原因。

---

## 3.3 服务机制（Service）与死锁陷阱

Service 提供了经典的 Client-Server RPC 抽象：
- 请求端发送 `Request`，返回一个 `std::shared_future<Response>`。
- 服务端在回调中处理业务并填充 `Response`。

### 致命反模式：单线程执行器中的自死锁（Deadlock）
这是几乎每个初学者都会踩入的巨坑：

```cpp
// 错误示例：在定时器或订阅回调中同步等待服务响应
void on_timer() {
  auto request = std::make_shared<MySrv::Request>();
  // 错误！在单线程环境下，当前线程被当前定时器回调霸占
  // 底层服务响应的回调根本没有线程可以分发，程序陷入永久死锁！
  auto result_future = client_->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node_, result_future) == 
      rclcpp::FutureReturnCode::SUCCESS) {
    // 永远进不来
  }
}
```

### 正确解法：
1. **异步 Promise 链式处理**：
   ```cpp
   client_->async_send_request(request, 
     [](rclcpp::Client<MySrv>::SharedFuture future) {
       auto response = future.get();
       // 处理响应...
     });
   ```
2. **使用多线程执行器 + 独立回调组**：
   将 Client 挂载到 `MutuallyExclusiveCallbackGroup`，并使用 `MultiThreadedExecutor`，确保事件循环有独立的空闲工作线程可以调度响应处理。

---

## 3.4 动作机制（Action）状态机与内部通道

如果机器人底盘执行一次 “导航至目标点（MoveBase）” 需要耗时 30 秒，使用 Service 会带来极大风险：调用方必须长时间阻塞等待，且无法获知机器人当前走到了哪一步，更无法中途下发“紧急刹车（Cancel）”指令。

Action 是专为复杂长周期行为设计的状态机模型。

### Action 底层解构
一个 Action 命名为 `/navigate_to_pose`，在底层 DDS 层面实际拆解为 **3 个 Service 和 2 个 Topic**：
1. `~/send_goal` (Service)：发送目标并协商是否接受（`ACCEPTED` 或 `REJECTED`）。
2. `~/cancel_goal` (Service)：请求中止正在执行的目标。
3. `~/get_result` (Service)：任务完成时拉取最终执行结果。
4. `~/feedback` (Topic)：服务器以固定频率（如 10Hz）推送当前执行状态与中间进度（如距离目标剩余 2.4 米）。
5. `~/status` (Topic)：广播所有正在跟踪的 Goal 状态机跃迁。

```mermaid
sequenceDiagram
    autonumber
    actor Client as Action Client
    participant Server as Action Server
    
    Client->>Server: 1. Send Goal (Service)
    Server-->>Client: Goal Accepted
    
    loop 任务执行中 (周期推流)
        Server-->>Client: 2. Publish Feedback (Topic)
    end
    
    opt 中途取消 (可选)
        Client->>Server: Cancel Goal (Service)
        Server-->>Client: Cancel Accepted
    end
    
    Server-->>Client: 3. Return Result (Service)
```


## 3.5 自定义接口（ROSIDL）与底层代码生成编译链

在 Linux 后端服务中，我们通常使用 Protocol Buffers (`.proto`) 或 FlatBuffers 定义跨语言 RPC 契约，并通过 `protoc` 生成 C++/Go/Python 数据结构。
ROS 2 的接口体系（**ROSIDL - ROS Interface Definition Language**）扮演了完全相同的角色。

### 1. 接口文件类型与语法结构

ROSIDL 支持三种核心契约定义文件，统一放置在功能包的对应子目录下：

1. **`.msg`（话题数据载荷）**：放置于 `msg/` 目录。
   - 定义单向流式传输的数据包格式。每行声明一个字段：`类型 名称 [默认值]`；支持基本类型（`int32`, `float64`, `string` 等）、嵌套类型（如 `std_msgs/Header`）、变长与定长数组，以及大写常量声明。
   ```protobuf
   # msg/RobotTelemetry.msg 示例
   std_msgs/Header header
   string robot_id
   float32 battery_percentage
   float64 current_speed
   bool is_emergency_stopped
   uint8 STATUS_OK=0
   uint8 STATUS_WARN=1
   uint8 STATUS_ERROR=2
   uint8 status 0
   ```

2. **`.srv`（服务请求/响应）**：放置于 `srv/` 目录。
   - 以单个 `---` 分割线将契约划分为两部分：上半部分为请求字段（Request），下半部分为响应字段（Response）。
   ```protobuf
   # srv/SetMode.srv 示例
   string desired_mode
   ---
   bool success
   string message
   ```

3. **`.action`（长周期动作状态机）**：放置于 `action/` 目录。
   - 以两个 `---` 分割线将契约严格划分为三段：第一段为目标参数（Goal），第二段为最终执行结果（Result），第三段为周期性过程反馈（Feedback）。
   ```protobuf
   # action/NavigatePath.action 示例
   geometry_msgs/PoseStamped target_pose
   ---
   bool success
   float32 total_distance_traveled
   ---
   float32 distance_remaining
   float32 current_speed
   ```

### 2. ROSIDL 编译生成流水线（Under the Hood）
当你在 `CMakeLists.txt` 中声明 `rosidl_generate_interfaces()` 时，底层实际发生了以下编译链调用：

```
-----------------------------------------------------------+
|      .msg / .srv / .action 文本契约文件定义                |
-----------------------------------------------------------+
                             |
                             v
-----------------------------------------------------------+
|          rosidl_default_generators (Python 转换器)        |
-----------------------------------------------------------+
        |                    |                     |
        v                    v                     v
---------------+    +-----------------+    +---------------+
| C++ 强类型头文件|    | Python C-扩展绑定|    | DDS 序列化实现 |
| (.hpp 结构体)  |    | (.cpython-.so)  |    | (CDR 编码器)  |
---------------+    +-----------------+    +---------------+
```

1. **类型支持适配（Type Support）**：
   ROS 2 会为每个接口自动生成针对不同 DDS 供应商的 CDR 序列化适配器（`rosidl_typesupport_fastrtps_cpp`、`rosidl_typesupport_introspection_cpp` 等）。
2. **内存紧凑性**：
   编译生成的 C++ 结构体内存对齐规则与 Linux POSIX 内存布局一致，保障了高频序列化与内存拷贝时的 SIMD/CPU 缓存局部性优化。


## 3.6 本章总结


下一章我们将深入探讨如何对这些节点进行集中化参数配置（Parameter）、生命周期管理（Lifecycle）以及如何使用 Launch 系统完成工业级多进程拉起与编排。
