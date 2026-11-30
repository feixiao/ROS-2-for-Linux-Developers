# 第 20 章：仿真框架的程序化集成 — MuJoCo / Isaac Lab / Gazebo 与 ROS 2 桥接

> **前置要求**：已掌握第 12 章（EGL 无头渲染、`/clock` 同步）与第 8 章（硬件总线接入）。
>
> **本章定位**：第 12 章教你在云端起一个 GPU 容器做 EGL 离屏渲染，本章解决下一个问题——**如何从你的 Linux 进程直接驱动一个物理仿真引擎（MuJoCo / Isaac Lab / Gazebo），让仿真体作为"虚拟机器人"挂在 ROS 2 总线上，与真实硬件走同一套接口？** 以及训练好的策略如何完成 **Sim2Real 最后一公里迁移**。

---

## 20.1 仿真工具选型：四引擎能力矩阵

| 引擎 | 物理内核 | 物理步长 | ROS 2 桥接 | 生态定位 |
|---|---|---|---|---|
| **MuJoCo** | 显式积分 + 接触约束（Cone Complementarity） | 1~5 ms（可调，MJX 下 0.5 ms） | `mujoco_ros`（官方） | 刚体接触物理的金标准，RL 训练主战场 |
| **Isaac Sim/Lab** | NVIDIA PhysX（GPU 并行，数千实例） | 5 ms 固定（可 1/2/3 子步） | `isaacsim-ros2` / `isaac_ros` 桥接 | 大规模并行 RL 训练 + 传感器仿真 |
| **Gazebo (gz-sim)** | ODE / Bullet / Dart 可插拔 | 20 ms | 原生 ROS 2 插件（`gz-ros2-*`） | 系统集成测试：完整传感器模型 + 渲染 |
| **PyBullet** | Bullet（CPU 单实例） | 1~2 ms | `pybullet-gui` / 自建 | 轻量脚本验证、快速原型 |

**选型黄金法则**：
- 做 **RL 策略训练与运动控制验证** → MuJoCo（接触物理最准）或 Isaac Lab（吞吐最高）；
- 做 **全系统集成测试**（Nav2 导航、传感器时间戳、TF 树） → Gazebo（ROS 2 原生）；
- 做 **5 分钟快速验证** → PyBullet。

---

## 20.2 MuJoCo 作为共享库的程序化集成

### 20.2.1 架构：仿真器即"虚拟硬件接口"

MuJoCo 编译为一个共享库（`libmujoco.so`），可以被你的 C++ 进程直接 `dlopen` 调用。在机器人系统中，**仿真器扮演的角色就是"硬件"**——它通过 `ros2_control` 的 `SystemInterface` 插件被当作一块虚拟伺服驱动板：

```
+-----------------------------------------------------------+
|          真实世界中的部署拓扑                               |
|  策略/控制器  ←→  ros2_control  ←→  EtherCAT 伺服驱动器     |
+-----------------------------------------------------------+
                ↕  把最右边替换为 ↷
+-----------------------------------------------------------+
|          仿真中的部署拓扑                                   |
|  策略/控制器  ←→  ros2_control  ←→  MuJoCo (libmujoco.so)  |
|                                        read(): 状态反馈      |
|                                        write(): 力矩指令     |
+-----------------------------------------------------------+
```

上层的策略网络、控制器、TF 广播器**代码一行不改**，只在 launch 文件中把硬件插件名从 `EtherCAT` 换成 `MuJoCoSim`。这就是"虚实同构"的工程含义。

### 20.2.2 C++ 侧：MuJoCo 物理步进封装

MuJoCo 的核心是显式的固定步长步进循环。一个最小可用封装：

```cpp
#include "mujoco.h"

class MuJoCoSimEngine {
public:
  explicit MuJoCoSimEngine(const std::string& mjcf_path, double step_dt = 0.002) {
    mjb_ = std::make_unique<mjModel>();
    mj_.get() = std::make_unique<mjData>();
    if (mj_loadXML(mjcf_path.c_str(), mjb_.get(), nullptr) < 0) {
      throw std::runtime_error("Failed to load MJCF: " + mjcf_path);
    }
    mj_resetData(mjb_.get(), mj_.get());
    step_dt_ = step_dt;
    // 预分配力矩数组 (禁止在 step 循环中 new)
    torques_.resize(mjb_->nu, 0.0);
  }

  // 物理步进：一个控制周期内推进若干固定步长
  // elapsed: 仿真时钟流逝的秒数 (来自 /clock 缩放)
  void advance(double elapsed) {
    accumulated_ += elapsed;
    while (accumulated_ >= step_dt_ - 1e-9) {
      accumulated_ -= step_dt_;
      mj_step(mjb_.get(), mj_.get());   // 积分一步: q, qvel, act 更新
    }
    sim_time_ += elapsed;
  }

  // ros2_control read() 调用点：读出关节位置/速度/力
  void read_states(double* qpos, double* qvel, double* qfrc) const {
    std::memcpy(qpos, mj_->qpos, mjb_->q * sizeof(double));
    std::memcpy(qvel, mj_->qvel, mjb_->qvel * sizeof(double));
    std::memcpy(qfrc, mj_->qfrc_act, mjb_->nu * sizeof(double));
  }

  // ros2_control write() 调用点：写入关节力矩
  void write_torques(const double* torques, int nu) {
    std::memcpy(mj_->qfrc_act, torques, nu * sizeof(double));
  }

  mjID get_actuator_id(const char* name) const { return mj_name2id(mjb_.get(), mjOBJ_ACT, name); }

  double sim_time() const { return sim_time_; }

private:
  std::unique_ptr<mjModel> mjb_;
  std::unique_ptr<mjData> mj_;
  std::vector<double> torques_;
  double step_dt_ = 0.002;
  double accumulated_ = 0.0;
  double sim_time_ = 0.0;
};
```

### 20.2.3 桥接节点：仿真状态 → ROS 2 话题 + TF

```cpp
class MuJoCoRosBridge : public rclcpp::Node {
public:
  MuJoCoRosBridge() : Node("mujoco_ros_bridge") {
    use_sim_time_ = declare_parameter<bool>("use_sim_time", true);
    set_parameter(rclcpp::Parameter("use_sim_time", true)); // 关键: 节点进入仿真时钟域

    engine_ = std::make_unique<MuJoCoSimEngine>(
      declare_parameter<std::string>("mjcf_path"));

    // 1kHz 控制线程 (与第 13 章 Controller Manager 同节奏)
    control_timer_ = create_wall_timer(std::chrono::microseconds(1000),
      [this] { on_control_tick(); });

    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(100).keep_last(10));

    // 仿真体位姿 → /tf 广播 (替代第 11 章真实 IMU/里程计源)
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
  }

private:
  void on_control_tick() {
    // 1. 推进物理 (读取 /clock 的缩放系数，见 20.3)
    engine_->advance(clock_rate_ * 0.001);

    // 2. 发布关节状态
    auto js = sensor_msgs::msg::JointState();
    js.header.stamp = now();
    js.header.frame_id = "map";
    double q[16], qv[16], qf[16];
    engine_->read_states(q, qv, qf);
    for (int i = 0; i < engine_->num_joints(); ++i) {
      js.position.push_back(q[i]);
      js.velocity.push_back(qv[i]);
      js.effort.push_back(qf[i]);
    }
    joint_state_pub_->publish(js);

    // 3. 广播底盘/末端位姿 TF
    publish_body_tf(js);
  }

  void on_command_torque(const ...::ConstSharedPtr msg) {
    for (size_t i = 0; i < msg->effort.size(); ++i) {
      engine_->write_torque(msg->effort[i]);
    }
  }

  double clock_rate_ = 1.0;
  std::unique_ptr<MuJoCoSimEngine> engine_;
  // ... publishers, subscription, tf_broadcaster_
};
```

---

## 20.3 仿真时钟域：`/clock`、`/use_sim_time` 与超频

### 20.3.1 三要素

1. **`/clock` 话题**：仿真节点以 100Hz 发布仿真时间戳。所有设置 `use_sim_time: true` 的节点，其 `now()` 返回值 = 最近一次 `/clock` 时间戳，**整个进程组进入同一时间基准**。
2. **时间缩放**：`/clock` 的增量 = 真实流逝时间 × 缩放系数。缩放 10× 时，机器人 10 分钟的任务真实世界 1 分钟跑完。
3. **固定步长积分**：MuJoCo 的 `mj_step` 必须用固定 `step_dt`（如 2ms），而控制循环周期（1ms）与物理步长（2ms）不一定整除——用**累积器**（`accumulated_`，见 20.2.2 的 `advance()`）解耦两者。

```cpp
// 超频运行: 每 1ms 真实周期推进 10ms 仿真时间
engine_->advance(clock_rate_ * 0.001);   // clock_rate_ = 10.0
```

### 20.3.2 常见坑位

| 现象 | 根因 | 修复 |
|---|---|---|
| 订阅 `/clock` 后所有 `now()` 返回 0 | 桥接节点没设 `use_sim_time`，`/clock` 未被发布 | launch 文件全局设参数；检查 `ros2 topic hz /clock` |
| 策略推理时 tf 查找失败 | 传感器消息 stamp 用 `now()`（仿真时间），但 tf buffer 内是真实时间 | 统一时间基准：所有节点 `use_sim_time: true` |
| 仿真体抖动/爆开 | 物理步长过小（< 0.5ms）或接触刚度过高 | `step_dt_ = 0.002`；检查 MJCF 的 `solimp/solref` |
| 控制频率掉帧 | 桥接节点在 Executor 线程做 `mj_step` | 独立线程 + `SCHED_FIFO`（复用第 8 章实时调优） |

---

## 20.4 Isaac Lab：GPU 并行训练与 ROS 2 桥接

Isaac Lab 的核心优势是**单个 GPU 上并行模拟数千个机器人副本**（RTX 引擎 + Tensor Core 物理），把 RL 训练时间从"天"压到"小时"。

### 20.4.1 两种使用形态

```
形态 A: 独立训练 (推荐, 训练阶段)
+-----------------------------+      +---------------------------+
| Isaac Lab (Python, GPU 并行) | ───→ | 导出 ONNX 策略 (训练产物)  |
+-----------------------------+      +---------------------------+
        与 ROS 2 完全解耦                    |
                                             v
形态 B: ROS 2 集成 (部署/评测阶段)
+-----------------------------+      +---------------------------+
| isaac_ros 桥接 (单实例仿真)  | ←─── | ROS 2 策略节点加载 ONNX    |
|  传感器仿真 + 物理 + TF      |      |  (与真机节点代码一致)       |
+-----------------------------+      +---------------------------+
```

**关键结论**：训练阶段不要强行挂 ROS 2——`/clock`、TF、QoS 在千副本并行下毫无意义且拖慢 10 倍以上。**ROS 2 集成只在单实例评测/部署阶段**。

### 20.4.2 训练 → 部署的产物边界

```
Isaac Lab 训练环境 (Gymnasium API)
    │  obs 空间: [关节位置, 关节速度, 上一步指令, IMU 重力方向] (32 维)
    │  action 空间: [关节力矩偏移] (12 维)
    ▼
策略网络 (MLP 256-256-256) ──onnx.export()──→ policy.onnx (2.3 MB)
    │
    ▼
部署侧 (真机 或 Isaac 单实例):
  相同 32 维 obs 构造代码  ←  这是 Sim2Real 最容易漂移的地方
  相同 12 维 action 解释代码
```

**产物契约**：训练侧与部署侧共用**同一个 obs/action 构造函数**（从训练仓库直接拷文件），禁止在部署侧重新实现。obs 中某一维的物理含义（如 IMU 重力向量是否乘了转置旋转）训练/部署不一致，是 RL 策略上真机后"抽搐"的第一大根因。

---

## 20.5 Sim2Real：策略迁移的最后一公里

### 20.5.1 动力学失配来源清单

仿真物理与真实世界在以下维度必然存在差距（按影响幅度排序）：

| 失配来源 | 典型幅度 | 对策 |
|---|---|---|
| **摩擦系数**（接触、摩擦锥） | 30~100% | 域随机化 (Domain Randomization) |
| **执行器延迟**（电流环、总线周期） | 1~5 ms | 仿真中显式建模延迟 + 随机化 |
| **关节阻尼/惯量误差** | 10~30% | 随机化 + 真机辨识修正 |
| **传感器噪声与延迟**（IMU/相机） | 1~3 ms + 高斯噪声 | 随机化噪声方差 |
| **通信抖动**（CAN/EtherCAT 周期抖动） | 0.1~2 ms | 复用第 8 章 EtherCAT DC 同步 |

### 20.5.2 域随机化：让策略对参数不确定鲁棒

训练时每个仿真副本独立采样动力学参数：

```python
# Isaac Lab / MuJoCo 训练环境
class RandomizedEnv(BaseEnv):
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        # 每个副本独立采样, 策略被迫学到"对参数不敏感"的控制律
        self.physics_dt = np.random.uniform(0.001, 0.005)
        self.friction = np.random.uniform(0.3, 1.8)
        self.motor_lag = np.random.integers(1, 6)       # 1-5 步延迟
        self.imu_noise_std = np.random.uniform(0.001, 0.01)
        self.payload_mass = np.random.uniform(-2.0, 2.0) # 负载扰动
        ...
```

### 20.5.3 真机部署：与你的手册各章的对接

策略上真机时，各层直接复用本手册已有机制：

```
策略输出 (12 维力矩)
    │
    ├─ 安全限幅 (第 13 章: command_interface min/max 钳位)
    ▼
ros2_control 1kHz 线程 (第 13 章: SCHED_FIFO + mlockall)
    │
    ├─ EtherCAT 周期同步 (第 13 章: DC 分布式时钟)
    ▼
电机驱动器
    │
    ├─ 状态回读 → SPSC 队列 → 策略 obs 构造 (第 13 章: 无锁队列)
    │
    └─ 遥测上报 → Prometheus 看门狗 (第 10 章)
        力矩超限/温度超限/电流尖峰 → 触发急停, 切断策略写入
```

### 20.5.4 验证路径（不可跳步）

1. **Sim2Sim**：MuJoCo 训练的策略 → Isaac（或反之）单实例评测。跨引擎失配 > 直接上真机的失配小一个数量级，**先在 Sim2Sim 暴露结构性 bug**（obs 构造错误、坐标系翻转）。
2. **真机低速验证**：力矩限幅到额定的 30%，悬挂/夹具固定，空载运行，验证无抽搐。
3. **参数辨识修正**：真机阶跃响应辨识实际阻尼/惯量，回填仿真参数，**重新微调 (fine-tune)** 而非重训。
4. **逐级放量**：30% → 60% → 100% 力矩上限，每级跑满 4h 无故障再升档。

---

## 20.6 仿真排错 CLI 工具集

```bash
# 1. 检查仿真时钟是否在流动
ros2 topic hz /clock
# 期望: 100 Hz; 超频 10x 时话题仍 100Hz 但时间戳增速 10x

# 2. 检查桥接节点是否真的在 use_sim_time 域
ros2 param get /mujoco_ros_bridge use_sim_time

# 3. TF 树完整性 (第 11 章工具复用)
ros2 run tf2_tools view_frames

# 4. 物理稳定性诊断: 关节力矩是否发散
ros2 topic echo /joint_states --once
# effort 出现 NaN/Inf → 物理爆炸, 检查 MJCF 约束与 step_dt

# 5. 策略推理延迟 vs 控制周期匹配
ros2 topic hz /joint_trajectory_cmd   # 应与控制周期一致

# 6. GPU 负载 (Isaac)
nvidia-smi dmon -s u                  # sm% 持续 100 且物理步数停滞 → 单实例被拖慢
```

---

## 20.7 本章总结

- 仿真引擎的正确工程角色是 **ros2_control 的 `SystemInterface` 虚拟实现**：`read()`/`write()` 对接 MuJoCo 的 `qpos/qvel/qfrc`，上层策略与控制器代码零修改切换虚实。
- **固定步长物理积分**（MuJoCo 2ms / Isaac 5ms）与**可变控制周期**（1kHz）通过累积器解耦；全进程组进入 `/clock` 时间基准后，tf2 时间旅行与 `message_filters` 对齐才真正成立。
- Isaac Lab 的千副本并行**只用于训练**；ROS 2 集成只在单实例评测/部署阶段，训练产物（ONNX + obs/action 构造代码）是唯一的部署契约。
- Sim2Real 的核心不是"把仿真做得更准"，而是**域随机化让策略对失配免疫** + 部署侧严格复用第 8/10/13 章的实时与安全机制 + 不可跳步的四阶段验证路径。

---

*本章参考 [datawhalechina/dive-into-embodied-ai](https://github.com/datawhalechina/dive-into-embodied-ai) 仿真工具系列与 Sim2Sim/Sim2Real 指南（CS123、MicroDuck 等项目的迁移章节），与你的手册第 12 章（EGL 无头仿真）、第 13 章（ros2_control）、第 8 章（硬件总线）建立工程集成桥梁。*
