# 第 18 章：具身智能教程索引（Dive into Embodied AI Crosswalk）

> **来源**：[datawhalechina/dive-into-embodied-ai](https://github.com/datawhalechina/dive-into-embodied-ai)
> **在线阅读**：https://datawhalechina.github.io/dive-into-embodied-ai/
> **Star 数量**：~870 · 协议：CC BY-NC-SA 4.0
>
> **定位说明**：本章不重复任何教程原文，仅作为导航索引——将你当前手册中已有章节与具身智能教程的对应章节建立映射关系，并提供直接跳转链接。如需深入学习某项理论或实操，按链接进入原文学习。

---

## 18.1 内容概览

具身智能教程覆盖了从理论到真机的完整技能树，分为四大板块：

| 板块 | 定位 | 与本手册关联度 |
|:---|:---|:---:|
| **🧭 具身导论**（introduction/） | 概念科普：什么是具身智能、发展脉络、技能分类、技术栈、就业岗位 | 低 — 概念层面，非目标读者 |
| **📐 理论基础**（foundations/） | RL / VLA / World-Model / 控制器 / VLM / 仿真 / ROS 2 / 感知 / 通信 | 中~高 — 部分章节与你现有内容重叠，部分为桥接层 |
| **🛠️ 项目实战**（practices/） | 人形、四足、双足、机械臂、VLA 真机/仿真复现 | 低~中 — 侧重算法复现，非系统级架构 |
| **🎮 在线仿真**（simulation/） | 浏览器内 MuJoCo 仿真，无需本地环境 | 低 — 教育用途 |

---

## 18.2 交叉引用矩阵

下表列出具身智能教程各模块与你已有章节的对应关系。标记 `⊗` 表示**内容高度重叠**（无需额外章节，直接跳转原文即可），标记 `→` 表示**你的章节覆盖此主题**，标记 `△` 表示**桥接空白**（你的手册未覆盖，需补充）。

### 18.2.1 基础设施层 — 你已经覆盖的内容

| 具身智能教程模块 | 对应在线入口 | 你的手册章节 | 关联方式 |
|---|---|---|---|
| ROS 2 基础 | [Robotics & ROS 2 教程](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/robotics-and-ros2/0.intro.html) | **第 1~4 章**（心智模型、构建系统、通信范式、Launch 系统） | `⊗` 高度重叠 — 你的手册在 Linux 系统层面更深入 |
| TF2 坐标变换 | [Kinematics & TF2](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/robotics-and-ros2/8.tf2.html) | **第 11 章** | `⊗` 你的章节覆盖了 SLERP、MessageFilter 等深度内容 |
| URDF / RSP 机器人描述 | [URDF & RSP](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/robotics-and-ros2/9.urdf_and_rsp.html) | **第 13 章**（ros2_control 集成 URDF） | `→` 你的手册在控制器层面覆盖 |
| MoveIt 运动规划 | [MoveIt2](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/robotics-and-ros2/10-11.moveit2.html) | 部分关联 — 导航章节涉及路径规划 | `→` 你的第 14 章 Nav2 覆盖移动场景 |
| DDS 中间件 | 隐含在 ROS 2 基础中 | **第 5 章** | `⊗` 你的手册在 DDS 发现、Iceoryx 方面更深 |
| Docker 容器化 | 隐含在仿真部署中 | **第 7 章** | `⊗` 你的手册在部署层面更深 |

### 18.2.2 决策智能层 — 你的手册未覆盖，需桥接

| 具身智能教程模块 | 对应在线入口 | 关联说明 | 你的手册中相关章节 |
|---|---|---|---|
| **强化学习**（RL） | [RL 系列 12 章](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/rl-for-robotics/1.intro.html) | 从 MDP 到 PPO/SAC 的完整算法链 — 你的手册**不涉及算法层面** | 需**第 18 章补充**：`感知 → 决策` 桥接 |
| **VLA 大模型** | [VLA 系列 12 章](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/vla/vla-intro.html) | RT-1/RT-2、OpenVLA、ACT、π₀/π₀.₅ 等架构 — 你的手册**不涉及** | 需**第 18 章补充**：`感知 → 决策` 桥接 |
| **World Model** | [World Model 系列](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/world-model/0.intro.html) | DreamerV3、CarDreamer 等状态预测模型 — 你的手册**不涉及** | 需**第 18 章补充**：`仿真 → 决策` 桥接 |
| **控制器理论** | [控制器系列 8 章](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/controllers/intro.html) | PID → 状态空间 → MPC → 阻抗力控 — 你的**第 13 章** 只覆盖 ros2_control 框架，**不覆盖控制算法本身** | 需**第 18 章补充**：`控制器 → 控制算法` 桥接 |
| **VLM 视觉语言模型** | [VLM 系列](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/vlm/0.intro.html) | Transformer 架构到多模态融合 — 你的**第 11 章** 只到视觉管道，**不涉及模型推理** | 需**第 18 章补充**：`感知 → 决策` 桥接 |

### 18.2.3 工程与运维层 — 部分交叉

| 具身智能教程模块 | 对应在线入口 | 你的手册章节 | 关联方式 |
|---|---|---|---|
| CAN / MCU 通信 | [CAN-MCU 通信](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/communication/can-mcu.html) | **第 8 章** | `→` 你的第 8 章在 SocketCAN 层面覆盖 |
| 传感器标定与 Sim2Real | [传感器标定](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/perception/1.sensor-calibration-sim2real.html) | **第 11 章**部分覆盖 | `△` 标定流程需补充 |
| 里程计与时钟同步 | [Odom 与时钟同步](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/perception/2.odo-timestamps-state-estimation.html) | **第 11 章** | `→` 你的章节在 tf2 层面覆盖 |
| 仿真工具选型 | [仿真工具系列](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/simulation/1.intro.html) | **第 12 章**部分覆盖 | `△` 仿真框架集成需补充 |

---

## 18.3 项目实战速查

| 实战方向 | 在线入口 | 你的手册对应物 | 说明 |
|---|---|---|---|
| **Unitree G1 人形运控** | [G1 实战](https://datawhalechina.github.io/dive-into-embodied-ai/practices/humanoid/unitree-g1/index.html) | `demos/robot_simulation_demo/` | 你的 demo 偏框架，G1 有完整 PPO 训练 |
| **CS123 四足机器人** | [CS123 系列](https://datawhalechina.github.io/dive-into-embodied-ai/practices/quadruped/cs123/0.intro.html) | 无直接对应 | 从 PID 到 RL 步态完整链路 |
| **MicroDuck 双足** | [MicroDuck RL](https://datawhalechina.github.io/dive-into-embodied-ai/practices/humanoid/microduck-rl/index.html) | 无直接对应 | 18 种模式的 PPO 训练 + 跳墙课程 |
| **Quaddle 四舵机 VLA** | [Quandle VLA](https://datawhalechina.github.io/dive-into-embodied-ai/practices/vla/quaddle/index.html) | 无直接对应 | 10GB 显存 SmolVLA 导航 |
| **π₀.₅ + RECAP 长时程** | [RECAP](https://datawhalechina.github.io/dive-into-embodied-ai/practices/vla/recap/index.html) | 无直接对应 | LIBERO 评测 + RL 后训练 |
| **ACT 双臂模仿学习** | [ACT](https://datawhalechina.github.io.github.io/dive-into-embodied-ai/practices/vla/act/index.html) | 无直接对应 | 动作分块模仿学习 |
| **LeRobot + SO-101 真机** | [SO-101 真机](https://datawhalechina.github.io/dive-into-embodied-ai/practices/robot-arm/data-collection/so101-lerobot-real/index.html) | 无直接对应 | 数据采集管线 + 真机部署 |

---

## 18.4 与你手册的完整映射总表

| 你的章节 | 主题 | 具身智能教程对应（仅列举非重叠部分） | 是否需补充 |
|---|---|---|:---:|
| Ch 1 | Linux 心智模型 | 无（对方从 ROS 2 概念切入） | — |
| Ch 2 | 工作空间与构建系统 | 无（对方不覆盖 colcon 底层） | — |
| Ch 3 | Topic/Service/Action | ROS 2 基础 5~6 章 | 高度重叠 |
| Ch 4 | 参数与 Launch 系统 | ROS 2 基础 7 章 | 高度重叠 |
| Ch 5 | DDS 与高性能 IPC | 无（对方不涉及） | — ✅ 你的独家 |
| Ch 6 | 调试与排障工具箱 | 无（对方不涉及） | — ✅ 你的独家 |
| Ch 7 | Docker 容器化 | 仿真部署部分 | 你的更深 |
| Ch 8 | 生产硬化 | CAN-MCU 通信 | 你的更深 |
| Ch 9 | 测试 QA 与内核调优 | 无（对方不涉及） | — ✅ 你的独家 |
| Ch 10 | Systemd 与可观测性 | 无（对方不涉及） | — ✅ 你的独家 |
| Ch 11 | TF2 与视觉管道 | 里程计、传感器投影、标定 | ✅ → **第 19 章** |
| Ch 12 | 行为树与云端仿真 | 仿真工具选型、EGL 渲染 | ✅ → **第 20 章** |
| Ch 13 | ros2_control 与运动学 | 控制算法理论、MoveIt | ✅ → **第 21 章** |
| Ch 14 | Nav2 与 SLAM | 无直接对应 | — ✅ 你的独家 |
| Ch 15 | 音视频流媒体 | 部分 | — |
| Ch 16 | WebRTC 远程遥控 | 无直接对应 | — ✅ 你的独家 |
| Ch 17 | LiveKit 工业遥控 | 无直接对应 | — ✅ 你的独家 |
| **Ch 18** | **具身智能索引（本章）** | **全量导航** | **✅ 新章** |
| **Ch 19** | **从感知到决策：推理服务生产级集成** | RL / VLA / 感知系列 | **✅ 新章** |
| **Ch 20** | **仿真框架程序化集成与 Sim2Real** | 仿真工具系列 | **✅ 新章** |
| **Ch 21** | **控制算法注入 ros2_control** | 控制器理论系列 | **✅ 新章** |

---

## 18.5 桥接层章节（第 19~21 章，已撰写）

为实现**"从 Linux 工程师到完整机器人系统"**的端到端覆盖，以下三个桥接层已补充为独立章节：

### ✅ 从感知到决策（Bridge: Perception → Decision）
> 接 Ch 11 视觉管道输出 — **[已撰写：第 19 章](docs/19_perception_to_decision_bridge.md)**

| 子主题 | 建议内容 | 参考来源 |
|---|---|---|
| 目标检测推理管道 | 在 Linux 上部署 YOLO/DETR 等检测模型，处理 `sensor_msgs/Image` 输入 | VLM 系列 5 章 |
| 点云语义分割 | 激光雷达点云的深度学习分割管线 | 感知系列 3 章 |
| 多传感器融合架构 | 激光雷达 + 相机的时空对齐与 Early Fusion 策略 | 感知系列 1~2 章 |
| RL 策略注入 | 将训练好的策略写入 ros2_control JointController 执行器 | RL 系列（PPO/SAC/DDPG 章） |
| 端到端 VLA 推理 | 视觉语言行动模型在 ROS 2 节点中的部署方式 | VLA 系列 7~12 章 |

### ✅ 仿真框架的程序化集成（Bridge: Simulation Integration）
> 扩展 Ch 12 云端仿真 — **[已撰写：第 20 章](docs/20_simulation_integration_bridge.md)**

| 子主题 | 建议内容 | 参考来源 |
|---|---|---|
| MuJoCo 程序化连接 | 从 Linux C++/Python 程序连接 MuJoCo 仿真引擎 | 仿真系列 3 章 |
| Isaac Lab 集成 | NVIDIA Isaac Lab 的 Python API 与 ROS 2 桥接 | 仿真系列 2 章 |
| 仿真→实机策略迁移 | 域随机化、动力学参数校准、Sim2Real 流程 | 各实战项目 Sim2Real 章 |
| 仿真时钟同步深化 | 除 `/clock` 外的超频、暂停、步进控制 | 仿真系列 1~3 章 |

### ✅ 控制器与算法的完整闭环（Bridge: Control Algorithm Integration）
> 扩展 Ch 13 ros2_control — **[已撰写：第 21 章](docs/21_control_algorithm_bridge.md)**

| 子主题 | 建议内容 | 参考来源 |
|---|---|---|
| PID 控制算法 | 从 ros2_control 框架到 PID 参数整定 | 控制器系列 1~2 章 |
| 模型预测控制（MPC） | 约束优化在机器人运控中的实现 | 控制器系列 5 章 |
| 阻抗/力控 | 接触式操作的力反馈控制 | 控制器系列 6 章 |
| 运动规划算法 | 轨迹跟踪与全局路径规划算法层 | 控制器系列 4 章 |

---

## 18.6 快速导航链接

### 理论基础（约 80 章）

| 领域 | 在线入口 | 章节数 |
|---|---|---:|
| 具身导论 | [introduction](https://datawhalechina.github.io/dive-into-embodied-ai/docs/introduction/intro.html) | 7 |
| 强化学习 | [RL for Robotics](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/rl-for-robotics/1.intro.html) | 12 |
| VLA 大模型 | [VLA](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/vla/vla-intro.html) | 12 |
| World Model | [World Model](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/world-model/0.intro.html) | 3 |
| 控制器理论 | [Controllers](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/controllers/intro.html) | 8 |
| VLM 视觉语言模型 | [VLM](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/vlm/0.intro.html) | 6 |
| 仿真工具 | [Simulation](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/simulation/1.intro.html) | 5 |
| ROS 2 基础 | [Robotics & ROS 2](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/robotics-and-ros2/0.intro.html) | 12 |
| 感知系统 | [Perception](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/perception/placeholder.html) | 4 |
| CAN/MCU 通信 | [Communication](https://datawhalechina.github.io/dive-into-embodied-ai/foundations/communication/can-mcu.html) | 1 |

### 项目实战（约 60 章，部分为占位符）

| 类别 | 在线入口 | 状态 |
|---|---|---|
| 人形机器人 | [Humanoid](https://datawhalechina.github.io/dive-into-embodied-ai/practices/humanoid/index.html) | G1 完整、H1/H1-2 仿真、其余占位符 |
| 四足机器人 | [Quadruped](https://datawhalechina.github.io/dive-into-embodied-ai/practices/quadruped/index.html) | CS123 完整（8 章）、Quandle |
| 双足/轮腿 | [MicroDuck / Flamingo](https://datawhalechina.github.io/dive-into-embodied-ai/practices/humanoid/index.html) | 完整 |
| 机械臂 | [Robot Arm](https://datawhalechina.github.io/dive-into-embodied-ai/practices/robot-arm/index.html) | 部分完整（SO-101、DDPG 系列） |
| VLA 导航 | [VLA](https://datawhalechina.github.io/dive-into-embodied-ai/practices/vla/index.html) | ACT、Quandle、RECAP 完整 |
| 在线仿真 | [Simulation Lab](https://datawhalechina.github.io/dive-into-embodied-ai/simulation) | 7 种机器人可在线体验 |

---

*本章由 [datawhalechina/dive-into-embodied-ai](https://github.com/datawhalechina/dive-into-embodied-ai) 仓库索引自动生成。所有内容跳转至对方在线阅读平台，原文版权归 CC BY-NC-SA 4.0 所有。*
