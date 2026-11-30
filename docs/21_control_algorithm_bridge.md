# 第 21 章：控制算法注入 ros2_control — 从 PID 到 MPC 与阻抗控制的工程落地

> **前置要求**：已掌握第 13 章（ros2_control 架构、SPSC 无锁队列、硬实时戒律）。
>
> **本章定位**：第 13 章建立了 ros2_control 的**框架**（Controller Manager 怎么调度、插件怎么挂、指针怎么读），但没有回答"控制器插件里**算什么**"。本章补齐算法层：主流控制律（PID / 轨迹跟踪 / MPC / 阻抗）如何写成 ros2_control 控制器插件、各自的实时性代价是什么、参数如何整定与注入。

---

## 21.1 控制律选型与实时性分级

控制算法不是平级的——不同算法的**单周期计算量**差 3~4 个数量级，决定了它必须放在哪一层：

| 算法 | 单周期计算 | 典型频率 | 执行位置 |
|---|---|---|---|
| PID | ~50 次浮点运算 | 1kHz~10kHz | ros2_control 实时线程内 |
| 轨迹跟踪（S 曲线/梯形） | 查表 + 多项式 | 100Hz~1kHz | ros2_control 实时线程内 |
| 阻抗/导纳控制 | 状态方程 + 低通滤波 | 1kHz | ros2_control 实时线程内 |
| MPC（有限时域优化） | QP/非线性规划求解，10²~10⁶ 次运算 | 20~100Hz | **非实时线程**，结果经 SPSC 队列下发 |
| RL 策略网络 | 前向推理 3~50ms | 50~500Hz | 独立推理线程（第 19 章已覆盖） |

**分级原则**：计算量 < 50µs 的算法可以直接放进 1kHz 控制器插件；MPC 这类重算法**必须在插件外求解**，通过第 13 章的 SPSC 队列把"求解后的目标轨迹/设定值"喂给实时内环。这正是"外环规划、内环伺服"的经典分层。

```
+-------------------------------------------------------------+
|  非实时 (10~20Hz)                                            |
|  MPC 求解线程  ──SPSC 队列──►  目标轨迹/参考信号              |
+-------------------------------------------------------------+
|  实时 (1kHz, SCHED_FIFO + mlockall)                          |
|  Controller Manager:                                         |
|    轨迹插值 (内环)  →  阻抗/PID 计算  →  力矩命令指针         |
+-------------------------------------------------------------+
```

---

## 21.2 PID 控制的工程化实现

### 21.2.1 增量式 PID 与抗饱和

位置伺服回路（关节控制最内环）的离散 PID：

$$ u[k] = u[k\!-\!1] + K_p(e[k] - e[k\!-\!1]) + K_i\,e[k] + K_d(e[k] - 2e[k\!-\!1] + e[k\!-\!2]) $$

增量式形式天然无"积分重启跳变"，且 `u[k]` 的连续变化本身限定了输出斜率——这是电机电流环友好的形式。

### 21.2.2 带抗饱和的 PID 插件

```cpp
// 单关节 PID: 可直接嵌入 1kHz update() 循环
struct PidCoeffs { double kp, ki, kd, i_min, i_max, u_max; };

class JointPidController {
public:
  explicit JointPidController(double dt, PidCoeffs c)
      : dt_(dt), c_(std::move(c)), u_(0.0), integral_(0.0),
        e_prev_(0.0), e_prev2_(0.0) {}

  // 硬实时安全: 无分配, 无锁, 无 I/O。单次调用 < 1µs。
  double compute(double setpoint, double measured) {
    const double e = setpoint - measured;

    // 1. 增量
    double du = c_.kp * (e - e_prev_)
              + c_.ki * e
              + c_.kd * (e - 2.0 * e_prev_ + e_prev2_);
    e_prev2_ = e_prev_;
    e_prev_ = e;

    // 2. 抗饱和 (back-calculation): 输出被钳位时回退积分项
    const double u_raw = u_ + du;
    const double u_clamped = std::clamp(u_raw, -c_.u_max, c_.u_max);
    u_ = u_clamped + c_.kd * 0.5 * (u_clamped - u_raw); // 经典抗风积
    return u_;
  }

private:
  double dt_;
  PidCoeffs c_;
  double u_, integral_, e_prev_, e_prev2_;  // 全部预分配标量
};
```

### 21.2.3 参数整定：从离线辨识到在线注入

**禁止拍脑袋整定**。工业流程：

1. **离线辨识**：对关节做正弦扫频（0.5~20Hz），记录阶跃/正弦响应，用最小二乘辨识二阶模型：
   $$ G(s) = \frac{k}{J s^2 + b s} $$
   得到惯量 $J$、阻尼 $b$。
2. **离线计算**：期望带宽 $\omega_c$（如 50 rad/s）→ $K_p = J\omega_c^2$, $K_d = 2J\omega_c\zeta$, $K_i$ 按静摩擦补偿。
3. **运行时注入**：通过第 4 章的动态参数接口，**不停机**热替换系数：

```yaml
# 参数文件 (第 4 章机制), 通过 ros2 param set 注入
joint_0: { kp: 12.0, kd: 0.9, ki: 0.3, u_max: 18.0 }
joint_1: { kp: 8.5,  kd: 0.6, ki: 0.2, u_max: 12.0 }
```

---

## 21.3 轨迹跟踪：从轨迹点到 1kHz 伺服指令

### 21.3.1 问题本质

上层（MoveIt / 规划器 / 策略网络）给出的是**低频轨迹点**（10~50Hz 的位置目标），而电机需要 **1kHz 的力矩指令**。控制器插件的工作是把两者在时间轴上对齐：

```
轨迹点 (50Hz)          插值 (1kHz)              伺服
  t0  t1  t2  t3        t0..t1 之间 50 个中间值 →  PID/阻抗
```

### 21.3.2 三次多项式时间缩放跟踪

相邻两个轨迹点之间用三次多项式插值（保证位置/速度/加速度连续，$C^2$ 平滑）：

$$ p(\tau) = p_0 + v_0\tau + \tfrac{1}{2}a_0\tau^2 + \tfrac{1}{2}(\tfrac{p_f-p_0}{T^2} - \tfrac{v_0+v_f}{T^2} \cdot T - \tfrac{v_f-v_0}{T})\tau^3 $$

工程上的关键细节——**时间缩放（Time Scaling）**：轨迹是离线规划的（假设理想速度），执行中若实际位置落后（如遇到摩擦），控制器按进度偏差缩放时间参数 $\tau$，使机器人"减速走完剩余轨迹"而不是"放弃轨迹追速度"：

```cpp
class PolynomialTrajectoryInterpolator {
public:
  // 新轨迹点到达时调用 (50Hz, 可含轻量计算)
  void advance(const TrajPoint& p) {
    finalize_current_segment(p);   // 计算当前段的 a0, a1, a2 系数
    current_ = p;
  }

  // 1kHz 调用: 纯多项式求值, 无分支, < 0.5µs
  void sample(double t, double* pos, double* vel, double* acc) {
    const double T = segment_duration_;
    double tau = t - segment_start_;
    // 时间缩放: 实际进度落后于名义进度 → 压缩时间轴
    double nominal_progress = segment_nominal_progress(t);
    double actual_progress   = (current_.pos - segment_origin_.pos)
                              / (p_target_.pos - segment_origin_.pos);
    if (actual_progress < nominal_progress - 0.02 && T > 0) {
      tau = std::min(T, std::max(0.0, actual_progress * T));
    }
    double s  = tau / T, s2 = s * s, s3 = s2 * s;
    *pos = a0_ + a1_ * s + a2_ * s2 + a3_ * s3;   // 无量纲化系数
    *vel = (a1_ + 2*a2_*s + 3*a3_*s2) / T;
    *acc = (2*a2_ + 6*a3_*s) / (T * T);
  }

private:
  // 全部在 on_segment_switch 预计算, update() 内零分配
  TrajPoint current_, p_target_, segment_origin_;
  double a0_, a1_, a2_, a3_, segment_duration_, segment_start_;
};
```

### 21.3.3 S 曲线（Jerk-Limited）

对加速度突变敏感的执行器（大型关节、移动底盘），把加速度端点约束换成 **jerk 约束**：加速度按梯形变化，位置剖面为 7 段多项式。计算量仍 < 2µs，可留在实时线程内，但对参数（最大 jerk）敏感——**jerk 过大 → 机械共振**，整定时按结构一阶固有频率的 1/3 设上限。

---

## 21.4 阻抗与导纳控制：接触式任务的力控

### 21.4.1 两种形式与实时性

| 形式 | 状态方程 | 需要力传感器？ | 单周期计算 |
|---|---|---|---|
| **阻抗控制** | $q_{ref} = q_{meas} + K^{-1}(F_{cmd} - F_{meas})$，再对 $q_{ref}$ 做位置伺服 | 是（FT 传感器） | 一次矩阵求逆（预计算）+ 加法，< 1µs |
| **导纳控制** | $\ddot{q} = M^{-1}(K(x_{ref}-x_{meas}) + D(\dot{x}_{ref}-\dot{x}_{meas}) - \tau_{meas})$，积分得速度位置 | 否（用电流估计力） | 矩阵乘 + 数值积分，< 5µs |

**选型**：刚性环境接触（打磨、装配）用阻抗（力反馈直接进位置参考）；软性/欠驱动场景（协作推物体、软体）用导纳。

### 21.4.2 阻抗控制插件（6 维笛卡尔）

```cpp
class CartesianImpedanceController : public controller_interface::MultiInterfaceController {
  void update(const rclcpp::Time&, const rclcpp::Duration& period) override {
    // 1. 读取: 末端位姿 (tf2 缓存) + FT 传感器力/力矩 (SensorInterface 指针)
    const double* f_meas = ft_sensor_state_[0]->get().data;   // [fx,fy,fz,tx,ty,tz]

    // 2. 阻抗映射: 力误差 → 末端位移修正 (K 在 on_activate 预计算逆)
    for (int i = 0; i < 6; ++i) {
      cartesian_offset_[i] = K_inv_[i] * (f_cmd_[i] - f_meas[i])
                            + D_inv_[i] * f_meas[i];          // 阻尼项
    }

    // 3. 末端位姿修正 → 数值 IK (6 维雅可比伪逆, 7 轴冗余时加零空间项)
    //    单次迭代, 雅可比在 on_segment_switch 预计算 + 增量更新
    update_joints_via_jacobian(cartesian_offset_);

    // 4. 写入关节位置命令指针 (位置伺服内环由驱动器电流环完成)
    for (int i = 0; i < n_joints_; ++i) {
      joint_cmd_[i]->get().value = q_ref_[i];
    }
  }

  // 在 on_activate 一次性完成: 逆矩阵、阻尼、雅可比基
  void on_activate() {
    Eigen::Matrix3d K = impedance_stiffness_;
    K_inv_ = K.inverse();   // 6x6 逆, 3µs, 只在激活时做
  }

  double K_inv_[6], D_inv_[6], cartesian_offset_[6];
  // ... 命令/状态指针数组, 在 on_init 按接口名解析并预分配
};
```

**实时性审计**：`update()` 内只有向量加减、标量乘、一次 6×6 雅可比更新——**无矩阵求逆、无分配、无锁**，单次 < 10µs，1kHz 余量充足。若换到 7 轴冗余臂，零空间投影多一次 7×7 运算（~50µs），依然可留实时线程。

---

## 21.5 MPC：重算法的外环化部署

### 21.5.1 架构：求解线程与执行线程分离

MPC 在每周期求解一个 $N$ 步时域的约束优化（QP 或非线性规划），计算量 $10^5 \sim 10^6$ 次浮点运算，**绝不可放进 1kHz 回路**。部署形态：

```
+--------------------------+      +------------------------------+
| MPC 求解线程 (20Hz)      |      | 执行线程 (1kHz, 实时)         |
|  - 观测 (SPSC 队列读入)   | SPSC |  - 轨迹插值 (21.3 节)          |
|  - 预测模型 rollout       | ───► |  - 取 MPC 输出的首段轨迹       |
|  - QP 求解 (OSQP/OSQP-64)|      |  - PID 内环伺服               |
|  - 只采纳第 1 步 (receding)|     |                               |
+--------------------------+      +------------------------------+
```

### 21.5.2 求解器的 Linux 部署要点

- **求解器选型**：凸 QP（线性预测模型 + 凸约束）用 OSQP / qpOASES——求解时间稳定在 5~50ms，**可预测**。非线性模型预测（NMPC）用 acados——首次生成代码 + 编译，运行期求解 5~20ms，但内存工作集需 `mlockall`（第 8 章）。
- **热启动（Warm Start）**：每周期用上一轮解初始化 KKT 乘子，迭代数从 100+ 降到 10~30，延迟下降 3~5 倍。**工作缓冲区必须预分配**（求解器句柄在 `on_init` 创建，禁止运行期 realloc）。
- **失败降级**：求解器返回 infeasible 或超时时，**回退到当前 PID 保持 + 减速**，而非沿用陈旧解。这个降级分支就是第 19 章 推理服务降级策略的同一模式——"慢外环永远不能卡死快内环"。

```cpp
void mpc_solve_loop() {   // 独立线程, 20Hz
  while (rclcpp::ok()) {
    auto obs = obs_queue_.pop();          // SPSC: 100Hz 观测的最新值
    if (!obs) { sleep_for(10ms); continue; }

    auto t0 = std::chrono::steady_clock::now();
    auto status = osqp_solver_.warm_start_solve(*obs, N_horizon_);
    auto dt = std::chrono::steady_clock::now() - t0;

    if (status == SolveStatus::Optimal && dt < max_solve_time_) {
      cmd_queue_.push(mpc_output_.first_step);   // 仅首发指令, 经 SPSC 下发
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "MPC degraded: status=%d, %lldµs → fallback to hold",
        (int)status, dt.count() / 1000);
      cmd_queue_.push(hold_command_);
    }
  }
}
```

---

## 21.6 参数热切换与算法 A/B

复用第 4 章动态参数 + 第 13 章控制器热切换机制，算法实验可以**不停机**进行：

```bash
# 1. 切换算法策略 (整定对比: PID vs 阻抗)
ros2 control switch_controllers \
  --deactivate joint_pid_controller \
  --activate impedance_controller --strict

# 2. 热更新系数 (触发 on_set_params 回调, 插件内做平滑系数插值)
ros2 param set /impedance_controller stiffness 450.0
ros2 param set /impedance_controller damping 12.0
```

工程细节：`on_set_params` 中**禁止**直接用新系数替换——新参数与当前系数做 100ms 线性 ramp，避免参数跳变激发机械共振。

---

## 21.7 本章总结

- 控制算法按**单周期计算量分级**：< 50µs 的（PID / 轨迹插值 / 阻抗）进 1kHz 控制器插件；MPC 这类重算法放独立求解线程，经第 13 章 SPSC 队列只下发首段指令。
- PID 采用**增量式 + back-calculation 抗饱和**，系数由正弦扫频辨识二阶模型后离线计算，经第 4 章动态参数接口热注入。
- 轨迹跟踪的核心是**时间缩放插值**：$C^2$ 连续的多项式剖面 + 按实际进度压缩时间轴，1kHz 采样单次 < 0.5µs。
- 阻抗控制 = 预计算逆矩阵 + 一次 6 维映射 + 雅可比 IK，单次 < 10µs 可留实时线程；导纳控制用电流估计力，适合无力传感场景。
- MPC 部署三要素：**热启动、工作集 `mlockall`、求解失败回退保持**——慢外环的任何故障都不允许波及快内环。

---

*本章参考 [datawhalechina/dive-into-embodied-ai](https://github.com/datawhalechina/dive-into-embodied-ai) 控制器系列教程（PID 工程、状态空间、轨迹跟踪、MPC、阻抗控制），与你的手册第 13 章（ros2_control 框架）、第 8 章（实时内核）、第 4 章（动态参数）建立工程集成桥梁。*
