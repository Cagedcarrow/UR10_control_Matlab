# 03 碰撞检测与 C++ MEX 加速

> 这一篇重点展示你的**工程落地能力与性能优化思维**——面试官看到“MATLAB + C++ MEX + FCL + Eigen3 + KDL + thread_local”通常会认为你不仅懂控制理论，还具备扎实的系统开发能力。

---

## 1. 三类碰撞检测设计

铲泥任务中铲斗贴近盆壁运动，项目在 MATLAB 层（`collision/rtfg_collision.m`）和 C++ 层（`mex/src/collision_checker.cpp`）实现了三类碰撞检测，统一使用 **2 mm 安全间隙阈值**（`clearanceThreshold = 2e-3`）：

| 碰撞类型 | 检测对象 | 物理风险 |
| :--- | :--- | :--- |
| **自碰撞（Self-collision）** | UR10 各连杆之间（排除相邻连杆） | 折叠构型下大臂/小臂/腕部互相干涉 |
| **工具-本体（Tool-Robot）** | 铲斗末端工具 vs 机械臂连杆 | 腕部大角度翻转时铲斗刮碰小臂或底座 |
| **工具-盆体（Tool-Basin）** | 铲斗末端工具 vs 盆体包围盒（`BasinBox`） | 切入或圆弧装载阶段铲斗撞穿盆壁/盆底 |

> **工程细节**：碰撞检测使用的是精简版 URDF `environmental_model/ur10_shovel_only.urdf`，剥离了不必要的静态展示网格，显著降低几何求交开销。

---

## 2. C++ MEX 加速层架构

`realtime_trajectory_fit_gui/mex/src/` 共包含 **6 个 `.cpp` + 5 个 `.h`**，采用清晰的模块化分层：

| 文件 | 核心职责 |
| :--- | :--- |
| `types.h` | 定义全部 C++ 数据结构：`RobotModel`、`SegmentSpec`、`BasinBox`、`SolverConfig` 等 |
| `robot_model.cpp` | 使用 `urdfdom` 解析 URDF，构建 `KDL::Chain`，提供正运动学（FK）、数值雅可比与 STL 网格解析 |
| `ik_solver.cpp` | 实现自定义自适应 DLS 与 KDL LMA 双求解器，及多种子扩展逻辑 |
| `collision_checker.cpp` | 基于 **FCL**（Flexible Collision Library）实现三类碰撞检测，利用 `thread_local` 缓存避免重复分配 |
| `trajectory_solver.cpp` | 完整求解管线：**锚点 IK → 五次多项式回放 → 稀疏碰撞复检** |
| `mex_entry.cpp` | `mexFunction` 入口：负责 MATLAB `mxArray` 结构体与 C++ 对象之间的双向转换 |
| `utils.cpp` | 数学工具函数：`poseError`、`slerp`（四元数球面线性插值）、`quinticBlend`、`continuityCost` |

### 求解管线中的“稀疏碰撞复检”优化
在 `trajectory_solver.cpp` 中，不是对每一个插值微步都做昂贵的 FCL 网格求交，而是采用：
1. 先对**降采样后的锚点**求 IK；
2. 用**五次多项式**回放插值出密集关节序列；
3. 对密集序列执行**稀疏碰撞复检**，在精度与耗时之间取得平衡。

---

## 3. 编译与依赖生态

编译脚本位于 `realtime_trajectory_fit_gui/mex/build_mex.m`，编译产物为预编译动态库 `mex/bin/rtfg_solver_mex.mexa64`，关键编译参数为 **`-std=c++17 -O3`**。

主要 C++ 依赖库：
- **Eigen3**：高性能矩阵/向量运算（DLS 求逆、位姿变换）
- **FCL (`libfcl-dev`)**：三维网格与包围盒的碰撞检测/最小距离计算
- **Orocos KDL (`liborocos-kdl-dev`)** + **ROS 2 Humble `kdl_parser`**：运动学链构建与 FK/IK 计算
- **urdfdom (`liburdfdom-dev`)** + **console_bridge**：URDF 模型解析

性能基准测试脚本：
- `realtime_trajectory_fit_gui/mex/benchmark_mex_vs_matlab.m`
- `realtime_trajectory_fit_gui/mex/benchmark_simple.m`

---

## 4. 双链路自动回退设计（工程亮点）

```mermaid
flowchart LR
    Call[rtfg_kinematics.m<br/>trackTrajectory] --> Try[尝试调用 C++ MEX<br/>rtfg_solver_mex.mexa64]
    Try -->|成功| Ok[直接返回轨迹与碰撞结果]
    Try -->|未编译 / 求解异常| Fallback[自动回退到 MATLAB 主链]
    Fallback --> Ok
```

**为什么要保留双链路，而不是直接删掉 MATLAB 实现？**
1. **可移植性**：在没有安装 Eigen/FCL/KDL/ROS 2 依赖的纯 MATLAB 环境下，项目仍可开箱运行。
2. **鲁棒性**：当 C++ 层因极端参数或边界情况求解失败时，GUI 不会崩溃，自动回退到 MATLAB 链路兜底。
3. **可验证性**：方便做 **MEX vs MATLAB 交叉验证与性能基准测试**（`benchmark_mex_vs_matlab.m`），确保 C++ 移植没有引入数学偏差。

---

## 5. 复试高频口语话术

> “因为 GUI 调参需要实时反馈，纯 MATLAB 跑一整条轨迹的 IK 加碰撞检测比较慢。所以我把最耗时的计算核心用 **C++17** 重写成了 MEX 模块，底层用 **Eigen3** 做矩阵计算、**KDL** 建运动学链、**FCL** 做碰撞检测，同时加了 `thread_local` 缓存和稀疏碰撞复检来进一步压低耗时。同时我保留了 **MEX 优先、MATLAB 自动回退**的双链路机制，既保证了性能，又保证了跨环境可用性和结果可校验。”