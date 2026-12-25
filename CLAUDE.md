# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

UR10 六轴协作机械臂铲泥（scooping）任务自动化控制系统。核心功能：三段铲泥轨迹生成（切入→圆弧→提升）、逆运动学求解、碰撞检测、实时机械臂 TCP 通信、3D 可视化。MATLAB R2025a + C++ MEX 双链路架构，MEX 优先、MATLAB 回退。

## Commands

```matlab
% 启动主 GUI（轨迹拟合系统，当前主线）
main_realtime_trajectory_fit_gui

% 实时关节控制 GUI（需连接 UR10 硬件）
ur10_gui_control

% URDF 模型预览
show_assembly_urdf

% 编译 C++ MEX 加速模块
addpath(fullfile(pwd, 'realtime_trajectory_fit_gui', 'mex'));
build_mex

% MEX vs MATLAB 性能基准测试
cd('realtime_trajectory_fit_gui/mex')
benchmark_mex_vs_matlab
```

**依赖安装**（MEX 编译需要，纯 MATLAB 运行不需要）：
```bash
sudo apt install libeigen3-dev libfcl-dev liborocos-kdl-dev liburdfdom-dev libconsole-bridge-dev
# ROS 2 Humble 提供 kdl_parser
```

## Architecture

```
main_realtime_trajectory_fit_gui.m   ← 主入口：GUI 初始化、回调绑定、state 管理
├── ui/rtfg_ui.m                    ← UI 构建（控件行 + 子窗口滑条）
├── rendering/rtfg_render.m         ← 3D 场景渲染（机器人 + 轨迹 + 碰撞标记）
├── kinematics/rtfg_kinematics.m    ← IK 求解调度、MEX 回退、轨迹拟合核心
├── collision/rtfg_collision.m      ← 三类碰撞检测（自碰撞/工具-本体/工具-盆体）
├── trajectory/rtfg_quintic_joint_series.m ← 五次多项式关节空间插值
├── io/rtfg_io.m                    ← YAML 读写、URDF 写回、路径管理
├── utils/rtfg_utils.m              ← 位姿变换、轨迹变换、向量工具
└── mex/                            ← C++ MEX 加速层
    ├── src/{trajectory_solver, ik_solver, collision_checker, robot_model, utils}.cpp
    ├── src/mex_entry.cpp           ← MEX 入口（mxArray ↔ C++ 转换）
    └── build_mex.m                 ← 编译脚本（依赖 Eigen3/FCL/KDL/urdfdom/ROS2）
```

**数据流**：用户调参 → state 结构体更新 → 刷新场景 → 生成 3D 轨迹 → `trackTrajectory`（MEX 优先，失败回退 MATLAB 主链）→ 结果写回 state → 渲染更新。

**state 结构体**是全局数据总线，包含 `robot`, `currentQ`, `pose`, `trajParams`, `envGeom`, `collisionEnv`, `collisionConfig`, `paths`, `traj`, `previewQSeries` 等字段。

## Key Technical Details

- **铲泥轨迹三段式**：seg0 斜线切入（沿 θ 角）→ seg1 圆弧装载（半径 ~0.4m）→ seg2 垂直提升（沿世界 Z 轴），轨迹在 YOZ 平面，xPlane 控制 X 截面位置
- **IK 求解**：多级权重（strict→relaxed→very_relaxed→position_only）+ 多种子策略（q_prev → home_q → 零构型 → 关节5/6 ±2π 包裹 → 96 随机种子），连续性代价 `norm(dq) + 0.65*norm(ddq)`
- **MEX C++ IK**：自定义阻尼最小二乘法（DLS），自适应阻尼 λ，步长限制 ≤0.45rad，最大 60 次迭代；KDL LMA 求解器已实现但实际未启用（成功率/速度不如 DLS）
- **碰撞间隙阈值**：2mm（`clearanceThreshold = 2e-3`）
- **UR10 DH 参数**：标准改进 DH，TCP 连杆名为 `sensor_shovel_tcp`，基座为 `ur10`
- **URDF 模型**：`environmental_model/assembly_with_block_with_basin.urdf`（完整场景），`environmental_model/ur10_shovel_only.urdf`（碰撞检测用）
- **YAML 配置**：`realtime_trajectory_fit_gui/environment_runtime_config.yaml` 存储轨迹参数和环境位姿

## MEX C++ Layer

C++ 源文件位于 `realtime_trajectory_fit_gui/mex/src/`，6 个 `.cpp` + 5 个 `.h`：
- `types.h` — 所有数据结构（RobotModel, SegmentSpec, BasinBox, SolverConfig 等）
- `robot_model.cpp` — URDF 加载（urdfdom + KDL chain 构建）、FK、数值雅可比、STL 解析
- `ik_solver.cpp` — 自定义 DLS + KDL LMA 双求解器，种子扩展
- `collision_checker.cpp` — FCL 碰撞（自碰撞/工具-本体/工具-盆体），thread_local 缓存
- `trajectory_solver.cpp` — 完整求解管线：锚点 IK → 五次多项式回放 → 稀疏碰撞复检
- `mex_entry.cpp` — `mexFunction` 入口，MATLAB struct → C++ → 输出 struct
- `utils.cpp` — poseError, slerp, quinticBlend, continuityCost 等数学工具

编译产物：`mex/bin/rtfg_solver_mex.mexa64`（已预编译）。`build_mex.m` 使用 `-std=c++17 -O3`。

## Other Significant Modules

- `shovel_with_tcp_rot/mud_smearing_trajectory_fitting/` — 独立的抹泥（wall-contact mud smearing）轨迹拟合工作流，包含运动学、轨迹生成、可视化子模块
- `real_csv_fit_control/` — CSV 关节数据拟合与回放控制系统（读取历史 CSV → 拟合 → 通过 UR10 端口回放）
- `test/virtual/ur10_virtual_jointspace.slx` — Simulink 虚拟关节空间仿真模型
- `test/virtual/build_ur10_virtual_robot.m` — 从 URDF 构建虚拟机器人
- `test/tarjectory_plan/` — 2D/3D 轨迹规划原型与 GUI

## UR10 Real-Time Communication

- 端口 30003：RTDE 实时数据流（125Hz），q_actual 偏移量 253 字节（1-based），大端序 double
- 端口 30002：URScript 指令发送（movej/stopj）
- 有效包长：1220/1116/1108 字节（取决于固件版本）
- `ur10_gui_control.m` 和 `ur10_realtime_sync.m` 处理实时通信

## Notes

- `.mcp.json` 配置了 matlab-mcp-core-server，路径指向 `/mnt/data_ntfs3g/Matlab2025`，workspace 为 `/home/liuxiaopeng/公共的/MATLAB_ur10_control`
- 当前 MEX 整条轨迹的连续 IK 稳定求解仍在优化中（首段/切入段鲁棒性待提升），GUI 有自动回退机制
- `test/capsule-8515919/` 是参考代码（逆动力学），不接入主链
- 完整技术手册见 `project.md`（19 章，2104 行）
