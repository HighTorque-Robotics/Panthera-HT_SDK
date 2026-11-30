# C++ 与 Python 接口对应及兼容性

实现位于 `src/panthera/Panthera.cpp`，声明位于 `include/panthera/Panthera.hpp`。
本文说明 C++ 与 Python 接口的对应关系、离线计算能力和兼容性限制。Windows 安装及运行入口见 [C++ SDK 说明](../README.md)。

## 接口对应

| Python | C++ |
|---|---|
| `get_jacobian` | `getJacobian(q)`，6×N，前三行为线速度，后三行为角速度，世界对齐 |
| `get_manipulability` | `getManipulability(q)` |
| `compute_damped_pseudoinverse` | `computeDampedPseudoinverse(J, damping)` |
| `inverse_kinematics` | `inverseKinematics(...)`，新增阻尼、自适应、多初始值参数重载 |
| `compute_cartesian_path` | `computeCartesianPath(waypoints, avoid_collisions, initial_q)` |
| `compute_time_parameterization` | `computeTimeParameterization(positions, duration)`，0 表示自动计算 |
| `smooth_trajectory_spline` | `smoothTrajectorySpline(positions, timestamps)` |
| `_execute_trajectory` | `executeTrajectory(trajectory, max_torque, cancel)` |
| `moveL` | `moveL(position, rotation, duration, use_spline, max_torque, cancel)` |
| `moveJ` | `moveJ(...)`，兼容现有 `jointsSyncArrival` |
| `rotation_matrix_from_euler` | `rotationMatrixFromEuler(roll,pitch,yaw)`，输入弧度 |
| `gripper_control_MIT(..., send=False)` | `gripperControlMIT(..., false)`，仅暂存、不立即发送 |

新轨迹数据类型：`CartesianPose`、`CartesianPath`（positions/fraction）、`TimedTrajectory`（positions/velocities/accelerations/timestamps）。`validateTrajectory()` 可离线检查轨迹采样点的限位和时间信息。

## 不接机械臂也能调用数学接口

```cpp
#include "panthera/Panthera.hpp"

using panthera::Panthera;
Panthera arm("path/to/Follower.yaml", Panthera::ConnectionMode::ModelOnly);
std::vector<double> q{0, 0.8, 0.8, 0, 0, 0};
auto pose = arm.forwardKinematics(q);
auto J = arm.getJacobian(q);
auto gravity = arm.getGravity(q);
auto solution = arm.inverseKinematics(pose.position, &pose.rotation, q);

// 修改终点，再计算路径；不发送任何电机指令。
auto q_end = q;
q_end[0] += 0.01;
auto end = arm.forwardKinematics(q_end);
auto path = arm.computeCartesianPath(
    {{pose.position, pose.rotation}, {end.position, end.rotation}}, false, q);
if (path.fraction == 1.0) {
    auto times = arm.computeTimeParameterization(path.positions);
    auto trajectory = arm.smoothTrajectorySpline(path.positions, times);
    arm.validateTrajectory(trajectory);
}
```

`ModelOnly` 不打开串口，不启动通信线程；数学函数请显式传入关节角、速度。省略参数而需要读取当前状态时会抛出异常，控制接口也会拒绝执行。此模式不模拟机械臂状态。

## 实机调用

```cpp
Panthera arm("path/to/Follower.yaml");
// 保持当前姿态，移动到指定笛卡尔位置。
bool completed = arm.moveL(Eigen::Vector3d(0.4, 0.0, 0.3));
```

`moveL` 使用位置线性插值、姿态四元数 SLERP、连续种子逆解和关节跳变检查。只有完整路径才执行。执行方式与 Python 当前实现一致：MIT 控制加重力前馈，完成返回表示指令发送完成，不保证反馈已经到达。可通过最后一个回调参数传入取消条件；取消或发送失败会发送停止指令。末点正常完成时保持最后一条命令。

时间参数化按整条连续样条的速度、加速度估计所需时长，不在每个路径细分点重复起停；指定时间短于估计下限会拒绝。三次样条首尾速度为零。执行前重新校验采样点的位置、速度、加速度和相邻样本变化；超限会抛出异常，不静默裁剪路径。本实现不是 MoveIt 的完整时间最优规划器，也不提供碰撞检测：`avoid_collisions=true` 会报错。

## 实现行为

- 默认最大力矩/速度数组在正确的关节数量确定后生成；缺省值分别为 10 Nm、1 rad/s，加速度 2 rad/s²。
- 动力学向量和矩阵按 `joint_names` 对应的 `idx_v` 提取；不再假设模型前六个自由度就是机械臂。
- CRBA 质量矩阵补齐下三角，再计算惯性项。
- FK、Jacobian、IK 使用同一个配置末端坐标系及工具偏移。
- `inverseKinematics(..., nullptr, ...)` 按 Python 接口说明只约束位置。Python 当前内部实现仍会用单位旋转矩阵，本 C++ 实现修复了这个说明与实现不一致的问题。需要单位姿态时请显式传 `Eigen::Matrix3d::Identity()`。
- DLS 使用合理阻尼、多初始值及限位内回溯，优先使用调用者的初始角；失败返回空向量。
- 摩擦补偿支持单夹爪向量及任意等长向量，修复原遥操作例程传单元素向量导致的越界访问。
- 增加有限值、数组长度、时长、增益、时间戳和限位校验。无效输入抛出 `std::invalid_argument`；离线状态/控制请求抛出 `std::logic_error`。
- 等待位置反馈时不重复发送上一条暂存命令。

## 配置与兼容性

继续读取 `robot.max_torque`、`velocity_limits`、`joint_limits`、`gripper_limits`；新增可选 `robot.acceleration_limits` 及 `moveit_cartesian.eef_step/jump_threshold/resample_dt`，缺省分别为 2.0（每关节）、0.002、1.5、0.01。

`urdf.end_effector_link` 必须在模型中存在。旧 C++ 配置使用末关节 `joint6` 时，默认保留原来的 X 方向 0.14 m 工具偏移；配置为实体末端 link（例如 Python 的 `gripper_center_link`）时默认不另加偏移。可用 `urdf.tool_offset: 0.0` 显式覆盖，避免工具偏移重复计算。`rotationMatrixToEuler` 继续返回角度，新增的 `rotationMatrixFromEuler` 接收弧度。

目前仍要求机械臂电机加夹爪的布局，**未移植 Python 的无夹爪电机配置过滤、URDF 质量裁剪**。`gripper_installed: false` 会在打开串口前明确拒绝。也不支持多自由度/连续旋转编码关节；配置中的活动关节须为标量 revolute/prismatic。

头文件增加了成员，C++ ABI 有变化：替换 DLL 时，使用此头文件的 C++ 程序和 C ABI 桥接都必须一起重新编译。原 C# 例程使用的桥接已重编；新增规划接口当前提供在 C++ 中，未额外扩展 C# P/Invoke API。

## 验证

Windows 本机执行：

```powershell
& .\scripts\test_windows_panthera.ps1
```

脚本在 `ModelOnly` 模式测试原 C++ 配置和 Python 新模型，包括数值雅可比、正逆解、动力学恒等式、质量矩阵、路径/样条、非法输入。`PANTHERA_BUILD_TESTS=ON` 可在其他 CMake 构建中启用 `panthera_math_test`。未执行实机运动、标定或遥操作；Windows 调度不保证硬实时。
