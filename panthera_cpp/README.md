# Panthera-HT C++ SDK · Windows

面向 Windows 10/11 x64 的 C++ 原生 SDK，提供机械臂控制、运动学、动力学和底层电机接口。

## 项目结构

下列路径相对于安装后的 `C:\PantheraHT\cpp\panthera_cpp`：

| 路径 | 用途 |
| --- | --- |
| `robot_cpp\example\` | 机械臂例程；共用控制逻辑位于 `MigrationSupport.hpp` 等头文件 |
| `robot_cpp\include\panthera\`、`robot_cpp\src\panthera\` | 机械臂 SDK 接口与实现 |
| `robot_cpp\robot_param\` | 主从臂 YAML 和电机参数 |
| `robot_cpp\Panthera-HT_description\` | URDF 和模型资源 |
| `robot_cpp\tests\`、`motor_cpp\tests\` | 机械臂层和底层软件测试 |
| `motor_cpp\include\`、`motor_cpp\src\` | 底层电机、串口和 CAN 协议接口与实现 |
| `motor_cpp\example\`、`motor_cpp\robot_param\` | 底层工具与参数 |
| `motor_cpp\msg\`、`motor_cpp\third_part\` | 消息定义与依赖源码 |
| `run.cmd`、`run-example.ps1` | 运行入口与配置、参数处理 |
| `build.cmd`、`build.ps1`、`package_windows.py` | 二次开发的编译和运行文件收集流程，应保留 |

安装根目录 `C:\PantheraHT\cpp` 下，`scripts` 保存共享启动、编译脚本，`build` 保存编译产物，`dist\cpp\Panthera-Cpp-Windows-x64` 保存实际运行的 EXE、DLL 和资源。`panthera_c#\native` 是构建所需的 C ABI 桥接，`native-runtime` 供 C# 安装使用。

日常开发主要修改 `robot_cpp\example`、SDK 接口和实现。安装目录与下载的项目目录相互独立，修改项目目录不会自动改变已安装的 SDK。

## 安装

运行 `packages\Panthera-Cpp-Setup.exe`，按向导完成安装。首次安装需要联网下载缺少的依赖，部分步骤需要管理员权限。

安装器准备 Conda 环境、VS 2022 Build Tools、MSVC 和 Windows SDK，并编译例程。默认开发目录为 `C:\PantheraHT\cpp\panthera_cpp`，构建工具默认位于 `C:\PantheraBuildTools`。

## 首次运行

先连接电源、CAN 和 USB 通信板，并核对 YAML 中的电机 ID、数量、CAN 通道和夹爪配置。在 PowerShell 中执行：

```powershell
cd C:\PantheraHT\cpp\panthera_cpp
.\run.cmd doctor
.\run.cmd 0_robot_get_state
```

`doctor` 检查运行文件，不连接硬件；状态例程能读取实机关节信息才说明通信正常。按 `Ctrl+C` 退出，同一串口不能被多个程序占用。桌面入口若打开 CMD，查看目录使用 `dir`。

运动和标定例程需要 `--execute`。执行前检查目标姿态和参数，并确认周围空间安全。`0_robot_set_zero` 是当前位置零点标定，不是回零运动。

## 常用例程

以下命令在安装后的 SDK 目录执行：

```powershell
.\run.cmd --list
.\run.cmd 1_Joint_PosVel_control --execute
.\run.cmd 1_moveJ_control --execute
.\run.cmd 2_gravity_compensation_control --execute
.\run.cmd 5_trajectory_gui --execute
.\run.cmd 5_record_trajectory --execute
.\run.cmd 5_replay_trajectory --execute --file .\motion.jsonl
.\run.cmd motor_01_motor_get_status --com COM7
```

回放文件应替换为实际路径。GUI 地址打印在终端，使用 `Ctrl+C` 退出后台程序。单电机例程需先核对 `single_motor.yaml`；COM7 仅为示例。

双臂使用不同的配置和端口，例如：

```powershell
.\run.cmd 5_teleop_control --config .\robot_cpp\robot_param\Follower.yaml --leader .\robot_cpp\robot_param\Leader.yaml --com COM7 --leader-com COM8 --execute
```

`1_Joint_PosVel_control`、`1_moveJ_control` 共用到位容差为 `0.1 rad`，超时打印各关节误差；其他例程可能采用独立的等待逻辑。

`6_moveL_rotate_control` 在连接实机前预检全部姿态路径，任何段失败均不启动运动。圆锥示例采用 15° 倾斜并抵消附带偏航，不再执行原来的整圈腕部旋转。可先运行 `.\run.cmd 6_moveL_rotate_control --simulate` 检查当前模型。预检只验证模型和关节限制，不检查碰撞，也不能保证实机跟踪或退出后保持位置。程序正常结束或异常退出后可能失去支撑，应使用机械支撑，不能将 `motor brake` 视为位置锁定。

轨迹计时按整条连续样条计算，不在每个细分点重复起停。可满足配置的速度、加速度限制时采用例程指定时长，否则延长；不会为匹配 Python 而跳过限速检查。

## 配置与模型

当前机械臂接口要求六关节加夹爪布局，`gripper_installed: false` 会被拒绝。无夹爪实机请勿直接套用此配置。

以下路径相对于安装后的 SDK 目录：

| 修改内容或启动方式 | 默认位置 |
| --- | --- |
| `run.cmd` 机械臂配置 | `robot_cpp\robot_param\Follower.yaml` |
| 电机 ID、数量、CAN、串口 | 上述 YAML 引用的 `robot_cpp\robot_param\motor_param\` 文件 |
| 质量、质心和惯量 | YAML 引用的 URDF，默认在 `robot_cpp\Panthera-HT_description\urdf\` |
| 直接启动发布 EXE 的配置 | `..\dist\cpp\Panthera-Cpp-Windows-x64\robot_param\Follower.yaml` |
| 单电机配置 | `..\dist\cpp\Panthera-Cpp-Windows-x64\robot_param\single_motor.yaml` |

使用 `--config` 可指定其他 YAML。未设置 `Serial_Ports` 时，Windows 按通信板 USB 接口 `MI_` 编号排序自动选口；已设置时优先使用 YAML。`--com COM7` 可临时覆盖，不修改原文件。多端口顺序对应 `serial_id`，COM 数字大小不代表 CAN 通道顺序。接口编号缺失或重复时需显式指定端口。

退出程序并备份后修改实际加载的配置或 URDF，保存后重新启动即可，无需编译。URDF 的 `<inertial>` 中，`mass` 单位 kg，质心 `origin xyz` 单位 m。重新安装或更新运行文件可能覆盖自定义模型，建议另存。

## 二次开发

在 `C:\PantheraHT\cpp\panthera_cpp` 中修改 `.cpp`、`.hpp` 后重新编译，无需重新安装。先退出正在运行的例程，避免 EXE 或 DLL 被占用。

```powershell
cd C:\PantheraHT\cpp\panthera_cpp
conda activate panthera
$EnvPath = $env:CONDA_PREFIX
.\build.cmd -EnvironmentPath $EnvPath
.\run.cmd doctor
```

也可用 `conda env list` 查出实际环境路径并传给 `-EnvironmentPath`。首次构建或清理 CMake 配置时添加 `-Fresh`。输出位于 `C:\PantheraHT\cpp\dist\cpp\Panthera-Cpp-Windows-x64`，`run.cmd` 使用此处的 EXE。

编译依赖安装器准备的 Conda 环境及 `C:\PantheraBuildTools`。修改 `.ps1`、`.cmd` 保存后下次运行直接生效。修改 C ABI 供 C# 使用时，还需将重新生成的原生 DLL 更新至 C# 运行目录。

## 常见问题

| 现象 | 检查方法 |
| --- | --- |
| 找不到 `run.cmd` | 进入 `C:\PantheraHT\cpp\panthera_cpp` |
| 提示需要 `--execute` | 确认运动目标和参数后，在命令末尾加 `--execute` |
| 自动检测不到端口 | 检查通信板连接，必要时用 `--com` 指定设备管理器中的实测端口 |
| `Move timeout` | 查看关节误差，检查姿态、负载、力矩和电机状态，不要直接跳过到位检查 |
| 环境路径不存在或缺少 GLib | 用 `conda env list` 确认实际路径，不要假定为 `C:\panthera-env` |
| 缺少 `panthera-env.txt` | 编译时直接传入实际 `-EnvironmentPath` |
| 缺少 DLL 或配置 | 保留完整发布目录，不要只复制单个 EXE |
| 配置修改不生效 | 区分 `run.cmd` 和直接启动 EXE 的配置路径，检查 `--config` |
