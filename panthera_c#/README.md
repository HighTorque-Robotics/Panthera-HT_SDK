# Panthera-HT C# SDK · Windows

面向 Windows 10/11 x64 的 C# SDK，通过 C ABI/P/Invoke 调用 C++ 原生实现，提供机械臂与单电机例程。

## 项目结构

下列路径相对于安装后的 `C:\PantheraHT\csharp\panthera_c#`：

| 路径 | 用途 |
| --- | --- |
| `Panthera.Examples\` | 例程项目，修改动作时编辑对应的 `.cs` |
| `Panthera.Examples\Program.cs` | 例程注册、参数解析和调度 |
| `Panthera.Examples\CartesianSupport.cs` | 共用运动、到位等待等逻辑 |
| `Panthera.Examples\ComArguments.cs` | 自动选口及显式串口参数处理 |
| `Panthera.Examples\motor_example\` | 单电机例程 |
| `Panthera.SDK\` | 机器人接口、原生调用、轨迹和临时配置封装 |
| `native\` | C ABI 桥接源码；修改后需要编译原生 DLL |
| `run.cmd`、`run-example.ps1` | 统一运行入口和源码开发辅助入口 |
| `build.cmd`、`build.ps1`、`package_native.py`、`package_zip.py` | 完整源码构建及依赖收集辅助文件 |

安装根目录 `C:\PantheraHT\csharp` 下，`scripts\run-sdk.ps1` 是共享入口，`dist\csharp\Panthera-CSharp-Windows-x64` 是实际运行目录，内含 EXE、托管 DLL、原生 DLL、`robot_param` 和模型资源。

日常开发主要修改 `Panthera.Examples` 或 `Panthera.SDK`，再发布到运行目录。安装目录与下载的项目目录相互独立，修改项目目录不会自动改变已安装的 SDK。

## 安装

按以下顺序运行 `packages` 中的安装器：

1. `Panthera-Cpp-Setup.exe`
2. `Panthera-CSharp-Setup.exe`

C# 必须先安装 C++；安装器从 `C:\PantheraHT\cpp\native-runtime` 复制原生依赖，并准备 .NET 10 SDK、发布 C# 例程。默认开发目录为 `C:\PantheraHT\csharp\panthera_c#`。

首次安装需要联网下载缺少的依赖，部分步骤需要管理员权限。

## 首次运行

先连接电源、CAN 和 USB 通信板，并核对 YAML 中的电机 ID、数量、CAN 通道和夹爪配置。在 PowerShell 中执行：

```powershell
cd 'C:\PantheraHT\csharp\panthera_c#'
.\run.cmd doctor
.\run.cmd 0_robot_get_state
```

`doctor` 是离线自检，不连接硬件；状态例程能读取实机关节信息才说明通信正常。按 `Ctrl+C` 退出，同一串口不能被多个程序占用。桌面入口若打开 CMD，查看目录使用 `dir`。

运动和标定例程需要 `--execute`。执行前检查目标姿态和参数，并确认周围空间安全。`0_robot_set_zero` 是当前位置零点标定，不是回零运动。

## 常用例程

以下命令在安装后的 SDK 目录执行：

```powershell
.\run.cmd --list
.\run.cmd 1_Joint_PosVel_control --execute
.\run.cmd 1_moveJ_control --execute
.\run.cmd 2_gravity_compensation_control --execute
.\run.cmd 5_trajectory_gui --execute
.\run.cmd 5_record_trajectory --execute --file .\motion.jsonl
.\run.cmd 5_replay_trajectory --execute --file .\motion.jsonl
.\run.cmd motor_01_motor_get_status --com COM7
```

回放文件应替换为实际路径。GUI 地址打印在终端，使用 `Ctrl+C` 退出后台程序。单电机例程需先核对 `single_motor.yaml`；COM7 仅为示例。

双臂不自动选口，使用不同的配置和端口，例如：

```powershell
.\run.cmd 5_teleop_control --config ..\dist\csharp\Panthera-CSharp-Windows-x64\robot_param\Follower.yaml --leader ..\dist\csharp\Panthera-CSharp-Windows-x64\robot_param\Leader.yaml --com COM7 --leader-com COM8 --execute
```

`1_Joint_PosVel_control`、`1_moveJ_control` 共用到位容差为 `0.1 rad`，超时打印各关节误差；其他例程可能采用独立的等待逻辑。离线流程检查可使用 `.\run.cmd 1_Joint_PosVel_control --simulate --seconds 30`，不代表已验证真实运动或动力学。

`6_moveL_rotate_control` 在连接实机前用真实模型预检全部 12 段轨迹，失败时不连接串口、不开始运动。圆锥采用 15° 倾斜并抵消附带偏航。可先运行 `.\run.cmd 6_moveL_rotate_control --simulate` 完整检查当前模型。预检不检查碰撞，也不保证实机跟踪或退出后保持位置；正常结束、异常或断电仍可能失去支撑，需要可靠机械支撑。

轨迹计时按整条连续样条计算，不在每个细分点重复起停。可满足配置的速度、加速度限制时采用例程指定时长，否则延长；不会为匹配 Python 而跳过限速检查。

## 配置与模型

当前机械臂接口要求六关节加夹爪布局，`gripper_installed: false` 会被拒绝。无夹爪实机请勿直接套用此配置。

默认运行目录为 `C:\PantheraHT\csharp\dist\csharp\Panthera-CSharp-Windows-x64`，以下路径相对于该目录：

| 修改内容 | 文件或位置 |
| --- | --- |
| 主从臂配置、夹爪和关节限位 | `robot_param\Follower.yaml`、`robot_param\Leader.yaml` |
| 电机 ID、数量、CAN 和串口 | YAML 引用的 `robot_param\motor_param\` 文件 |
| 质量、质心和惯量 | YAML 引用的 URDF，默认在 `Panthera-HT_description\urdf\` |
| 单电机参数 | `robot_param\single_motor.yaml` |

使用 `--config` 可指定其他 YAML，`--leader` 指定主臂配置。未传 `--com` 的单臂硬件例程按通信板 USB 接口 `MI_` 编号排序，生成临时串口配置并覆盖本次 YAML 串口列表，不修改原文件。COM 数字大小不代表 CAN 通道顺序。

需要指定通道时使用 `--com COM7`；多端口如 `--com COM7,COM8`，顺序对应 CAN 配置的 `serial_id`。

退出程序并备份后修改实际加载的配置或 URDF，保存后重新启动即可，无需发布 C#。默认从臂模型为 `Panthera-HT_description\urdf\Panthera-HT_description_V1.1.0_follower.urdf`。URDF 的 `<inertial>` 中，`mass` 单位 kg，质心 `origin xyz` 单位 m。重新安装或更新运行文件可能覆盖自定义模型，建议另存并通过 `--config` 加载。

## 二次开发

在 `C:\PantheraHT\csharp\panthera_c#` 中修改 `.cs` 后重新发布，无需重新安装。需要 .NET 10 SDK，先退出正在运行的例程，避免 EXE 或 DLL 被占用。

```powershell
cd 'C:\PantheraHT\csharp\panthera_c#'
dotnet publish .\Panthera.Examples\Panthera.Examples.csproj -c Release -r win-x64 --self-contained false -o ..\dist\csharp\Panthera-CSharp-Windows-x64
.\run.cmd doctor
```

此命令更新 C# 程序并复用现有原生 DLL。修改 `.ps1`、`.cmd` 保存后下次运行直接生效。

修改 C++ 实现或 C ABI 时，需先在 C++ 安装目录编译，再更新 C# 运行目录中对应的原生 DLL；仅执行 `dotnet publish` 不会编译 C++。原生接口变更应同步检查 C# 声明与 ABI 是否一致。

## 常见问题

| 现象 | 检查方法 |
| --- | --- |
| 找不到 `run.cmd` | 进入 `C:\PantheraHT\csharp\panthera_c#`，不要停留在上一级目录 |
| 缺少 `scripts\run-sdk.ps1` | 确认安装完整，重新运行提供的 C# 安装器 |
| 提示需要 `--execute` | 确认运动目标和参数后，在命令末尾加 `--execute` |
| 自动检测失败 | 检查通信板连接与原生 DLL，必要时用 `--com` 指定实测端口 |
| `Move did not reach target` | 查看关节误差，检查姿态、负载、力矩和电机状态 |
| 缺少 DLL 或 ABI 错误 | 确认已安装 C++ 并使用匹配的原生运行时，保留完整发布目录 |
| C# 修改没有生效 | 确认编辑的是安装目录源码，并已发布到 `dist` 运行目录 |
| 配置修改没有生效 | 查看实际加载的 YAML、`--config` 及自动串口覆盖 |
