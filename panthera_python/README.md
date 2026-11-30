# Panthera-HT Python SDK · Windows

面向 Windows 10/11 x64 的 Python 3.10 SDK，提供机械臂控制、运动学、动力学和轨迹例程。

## 项目结构

下列路径相对于安装后的 `C:\PantheraHT\python\panthera_python`：

| 路径 | 用途 |
| --- | --- |
| `scripts\` | 机械臂例程，修改动作时编辑对应的 `.py` |
| `scripts\Panthera_lib\` | 高层 SDK；`Panthera.py` 实现机器人控制、模型加载和串口适配 |
| `scripts\motor_example\` | 单电机例程 |
| `scripts\tests\` | 软件逻辑测试 |
| `robot_param\` | 主从臂配置；`motor_param\` 保存电机 ID、CAN 和串口参数 |
| `Panthera-HT_description_V1.1.0\` | URDF 和模型资源 |
| `motor_whl\` | 安装使用的 Python wheel 文件 |
| `hightorque_robot\`、`src\` | 底层扩展入口与 C++ 绑定源码 |
| `run.cmd` | 运行入口，调用安装根目录的 `scripts\run-sdk.ps1` |
| `setup.cmd`、`setup.ps1` | 环境检查与绑定；`.environment-path` 记录实际环境路径 |
| `CMakeLists.txt`、`setup.py`、`pyproject.toml`、`requirements.txt` | 底层扩展构建、Python 包与依赖配置 |
| `images\` | 文档图片 |

日常开发主要修改 `scripts` 和 `robot_param`。安装目录与下载的项目目录相互独立，修改项目目录不会自动改变已安装的 SDK。

## 安装

运行 `packages\Panthera-Python-Setup.exe`，按向导完成安装。首次安装需要联网下载缺少的依赖，部分步骤需要管理员权限。

安装器准备 Conda、`panthera` 环境和 Python 依赖，默认开发目录为 `C:\PantheraHT\python\panthera_python`。运行 Python 例程不需要 Visual Studio 或 .NET。

## 首次运行

先连接电源、CAN 和 USB 通信板，并核对 YAML 中的电机 ID、数量、CAN 通道和夹爪配置。在 PowerShell 中执行：

```powershell
cd C:\PantheraHT\python\panthera_python
.\run.cmd doctor
.\run.cmd 0_robot_get_state
```

`doctor` 检查环境；状态例程能读取实机关节信息才说明通信正常。按 `Ctrl+C` 退出，同一串口不能被多个程序占用。桌面入口若打开 CMD，查看目录使用 `dir`。

**Python 控制例程无需 `--execute`，启动后可能立即运动。** 执行运动前请检查例程目标和参数，并确认周围空间安全。`0_robot_set_zero` 是当前位置零点标定，不是回零运动。

## 常用例程

以下命令在安装后的 SDK 目录执行：

```powershell
.\run.cmd --list
.\run.cmd 1_Joint_PosVel_control
.\run.cmd 1_moveJ_control
.\run.cmd 2_gravity_compensation_control
.\run.cmd 5_trajectory_gui
.\run.cmd motor_example\01_motor_get_status
```

- 录制与回放：使用 `5_record_trajectory`、`5_replay_trajectory`；回放前修改脚本中的 `TRAJECTORY_FILE`，对应文件位于 `scripts\trajectory`。
- GUI：依赖 PyQt5；其他界面、绘图例程可能需要 matplotlib。
- 主从遥操：使用 `5_teleop_control`，先确认主从配置与端口互不冲突。
- GELLO、Quest VR 等功能需要相应设备和额外依赖，请按对应脚本说明准备。

以 `.\run.cmd --list` 显示的支持信息为准；当前统一入口不支持游戏手柄例程。

## 配置与模型

默认机械臂配置为 `robot_param\Follower.yaml`，其 `robot.param_file` 指向电机参数，`urdf.file_path` 指向 URDF。例程显式传入配置或设置 `PANTHERA_CONFIG` 时，以实际加载路径为准。

| 修改内容 | 文件或位置 |
| --- | --- |
| 电机 ID、数量、CAN、串口 | YAML 引用的 `robot_param\motor_param\` 文件 |
| 夹爪是否安装、关节限位 | `robot_param\Follower.yaml` |
| 质量、质心和惯量 | YAML 引用的 URDF，默认在 `Panthera-HT_description_V1.1.0\urdf\` |
| 目标姿态和运动步骤 | `scripts\` 下的对应例程 |

Windows 自动检测成功时，按 USB 接口编号排序并适配本次串口配置；检测失败或端口数量不足时沿用 YAML。查看启动输出中的“自适应串口”信息确认所选端口。COM 数字大小不代表 CAN 通道顺序；Python 例程没有统一的 `--com` 参数。

退出程序并备份后修改配置或 URDF，保存后重新启动即可。URDF 的 `<inertial>` 中，`mass` 单位 kg，质心 `origin xyz` 单位 m。重新安装可能覆盖自定义文件，建议另存。

## 二次开发

在 `C:\PantheraHT\python\panthera_python` 中修改实际运行的 `.py` 文件，保存后重新运行，无需编译或重新安装。

`run.cmd` 从本 SDK 的 `scripts` 加载高层代码。自行从其他目录导入时，可能使用 Conda 环境中已安装的包，需确认模块的实际路径。修改 `motor_whl` 中的文件不会自动更新已安装环境；底层扩展或 C++ 绑定变更需要重新编译并安装相应扩展。

需要补充可选依赖时，在 PowerShell 中激活安装所用环境后执行：

```powershell
conda activate panthera
python -m pip install PyQt5 matplotlib pynput feetech-servo-sdk websockets
```

Pinocchio 使用安装器准备的 Conda 版本，不要在同一环境中另装同名 pip 包。

## 常见问题

| 现象 | 检查方法 |
| --- | --- |
| 找不到 `run.cmd` | 进入 `C:\PantheraHT\python\panthera_python` |
| 环境指针缺失或环境移动 | 用 `conda env list` 确认路径，再执行 `.\setup.cmd -EnvironmentPath <实际环境路径>` |
| `No module named Panthera_lib` | 优先使用 `run.cmd`；直接运行脚本时确认导入路径和 Python 环境 |
| `DLL load failed` | 检查 Python 3.10 x64、Conda 环境及底层 wheel 是否完整 |
| 连接失败或等待电机 | 检查电源、USB、CAN、电机 ID/数量、夹爪及端口占用 |
| 修改配置没有生效 | 查看启动日志的配置路径，检查 `config_path`、`PANTHERA_CONFIG` 和自动串口覆盖 |
