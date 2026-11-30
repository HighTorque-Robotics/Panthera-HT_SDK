# Panthera-HT SDK · Windows

Panthera-HT Windows x64 SDK，提供 Python、C++、C# 接口和机械臂例程，支持 Windows 10/11。

## 安装

运行 `packages` 中所需的安装器，按向导完成安装，依赖和运行环境由安装器准备。

| SDK | 安装器 | 默认开发目录 |
| --- | --- | --- |
| Python | `Panthera-Python-Setup.exe` | `C:\PantheraHT\python\panthera_python` |
| C++ | `Panthera-Cpp-Setup.exe` | `C:\PantheraHT\cpp\panthera_cpp` |
| C# | `Panthera-CSharp-Setup.exe` | `C:\PantheraHT\csharp\panthera_c#` |

三个 SDK 默认安装在 `C:\PantheraHT\`。**C# 必须先安装 C++**；三套都安装时建议 Python → C++ → C#。

首次安装需联网，部分步骤需管理员权限。C++ 构建工具默认在 `C:\PantheraBuildTools`。安装器未签名，SmartScreen 可能提示“未知发布者”。详情见 [安装包说明](packages/README.md)。

## 运行

### 连接通信板

将通信板连接电脑，在 **设备管理器 → 端口（COM 和 LPT）** 中检查。配套七路 CAN 通信板连接正常时，会出现 **7 个 COM 端口**，如下图；其他串口设备会增加列表数量。

<p align="center">
  <img src="docs/images/communication-board-com-ports.png" alt="通信板的七个 COM 端口，示例为 COM3 至 COM9" />
</p>

**SDK 支持自动检测端口，一般无需手动指定。** 本机实测 CAN1 对应 COM7；此映射不固定，更换电脑或 USB 连接后需重新确认。自动检测失败或需选择通道时，C++/C# 可加 `--com COM7`。

反复拔插 USB 仍无法连接时，先断开 USB，给通信板断电后重新上电，再插入 USB 检查端口。

### 启动例程

完成接线，在 PowerShell 中运行：

```powershell
# Python
cd C:\PantheraHT\python\panthera_python
.\run.cmd doctor
# 检测机械臂连接状态
.\run.cmd 0_robot_get_state

# C++
cd C:\PantheraHT\cpp\panthera_cpp
.\run.cmd doctor
.\run.cmd 0_robot_get_state

# C#
cd 'C:\PantheraHT\csharp\panthera_c#'
.\run.cmd doctor
.\run.cmd 0_robot_get_state
```

`doctor` 仅检查环境或运行文件；能读取实机关节状态才说明通信正常。
更多例程可在对应安装目录中使用`.\run.cmd --list`查看，`Ctrl+C` 退出。若从桌面入口若打开 CMD，可使用 `dir` 查看目录。

⚠️注意：`motor_` 开头的例程（Python 中在 `motor_example` 目录）是**电机例程，不是机械臂例程**，通常无需使用。机械臂故障时可读取电机状态辅助诊断；控制、标定和固件维护例程需核对参数后使用。

### 串口与运动参数

- C++：YAML 设置了 `Serial_Ports` 时优先使用配置，否则自动检测。
- C#：单臂未传 `--com` 时自动检测，不修改原 YAML。
- Python：自动检测成功时适配端口，失败时沿用 YAML。

COM 数字大小不代表 CAN 通道顺序。双臂需分别配置不同端口，同一串口不能同时被多个程序占用。多端口参数顺序对应配置中的 `serial_id`。

C++/C# 运动、标定例程需加 `--execute`，例如：

```powershell
.\run.cmd 1_Joint_PosVel_control --execute
```

Python 运动例程可能启动后立即运动。运行前检查目标姿态、电机配置和周围空间。`0_robot_set_zero` 是当前位置零点标定，不是回零运动。

## 二次开发

**在安装目录内修改、编译和运行，无需重新安装。** 项目仓库和安装目录相互独立，修改仓库不会自动更新已安装的 SDK。编译前退出运行例程，避免 EXE/DLL 被占用。

### Python

修改安装目录内实际运行的 `.py` 文件，保存后重新运行，无需编译。

### C++

修改 `.cpp`、`.hpp` 后执行：

```powershell
cd C:\PantheraHT\cpp\panthera_cpp
conda activate panthera
$EnvPath = $env:CONDA_PREFIX
.\build.cmd -EnvironmentPath $EnvPath
.\run.cmd doctor
```

用 `conda env list` 可查实际环境路径。需要重新生成 CMake 配置时加 `-Fresh`。运行文件输出到 `C:\PantheraHT\cpp\dist\cpp\Panthera-Cpp-Windows-x64`。

### C#

修改 `.cs` 后执行（需要 .NET 10 SDK）：

```powershell
cd 'C:\PantheraHT\csharp\panthera_c#'
dotnet publish .\Panthera.Examples\Panthera.Examples.csproj -c Release -r win-x64 --self-contained false -o ..\dist\csharp\Panthera-CSharp-Windows-x64
.\run.cmd doctor
```

此命令复用现有原生 DLL。修改 C++ 或 C ABI 后，还需重新编译并更新 C# 运行目录的原生 DLL。

### 配置与模型

退出程序并备份后，修改实际加载的 YAML、URDF、`.ps1` 或 `.cmd`，保存后重新运行即可。

- C++ `run.cmd` 默认配置：`C:\PantheraHT\cpp\panthera_cpp\robot_cpp\robot_param\Follower.yaml`；直接启动 EXE 则使用发布目录配置。
- C# 默认配置：`C:\PantheraHT\csharp\dist\csharp\Panthera-CSharp-Windows-x64\robot_param\Follower.yaml`。
- URDF 路径由 YAML 指定。质量单位 kg，质心位置单位 m。

各 SDK 的项目结构、配置路径和排错方法见下方说明。

## 各 SDK 说明

- [Python](panthera_python/README.md)
- [C++](panthera_cpp/README.md)
- [C#](panthera_c%23/README.md)

## 许可证

MIT License
