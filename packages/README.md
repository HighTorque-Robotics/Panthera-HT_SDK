# Panthera-HT SDK 安装包

本目录提供 Python、C++、C# 三套独立安装器和卸载器。C# 安装器依赖 C++ 原生 SDK，**安装 C# 前必须先安装 C++**。

## 文件

| 文件 | 作用 |
| --- | --- |
| `Panthera-Python-Setup.exe` | 安装 Python SDK |
| `Panthera-Python-Uninstall.exe` | 卸载 Python SDK |
| `Panthera-Cpp-Setup.exe` | 安装 C++ SDK、构建工具和原生运行时 |
| `Panthera-Cpp-Uninstall.exe` | 卸载 C++ SDK |
| `Panthera-CSharp-Setup.exe` | 安装 C# SDK；必须先安装 C++ |
| `Panthera-CSharp-Uninstall.exe` | 卸载 C# SDK |
| `SHA256SUMS.txt` | 安装器 SHA-256 校验值 |

## 安装顺序

### 使用 Python

点击运行 `Panthera-Python-Setup.exe`。安装器会准备 Python 3.10、Conda 环境、Pinocchio 和 Windows wheel。

### 使用 C++

运行 `Panthera-Cpp-Setup.exe`。安装器会准备 VS Build Tools、MSVC、Windows SDK、Conda 环境并构建 C++ SDK。

### 使用 C#

必须按顺序运行：

1. `Panthera-Cpp-Setup.exe`
2. `Panthera-CSharp-Setup.exe`

C# SDK 通过 C++ 的原生运行时调用底层 DLL，不能单独安装使用。三套都需要时建议顺序为 Python → C++ → C#。

安装需要联网，部分步骤需要管理员权限。EXE 未签名时，Windows SmartScreen 可能提示“未知发布者”。

如果安装过程中终端窗口停住、输出不再往下滚动，可先将焦点切回该窗口并按一次 Enter，解除文本选择暂停或响应继续提示。若仍在下载或编译，请等待当前步骤完成。

## 依赖检测注意事项

安装器对依赖的检测方式并不统一，**有部分依赖会检测默认安装路径**：

| 依赖类别 | 检测或复用方式 | 注意事项 |
| --- | --- | --- |
| Conda（Miniconda、Miniforge、Anaconda 等） | 检查当前环境、PATH、注册表、用户目录、系统目录及各磁盘根目录下的常见目录 | 找不到时在线下载并安装 Miniconda；非默认位置通常也能识别，但不保证所有自定义目录都能识别 |
| Python 3.10 和 `panthera` 环境 | 通过已发现的 Conda 查询环境列表，并检查环境中的 `python.exe` | 复用已有同名环境，不按系统默认 Python 路径查找 |
| Conda 环境包（Pinocchio、NumPy、SciPy、PyYAML、CMake、Ninja、pkg-config、GLib、yaml-cpp、pefile、pip 等） | 在 `panthera` Conda 环境中安装或复用 | 不单独检测系统安装路径；必须以该 Conda 环境中的可用包为准 |
| Python wheel 和 Python 运行依赖（OSQP、PyQt5、matplotlib、pynput、feetech-servo-sdk、websockets 等） | 检查安装包内 wheel 文件，然后通过该环境的 `python -m pip` 安装并执行 `pip check` | 不检测系统 Python 或其他环境中的同名包 |
| Visual Studio Build Tools、MSVC、Windows SDK | 检查配置的 VS Build Tools 安装目录中的 DevShell 文件；默认目录为 `C:\PantheraBuildTools\` | 安装到其他目录时可能无法复用；建议使用默认目录，或让安装器重新安装 |
| .NET 10 SDK | 通过 PATH 中的 `dotnet` 或 `C:\Program Files\dotnet\dotnet.exe` 检测，并检查 SDK 版本 | 自定义安装目录未加入 PATH 时可能无法识别；C# 安装前必须先完成 C++ 安装 |
| C++/C# 原生 SDK、DLL、配置文件及快捷方式 | 由安装器直接复制、构建或写入 `C:\PantheraHT\`，不依赖系统默认安装路径检测 | C# 依赖 C++ 原生 SDK，不能跳过 C++ 安装 |

因此，已有依赖如果安装在自定义路径，建议先加入 PATH；Visual Studio Build Tools 和 .NET 尽量使用上表中的默认目录。安装器下载或安装依赖时需要联网，部分步骤需要管理员权限。

## 安装后目录和入口

默认安装目录为 `C:\PantheraHT\`，C++ 构建工具默认安装到 `C:\PantheraBuildTools\`。安装器会创建开始菜单入口和桌面快捷方式：

- `Panthera-HT Python`
- `Panthera-HT C++`
- `Panthera-HT C#`

单臂支持自动检测通信板端口；需要手动指定时，C++/C# 可用 `--com` 临时覆盖。COM 数字大小不代表 CAN 通道顺序。安装后二次开发在 C:\PantheraHT 下对应 SDK 的安装目录中修改代码并编译，具体步骤见根目录及各 SDK 的 README。

## 卸载

分别运行对应的 `*-Uninstall.exe`。共享环境的清理取决于安装记录和其他组件的使用情况，卸载时请查看提示。Miniconda、VS Build Tools 和 .NET SDK 默认保留；需要保留自定义环境和代码时请先备份。

## 校验安装包

PowerShell 中进入本目录后执行：

```powershell
Get-FileHash .\Panthera-*-Setup.exe -Algorithm SHA256
```

将输出与 `SHA256SUMS.txt` 对照。校验文件使用大写十六进制 SHA-256 值。
