# 底层电机 C++ SDK · Windows

一般用户使用 [上级 README](../README.md) 的 `motor_01_motor_get_status` 等 10 个发布例程即可。这里的 `example` 是另外 7 个底层开发工具，不属于 41 个发布入口。

先完成 C++ EXE 安装。在 PowerShell 中进入安装根目录并使用实际 Conda 环境：

```powershell
cd C:\PantheraHT\cpp
$SdkRoot = (Get-Location).Path
conda activate panthera
$EnvPath = $env:CONDA_PREFIX
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build-migrated-examples.ps1 -MotorExamples -Fresh -EnvironmentPath $EnvPath
$env:PATH = "$SdkRoot\build\motor-examples;$EnvPath\Library\bin;$env:PATH"
# 这些旧工具的相对 YAML 路径从该目录解析
Set-Location "$SdkRoot\panthera_cpp\motor_cpp\example"
& "$SdkRoot\build\motor-examples\motor_feedack.exe" --com COM5 --check-com
# 核对 ../robot_param/robot_config.yaml 及其 motor_1.yaml 后，才连接设备：
& "$SdkRoot\build\motor-examples\motor_feedack.exe" --com COM5
```

| 工具名 | 功能 |
| --- | --- |
| motor_feedack | 读取电机状态 |
| motor_run | 电机运行示例，发送控制命令 |
| motor_move_zero | 移动到零位 |
| motor_set_zero | 将当前位置标定为零点 |
| canboard_update | 进入通信板 bootloader；仅用于固件维护，不是普通读状态 |
| motor_msg_subscriber | 订阅 LCM，不打开串口，不需要 --com |
| parse_demo | 解析固定示例 YAML，不连接硬件 |

替换上面 EXE 名即可运行对应工具。parse_demo 使用 `../robot_param/1dof_STM32H730_model_test_Orin_params.yaml`，其他串口工具使用 robot_config.yaml。检查这些配置的型号、ID 和通道数量后再操作。

更多历史 API 资料见 [REFERENCE.md](REFERENCE.md)；其中 Linux 安装步骤不适用于本流程。
