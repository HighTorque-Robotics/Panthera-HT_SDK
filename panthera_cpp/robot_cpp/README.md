# 机械臂 C++ 源码

Windows 安装、编译与启动按 [上级 README](../README.md) 操作。当前入口构建全部 41 个发布例程，不需要先单独构建 motor_cpp。

- `src/panthera/Panthera.cpp`：机械臂实现。
- `example/`：机械臂例程；`example/motor_example/`：对应 Python 的单电机例程。
- `robot_param/`：`run.cmd` 默认机械臂配置；直接启动发布 EXE 时使用发布目录自己的配置。
- `Panthera-HT_description/`：当前 V1.1.0 模型。

历史 API/算法资料保存在 [REFERENCE.md](REFERENCE.md)，其中旧 Linux 构建命令不适用于本 Windows 使用流程。
