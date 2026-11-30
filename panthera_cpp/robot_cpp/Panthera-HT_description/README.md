# Panthera-HT 机器人模型 V1.1.0

本目录提供六自由度机械臂的 URDF、连杆质量与惯量参数、外观及碰撞网格，供 SDK 的运动学和动力学计算使用。

## 文件结构

| 路径 | 内容 |
| --- | --- |
| `urdf/` | Follower、Leader URDF，CSV 参数与配置说明 |
| `meshes/visual/` | GLB 外观网格 |
| `meshes/stl/` | STL 碰撞网格 |
| `image/` | 模型配置说明图片 |
| `config/`、`launch/`、`package.xml`、`CMakeLists.txt` | 保留的 ROS 模型描述与启动文件；不是 Windows SDK 的运行入口 |

本 Windows SDK 不包含 MuJoCo 运行脚本或 RoboTwin 数据采集流程。接入其他仿真平台时，需自行配置模型加载、网格路径及控制接口。

## 使用和修改

- [Follower URDF](urdf/Panthera-HT_description_V1.1.0_follower.urdf)
- [Leader URDF](urdf/Panthera-HT_description_V1.1.0_leader.urdf)
- [URDF 配置说明](urdf/README.md)

SDK 实际使用的模型由所加载 YAML 中的 `urdf.file_path` 指定。修改重力补偿参数前，确认编辑的是实际加载的 URDF，并先停止控制程序、备份文件。`<inertial>` 中的质量单位为 kg，质心位置单位为 m。

CSV 文件用于参数参考；SDK 运行时读取 URDF，修改 CSV 不会自动更新模型。保留目录结构，使 URDF 引用的网格路径可以解析。启用相机连杆只增加模型坐标关系，不会启动图像采集。
