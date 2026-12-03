# ORBVI 四目相机与 IMU USB 工程

本工程在 X5 板端采集四目图像和 IMU，经一根 USB 3.0 数据线传给机载电脑，由 ROS2 节点发布。当前使用硬件 ISP 输出完整 NV12 彩色图像，默认相机触发频率为 **10 Hz**。

外部 PPS＋串口 RMC 时间可通过板端 ntpd 校准系统时钟；未接入或失锁时，继续使用板端时钟对应的采集时间发布。工程不提供 SLAM、位姿估计、相机内外参或 CameraInfo，当前也未接入 PTP。

## 当前数据链路

```text
四目相机 → VIN / 硬件 ISP → 四路 NV12 → 完整四目组 ─┐
IIO IMU → 加速度与角速度样本 ─────────────────────┤
板端采集时间映射 → 外部授时时间或本地系统时间 ────┤
                                                  ↓
                         X5US / USB Bulk → 机载电脑 ROS2
```

NV12 默认配置只发布以下业务话题：

| 话题 | 消息 | QoS | 内容 |
| --- | --- | --- | --- |
| `/orbvi/image_group` | `orbvi_usb_msgs/ImageGroup` | best_effort，深度 2 | 四路完整 NV12、图像 Header、尺寸、步长、时间与会话元数据 |
| `/orbvi/imu0` | `sensor_msgs/Imu` | reliable，默认深度 5 | 加速度、角速度与采集时间；不提供姿态估计 |
| `/orbvi/diagnostics` | `diagnostic_msgs/DiagnosticArray` | reliable | USB、队列、丢弃、采集与授时状态，默认 1 Hz |

图像组包含 Y 和 UV，机载电脑可直接读取四张灰度图，或按需转换四张 RGB/BGR 图。直接使用 Y 视图不复制像素；RGB 转换耗时需要在目标机实测。默认不创建独立图像话题，手动开启预览的方法见 [NV12 与消息说明](docs/nv12-transport.md)。

## 构建与运行

两端的详细安装步骤分开维护，请先根据执行设备选择：

| 操作 | 详细步骤 |
| --- | --- |
| 在 Linux 构建机编译板端，再用 ADB 部署到 X5 | [板端编译、打包、部署与回滚](docs/OPERATIONS.md) |
| 在机载电脑安装依赖、编译 ROS2 并部署运行 | [机载电脑编译、USB 权限、固定目录安装与自启动](docs/QUICKSTART_ZH.md) |

板端不需要安装 ROS2；机载电脑不需要 X5 BSP。建议先手动联调成功，再配置两端开机启动。以下命令仅为已有环境的简要入口。

目标环境为 Ubuntu 24.04、ROS2 Jazzy、OpenCV 和 libusb。ROS2 环境配置完成后，在仓库根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
./host/build_ros.sh --test
source host/ros2_ws/install/setup.bash
./scripts/usb_device_acl.sh grant 3652:1056
ros2 launch orbvi_image_proc orbvi_nv12.launch.py
```

前提是板端已安装配套服务、选择 `nv12-bulk` 模式并具备有效 ISP tuning。仅启动主机 YAML 不会切换板端采集模式。首次使用请阅读 [快速开始](docs/QUICKSTART_ZH.md)。

板端只编译、不部署：

```bash
BUILD_DIR="$PWD/.build-all/board" ./board/build-board.sh
```

板端可统一自启动授时和 USB 常驻服务；开机保持 idle，仅在收到机载电脑 START 后采集和发送。启用命令见 [统一自启动步骤](docs/OPERATIONS.md)。

板端依赖位于 `board/vendor/x5/`；主机运行不需要 X5 BSP。更多构建入口见 [工程结构](docs/PROJECT_LAYOUT.md)，部署与恢复见 [运维手册](docs/OPERATIONS.md)。

## 工程目录

| 目录 | 用途 |
| --- | --- |
| `board/` | 相机/ISP/IMU 采集、触发、组帧、USB 发送、常驻服务和 X5 BSP |
| `host/` | 机载电脑接收工具、ROS2 工作区与测试 |
| `protocol/` | 两端共享的协议、图像布局和时间模型 |
| `scripts/` | 联合构建、服务管理、USB 权限及兼容链路验收 |
| `docs/` | 当前方案说明与维护指南 |
| `artifacts/` | 外部回放样本的获取说明；大型采集文件不随源码提供 |

板端与主机都依赖 `protocol/`。RAW8 UVC、RAW10 Bulk、旧聚合消息和可选时间转发包仍保留作兼容功能，不是当前 NV12 默认启动链路。

## 文档导航

| 文档 | 内容 |
| --- | --- |
| [机载电脑编译与部署](docs/QUICKSTART_ZH.md) | Ubuntu/ROS 安装、编译测试、USB 权限、运行、/opt 部署、systemd 与回退 |
| [板端编译与部署](docs/OPERATIONS.md) | 交叉工具链/BSP、编译打包、ADB 安装、NV12/10Hz、授时、恢复与验收 |
| [工程结构](docs/PROJECT_LAYOUT.md) | 源码归属、构建入口、脚本用途 |
| [NV12 与 ROS2 消息](docs/nv12-transport.md) | 图像组、Y/RGB 使用、话题、QoS、诊断 |
| [外部授时](docs/EXTERNAL_TIME.md) | PPS/RMC、ntpd、板端时钟回退与恢复 |
| [时间元数据](docs/TIME_METADATA_PROTOCOL.md) | 状态、来源、有效位与 USB 扩展布局 |
| [X5US 协议](docs/X5US_V2_PROTOCOL.md) | 帧边界、SESSION、图像/IMU 与控制协议 |
| [RAW10 兼容工具](docs/RAW10_TOOLCHAIN.md) | 离线校验、无损转换与旋转 |
| [硬件维护注意事项](docs/HARDWARE_NOTES.md) | 时间戳含义、GPIO 归属及 SIF PPS 内核问题 |

## 验证边界

源码包含协议、NV12、队列、时间切换和服务模拟测试。当前 NV12、10 Hz、图像 best_effort / IMU reliable 组合的完整 Linux/ROS2 构建、目标机 RGB 转换耗时、真实授时精度、持续 USB/DDS 吞吐与重连仍需实机验收，不能用旧 RAW8/RAW10 的验收数字替代。

ROS 消息已移除 CameraInfo，`ImageFrame` 保留自己的 Header。升级时需一起重新编译消息包、接收节点和下游订阅程序。外部授时状态扩展也要求板端与主机版本匹配。
