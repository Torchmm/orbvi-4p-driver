# ORBVI 四目相机与 IMU USB 工程

本工程在 X5 板端采集四目图像和 IMU，经 USB Bulk 传给机载电脑或 Windows 上位机；机载端由 ROS2 节点发布，上位机提供参数控制、预览与录制。当前使用硬件 ISP 输出完整 NV12 彩色图像，默认相机触发频率为 **10 Hz**。满尺寸使用 USB3；USB2 先用 640×544、5 Hz 联调。

外部 PPS＋串口 RMC 时间可通过板端 ntpd 校准系统时钟。机载端默认 `device_or_host_mapped`：外部授时有效时直接使用板端同步采集时间；否则使用相机与 IMU 共用的板端采集时间到机载系统时间映射。同一时钟代次内共用固定偏移，保留采样间隔，不逐条使用接收时刻代替采样时刻。工程不提供 SLAM、位姿估计、相机内外参或 CameraInfo，当前也未接入 PTP。

USB 控制接口支持参数读取、暂存修改、板端持久化保存和 PPS/RMC/ntpd 状态查询，由 Windows 原生上位机直接复用。保存后的配置在下一次启动采集时加载；空闲与采集中都能查询状态，连接本身不会启动采集。Windows 图形界面已在 [app/](app/README.md) 提供，使用 Win32 / WinUSB / 系统媒体组件，无需 Qt。参数范围、响应布局及调用入口见 [USB 控制协议](docs/X5US_V2_PROTOCOL.md#7-控制请求-x5uc)。

## 当前数据链路

```text
四目相机 → VIN / ISP → 板端旋转 / 按需缩放 → 四目组 ─┐
IIO IMU → 加速度与角速度样本 ─────────────────────┤
板端采集时间映射 → 外部授时时间或本地系统时间 ────┤
                                                  ↓
                         X5US / USB Bulk → 机载电脑 ROS2 或 Windows 上位机
```

NV12 默认配置只发布以下业务话题：

| 话题 | 消息 | QoS | 内容 |
| --- | --- | --- | --- |
| `/orbvi/image_group` | `orbvi_usb_msgs/ImageGroup` | best_effort，深度 2 | 四路完整 NV12、图像 Header、尺寸、步长、时间与会话元数据 |
| `/orbvi/imu0` | `sensor_msgs/Imu` | reliable，默认深度 5 | 加速度、角速度与采集时间；不提供姿态估计 |
| `/orbvi/diagnostics` | `diagnostic_msgs/DiagnosticArray` | reliable | USB、队列、丢弃、采集与授时状态，默认 1 Hz |

板端支持 1280×1088 至 640×544 的九档等比例分辨率，默认1280×1088、10 Hz；通过 USB 设置、保存后在下一次 START 生效。旋转在板端完成，机载电脑直接发布，不再旋转。完整档位见 [NV12分辨率说明](docs/nv12-transport.md#九档分辨率)。

图像组包含 Y 和 UV，机载电脑可直接读取四张灰度图，或按需转换四张 RGB/BGR 图。直接使用 Y 视图不复制像素；RGB 转换耗时需要在目标机实测。默认不创建独立图像话题，手动开启预览的方法见 [NV12 与消息说明](docs/nv12-transport.md)。

## 构建与运行

两端的详细安装步骤分开维护，请先根据执行设备选择：

| 操作 | 详细步骤 |
| --- | --- |
| 在 Linux 构建机编译板端，再用 ADB 部署到 X5 | [板端编译、打包、部署与回滚](docs/OPERATIONS.md) |
| Windows USB 上位机编译、驱动、预览与录制 | [上位机说明](app/README.md) |
| Jetson / Humble 首次编译与部署故障恢复 | [机载端简明部署入口](host/README.md) |
| 在机载电脑安装依赖、编译 ROS2 并部署运行 | [机载电脑编译、USB 权限、固定目录安装与自启动](docs/QUICKSTART_ZH.md) |
| 节点运行后确认话题和四目数据 | [ROS2 话题检查](docs/ROS2_TOPIC_CHECK.md) |

板端不需要安装 ROS2；机载电脑不需要 X5 BSP。建议先手动联调成功，再配置两端开机启动。以下命令仅为已有环境的简要入口。

目标环境为 Ubuntu 24.04、ROS2 Jazzy、OpenCV 和 libusb。先按 [电脑一次性 DDS 配置](host/README.md#fast-dds-大图像传输配置)安装 `/etc/fastdds/fastdds.xml` 并设置运行用户的 `.bashrc`。在新开的终端加载 ROS2 后，于仓库根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
bash ./host/build_ros.sh --test
source host/ros2_ws/install/setup.bash
bash ./scripts/usb_device_acl.sh grant 3652:1056
ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py
```

配置一次后，该用户的新 Bash 终端统一继承。节点启动时仅提示发布和接收端设置 Fast DDS 64 MiB，不主动读取 XML 或更改环境；Fast DDS 根据电脑的进程环境加载配置。

板端应已安装配套服务、选择 `nv12-bulk` 模式并具备有效 ISP tuning。仅启动主机 YAML 不会设置板端分辨率或帧率；USB2 还需放开默认的 SuperSpeed 检查，具体见 [机载端部署入口](host/README.md)。Ubuntu 22.04 / Humble 也先按该入口选择实际 ROS 环境，不要直接使用上面的 Jazzy 路径。

板端只编译、不部署：

```bash
BUILD_DIR="$PWD/.build-all/board" bash ./board/build-board.sh
```

板端可统一自启动授时和 USB 常驻服务；开机保持 idle，仅在收到机载电脑 START 后采集和发送。启用命令见 [统一自启动步骤](docs/OPERATIONS.md)。

板端依赖位于 `board/vendor/x5/`；主机运行不需要 X5 BSP。更多构建入口见 [工程结构](docs/PROJECT_LAYOUT.md)，部署与恢复见 [运维手册](docs/OPERATIONS.md)。

## 工程目录

| 目录 | 用途 |
| --- | --- |
| `app/` | Windows 原生 USB 上位机、参数设置、四目预览/MP4/截图、IMU 与授时状态 |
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
| [ROS2 话题检查](docs/ROS2_TOPIC_CHECK.md) | 类型/QoS、频率、四目 NV12 结构、IMU、时间戳、诊断与预览 |
| [板端编译与部署](docs/OPERATIONS.md) | 交叉工具链/BSP、编译打包、ADB 安装、NV12/10Hz、授时、恢复与验收 |
| [工程结构](docs/PROJECT_LAYOUT.md) | 源码归属、构建入口、脚本用途 |
| [NV12 与 ROS2 消息](docs/nv12-transport.md) | 图像组、Y/RGB 使用、话题、QoS、诊断 |
| [外部授时](docs/EXTERNAL_TIME.md) | PPS/RMC、ntpd、公共采集时钟映射与同步时间选择 |
| [时间元数据](docs/TIME_METADATA_PROTOCOL.md) | 状态、来源、有效位与 USB 扩展布局 |
| [X5US 协议](docs/X5US_V2_PROTOCOL.md) | 帧边界、SESSION、图像/IMU 与控制协议 |
| [RAW10 兼容工具](docs/RAW10_TOOLCHAIN.md) | 离线校验、无损转换与旋转 |
| [硬件维护注意事项](docs/HARDWARE_NOTES.md) | 时间戳含义、GPIO 归属及 SIF PPS 内核问题 |

## 验证边界

本次已完成 Windows USB2、640×544/5 Hz 的四目预览、四路 MP4、同组 PNG 和 30 秒 IMU 连续性实测，共用协议/参数管理的 11 项测试通过。用户已确认 Jetson / Ubuntu 22.04 / Humble 上编译并启动 ROS2 节点；USB3、960×816 档节点接收/发布约 10 Hz，而默认 Fast DDS 下原始订阅仅约 5.35 Hz。发布和订阅双方采用 64 MiB SHM 配置后，约 30 秒实测恢复至 10.03 Hz，首末序号覆盖差额仍为 1 组。尚需延长接收、重新录制、检查画面/时间戳，并单独验收真实授时精度和更高带宽档位；不能将此短测结果当作零丢组证明。

ROS 消息已移除 CameraInfo，`ImageFrame` 保留自己的 Header。升级时需一起重新编译消息包、接收节点和下游订阅程序。外部授时状态扩展也要求板端与主机版本匹配。
