# 工程结构与构建边界

工程保持在一个仓库内，源码按板端、机载端、Windows 上位机与共享协议划分：

```text
orbvi_usb/
├── app/                    无 Qt 的 Windows 原生 USB 上位机与本地测试
├── board/
│   ├── src/、include/       相机/ISP/IMU、触发、组帧、发送与时间映射
│   ├── vendor/x5/           X5 BSP 头文件、链接库与许可证
│   ├── service/             常驻服务、自启动和恢复脚本
│   ├── bridge/              USB FunctionFS 数据桥
│   ├── time_sync/           ntpd 控制器及只读观察工具构建入口
│   ├── tests/               板端逻辑与 BSP 模拟测试
│   └── build-board.sh       AArch64 构建
├── host/
│   ├── src/、include/       PC USB 接收、记录、分析与 V4L2 兼容工具
│   ├── ros2_ws/src/         ROS2 消息、接收节点和可选图像/时间工具
│   ├── tests/native/        Windows 本地测试入口
│   └── tools/time_sync/    可选时间观察与兼容工具
├── protocol/               唯一的公共协议、图像布局和时间模型实现
├── scripts/                联合构建、板端管理和兼容验收入口
├── docs/                   当前说明
└── artifacts/              外部回放样本说明
```

两端依赖 `protocol/`；板端生产构建不读取 `host/`，主机独立构建不查找 X5 BSP。Windows `app/` 直接复用共享协议，演示模式编译三个可移植的板端编码/参数源文件，不链接 X5 BSP；使用 WinUSB 和 Windows 系统媒体组件，详见 [上位机说明](../app/README.md)。根 CMake 的联合测试可编译板端编码器/BSP 模拟器，这不是主机运行时依赖。

## 构建入口

| 入口 | 用途 | 环境 |
| --- | --- | --- |
| `powershell -File app/build.ps1 -Smoke -Package` | Windows 上位机编译、测试、演示验收和打包 | VS2022 C++、Windows SDK、CMake |
| `./board/build-board.sh` | Producer、常驻服务与板端诊断程序 | AArch64 交叉编译器、X5 BSP |
| `./host/build.sh` | 主机工具与测试 | Linux C++17、CMake、libusb |
| `./host/build_ros.sh --test` | ROS2 工作区与测试 | ROS2 Jazzy、colcon、OpenCV、libusb |
| `cmake -S protocol -B .build-protocol` | 公共库与协议测试 | C++17、CMake、线程库 |
| `./scripts/build_all.sh` | 联合构建/测试 | 自动检测可用的板端和 ROS2 环境 |

ROS2 构建无需先编译 PC 工具；公共库由各包 CMake 引入。`protocol/` 也可安装后经 `find_package(orbvi_protocol CONFIG REQUIRED)` 使用，见 [公共库说明](../protocol/README.md)。

## ROS2 包

| 包 | 当前职责 |
| --- | --- |
| `orbvi_usb_msgs` | ImageFrame、ImageGroup 与兼容 FourCameraGroup 消息 |
| `orbvi_usb_ros` | USB/兼容 UVC 接收、完整组发布、IMU、诊断及时间选择 |
| `orbvi_image_proc` | 默认 NV12 启动器、Y 平面视图、可选灰度/彩色预览 |
| `orbvi_time_sync_msgs`、`orbvi_time_sync` | 保留的时间观察/重新发布兼容功能，默认生产链路不需要启动 |

当前不包含相机内外参加载或 CameraInfo。板端 ISP tuning 仍属于图像生成所需的硬件配置。

## 根目录脚本

| 文件 | 用途 |
| --- | --- |
| `build_all.sh` | 联合构建和测试，可要求或跳过板端、ROS2 |
| `prepare_board_release.sh` | 生成新的板端发布包及 SHA256SUMS |
| `board_service_ctl.sh` | 经 ADB 部署、查看和管理常驻服务 |
| `board_producer_ctl.sh` | 经 ADB 管理有界采集与 Producer 日志 |
| `run_ros_usb.sh` | RAW8/RAW10 兼容接收入口；NV12 使用专用 launch |
| `run_offline_replay.sh` | 已保存 X5US 文件的兼容回放 |
| `usb_device_acl.sh` | 当前 USB 节点的访问权限 |
| `monitor_usb.sh` | 只读 USB 速率、拓扑和日志状态 |
| `validate_usb_transport.sh` | 纯 Bulk 吞吐验收 |
| `validate_ros_usb.sh` | RAW8/RAW10 兼容模式话题检查 |
| `validate_ros_usb_soak.sh` | 上述兼容模式的长时间验收包装器 |
| `check_ros_usb_soak.py` | 检查兼容验收产物 |
| `validate_ros_replay.sh` | 兼容模式 ROS2 回放检查 |
| `ros_topic_probe.py` | 兼容模式单路图像、IMU 和诊断探针 |

兼容验收脚本仍订阅独立 image_raw，不能直接用来验收默认只发布 ImageGroup 的 NV12 模式。默认帧率假设为 10 Hz；长测包装器的 `--expected-camera-hz` 只改变验收预期，不控制相机触发。

`scripts/tests/` 保留脚本测试；`host/tests/native/` 为本地确定性检查。测试生成目录不属于产品源文件。

## 输出与版本升级

`host/build_ros.sh` 使用 `host/ros2_ws/install`，联合构建使用 `.build-all/ros/install`。旧 CMake/colcon 缓存可能包含已迁移路径，应使用新的构建目录或重新配置后再 source 对应安装前缀。

CameraInfo 删除和 ImageFrame Header 增加改变了 ROS 消息结构；板端外部时间来源及板端时钟状态扩展也需要匹配的接收端。升级关系见 [时间元数据](TIME_METADATA_PROTOCOL.md)。
