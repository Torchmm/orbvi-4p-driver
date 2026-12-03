# 机载电脑接收工程

本目录负责USB接收工具、ROS2节点和测试，依赖同仓库 `../protocol/` 公共库。主机独立构建不编译板端源码，也不需要X5 BSP。

## 当前ROS2入口

准备ROS2 Jazzy、OpenCV和libusb后，在仓库根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
./host/build_ros.sh --test
source host/ros2_ws/install/setup.bash
ros2 launch orbvi_image_proc orbvi_nv12.launch.py
```

NV12默认只发布四目 `/orbvi/image_group`（best_effort）、`/orbvi/imu0`（reliable）和 `/orbvi/diagnostics`。不提供CameraInfo、相机内外参；默认没有独立图像话题。相机默认10Hz触发在板端控制，主机启动不会自动切换板端模式。

图像组使用见 [NV12说明](../docs/nv12-transport.md)。Ubuntu/ROS 安装、编译测试、USB 权限、固定目录部署和 systemd 自启动见 [机载电脑编译与部署详解](../docs/QUICKSTART_ZH.md)。

## 主机CLI工具

```bash
./host/build.sh
# 或指定独立构建目录
cmake -S host -B .build-host -DCMAKE_BUILD_TYPE=Release
cmake --build .build-host --parallel 2
ctest --test-dir .build-host --output-on-failure
```

工具包含USB接收、原始流记录/分析、RAW10校验和纯Bulk测试。CLI接收器与ROS2节点不能同时占用同一个USB数据接口。RAW8 V4L2和旧时间重新发布工具仍保留为兼容功能。

`host/build.sh`和`host/build_ros.sh`互不要求预先构建另一端，公共头文件由共享目标传递。根CMake可启用板端编码器和BSP模拟的跨端测试；这不构成主机运行时对板端BSP的依赖。

## 输出与升级

ROS2独立入口使用 `host/ros2_ws/install`，联合入口使用 `.build-all/ros/install`。只source当前构建对应的前缀。消息结构和时间状态升级后，应重新编译消息包、接收端和下游订阅程序，避免混用旧缓存或旧安装。

目录、脚本和包职责见 [工程结构](../docs/PROJECT_LAYOUT.md)。
