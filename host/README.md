# 机载电脑部署入口

当前源码已具备 USB→ROS2 部署入口，需在机载电脑上重新编译。共用协议/参数测试和 Windows USB2 实机已通过；**机载 Linux/ROS2 完整构建及话题发布尚未实机验收**。不能把 Windows 验收结果当成 ROS2 已验证，也不能直接复制 Windows EXE 到 Jetson 运行。

机载端只需完整仓库的 `host/` 和 `protocol/`，不需要 X5 BSP，也不编译板端程序。首次建议直接同步本次更新的完整源码，不带其他机器的 build/install/log；只执行 `git pull` 不会取得尚未推送的本地改动。

首次安装建议直接克隆 Git 仓库：`git clone https://github.com/Torchmm/orbvi-4p-driver.git "$HOME/orbvi-4p-driver"`。已有同名目录时先检查是否为 Git 仓库，ZIP 解压/未带 `.git` 的复制目录不能执行 `git pull`，按下面的非 Git 目录恢复步骤处理。

## 编译

命令在机载电脑的 Ubuntu Bash 终端执行。按实际系统安装对应 ROS2：[Ubuntu 22.04 / Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)、[Ubuntu 24.04 / Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)。以下两种组合均需在目标机完成编译测试。

```bash
cd "$HOME/orbvi-4p-driver"
repo_dir="$PWD"
cat /etc/os-release
ls /opt/ros
```

下面以已安装 Humble 为例；使用 Jazzy 时将 `ros_distro=humble` 改为 `ros_distro=jazzy`。不要同时 source 两个版本。

```bash
ros_distro=humble
export ROS_SETUP="/opt/ros/$ros_distro/setup.bash"
test -r "$ROS_SETUP"
source "$ROS_SETUP"
export CMAKE_BUILD_PARALLEL_LEVEL=2
sudo apt update
sudo apt install -y build-essential cmake pkg-config libusb-1.0-0-dev libopencv-dev acl usbutils python3-colcon-common-extensions python3-rosdep
sudo apt install -y "ros-$ros_distro-ament-cmake" "ros-$ros_distro-ament-cmake-gtest" "ros-$ros_distro-rosidl-default-generators" "ros-$ros_distro-rosidl-default-runtime" "ros-$ros_distro-diagnostic-msgs" "ros-$ros_distro-sensor-msgs" "ros-$ros_distro-std-msgs" "ros-$ros_distro-rclcpp" "ros-$ros_distro-rclcpp-components" "ros-$ros_distro-rclpy" "ros-$ros_distro-ament-index-python" "ros-$ros_distro-launch" "ros-$ros_distro-launch-ros" "ros-$ros_distro-rmw-fastrtps-cpp"
bash ./host/build_ros.sh --test --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release && source "$repo_dir/host/ros2_ws/install/setup.bash"
```

`ROS_SETUP` 必须导出给构建脚本；没有指定时脚本默认 Jazzy。构建、测试都成功后再运行。消息结构已更新，旧消息包和下游订阅程序也要重新编译。

上述 Ubuntu apt 命令显式安装了当前工程各 `package.xml` 的外部依赖；不要求 rosdep 下载成功后才能调用 CMake。网络可用时，可另外用 `rosdep init/update/install` 校验依赖；若访问 `raw.githubusercontent.com` 超时，先使用上述 apt 路径，不要把 rosdep 的网络错误误认为源码编译错误。

## Humble 构建失败后的恢复

若 `git pull` 显示 `fatal: not a git repository`，还没有取得最新修复。先保留旧目录，再克隆到原来的标准路径。以下命令应逐行执行；克隆失败时不要继续编译：

```bash
cd "$HOME"
backup_repo="$HOME/orbvi-4p-driver-backup-$(date -u +%Y%m%dT%H%M%SZ)"
test ! -e "$backup_repo" && mv -- "$HOME/orbvi-4p-driver" "$backup_repo"
git clone https://github.com/Torchmm/orbvi-4p-driver.git "$HOME/orbvi-4p-driver"
```

只有“not a git repository”这一情形才执行上述目录备份。旧源码、配置和构建结果都在 `backup_repo` 中，不会删除。新克隆没有旧构建目录，之后无需再备份 build/install/log，也不要复制旧 install；执行本页编译步骤即可。板端程序和保存参数不受影响。

Humble 中 `Clock::now()` 不是 const 成员。若旧源码报 `const rclcpp::Clock ... discards qualifiers`，更新 `orbvi_time_sync_node.cpp` 和 `orbvi_usb_node.cpp`：两个 const 辅助函数现已使用 `this->now().nanoseconds()`，通过 Node 的 const 接口读取同一个节点时钟。该修改不改变时间来源，也不需要重编板端。

`orbvi_time_sync_core` 的 `target_link_libraries` 混用 plain/keyword 报错已修复，先取得该修复。如果最后还出现 `yahboom_ws/.../ament_prefix_path.dsv` 错误，说明加载到了旧工作区；不要修改 `/opt/ros` 或旧工程的文件。进入不继承旧 ROS 环境的 Bash：

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 TERM="${TERM:-xterm}" bash --noprofile --norc
```

在这个新 shell 中执行。先备份本工程旧的构建/安装目录，避免生成的 setup 继续引用 `yahboom_ws`；不移动源码：

```bash
cd "$HOME/orbvi-4p-driver"
repo_dir="$PWD"
git pull --ff-only
backup_dir="$repo_dir/.build-all/ros-env-backup/$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$backup_dir"
for name in build install log; do
  if [ -e "$repo_dir/host/ros2_ws/$name" ]; then
    mv "$repo_dir/host/ros2_ws/$name" "$backup_dir/$name"
  fi
done
export ROS_SETUP=/opt/ros/humble/setup.bash
source "$ROS_SETUP"
export CMAKE_BUILD_PARALLEL_LEVEL=2
bash ./host/build_ros.sh --test --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release && source "$repo_dir/host/ros2_ws/install/setup.bash"
```

先完成上一节 apt 依赖安装。`git pull` 若因本地改动失败，先处理该报错再继续；构建失败时不应 source 新旧 ORBVI 安装目录。这个过程不修改 X5 固件或板端保存参数。

## USB3 运行

板端应已按 [板端部署](../docs/OPERATIONS.md)开机启动常驻服务。先退出 Windows 上位机和其他接收程序，再将 X5 接到机载电脑：

```bash
lsusb
lsusb -t
bash ./scripts/usb_device_acl.sh grant 3652:1056
ros2 launch orbvi_image_proc orbvi_nv12.launch.py
```

按实际 VID:PID 授权，常见为 `3652:1056` 或 `3652:1055`。默认要求 USB3，`lsusb -t` 应为 `5000M` 或更高；`480M` 是 USB2，使用下一节。临时 ACL 在重插后需重新授予；持久权限和 systemd 见 [详细部署手册](../docs/QUICKSTART_ZH.md)。

ROS2 接收器会发送 START、KEEPALIVE，Ctrl+C 正常退出时发送 STOP。启动前无需用 ADB 手动启动 Producer。

## USB2 低带宽联调

在 Windows 上位机中先停止采集，再设置 **640×544、5 Hz → 暂存 → SAVE · 板端保存**，然后关闭上位机。将 USB 接到机载电脑后，ROS2 会沿用板端保存值；**主机 YAML 不会设置板端分辨率或帧率**。

在已加载本次 ROS2 构建环境的终端中，首次创建独立 USB2 配置：

```bash
mkdir -p "$HOME/.config/orbvi"
usb2_config="$HOME/.config/orbvi/orbvi_usb_nv12-usb2.yaml"
if [ ! -e "$usb2_config" ]; then
  cp "$repo_dir/host/ros2_ws/src/orbvi_usb_ros/config/orbvi_usb_nv12.yaml" "$usb2_config"
fi
sed -i 's/require_superspeed: true/require_superspeed: false/' "$usb2_config"
bash ./scripts/usb_device_acl.sh grant 3652:1056
ros2 launch orbvi_image_proc orbvi_nv12.launch.py config:="$usb2_config"
```

保留图像 best_effort、IMU reliable、`rotation_degrees: [0, 0, 0, 0]` 和 `time.selection_policy: device_or_board`。只放开 USB 速率检查不会自动降低数据量，满尺寸默认值不适合 USB2。

## 部署后检查

另开终端，source 同一 ROS 基础环境和本次 `host/ros2_ws/install/setup.bash`：

```bash
ros2 topic info /orbvi/image_group --verbose
ros2 topic info /orbvi/imu0 --verbose
ros2 topic hz /orbvi/image_group
ros2 topic hz /orbvi/imu0
ros2 topic echo /orbvi/diagnostics
```

低带宽档应约 5 组/秒，IMU 约 1000 条/秒；话题命令的速率还受订阅器和 DDS 影响，应同时查看诊断及板端日志。默认业务话题仅为 `/orbvi/image_group`、`/orbvi/imu0`、`/orbvi/diagnostics`；无 CameraInfo、内外参或独立图像话题。图像组含完整四路 NV12，可读取 Y 或转换 RGB/BGR。

## 其他入口

- [详细安装与固定目录/systemd 部署](../docs/QUICKSTART_ZH.md)：以 Ubuntu 24.04 / Jazzy 举例。
- [图像、话题与时间说明](../docs/nv12-transport.md)。
- 独立 CLI：`bash ./host/build.sh`；无需先构建 CLI 才能构建 ROS2。CLI 与 ROS2 接收器不能同时占用数据接口。

`host/build_ros.sh` 输出为 `host/ros2_ws/install`；联合构建另用 `.build-all/ros/install`，只加载实际构建的那一套。
