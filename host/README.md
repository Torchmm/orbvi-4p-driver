# 机载电脑部署入口

机载端已由用户在 **Jetson / Ubuntu 22.04 / ROS2 Humble** 上编译并成功启动节点。USB3、960×816 档节点接收/发布约 **10 Hz**，但默认 Fast DDS 配置下实际订阅仅约 5.35 Hz；采用下面的 64 MiB 共享内存传输配置后，约 30 秒实测恢复至 **10.03 Hz**，首末序号覆盖差额仍为 1 组，尚未完成长期零丢组验收。检查方法及实测边界见 [话题检查手册](../docs/ROS2_TOPIC_CHECK.md)。

机载端构建依赖完整仓库中的 `host/` 和 `protocol/`，不需要 X5 BSP，也不编译板端程序。首次建议克隆完整仓库，不带其他机器的 build/install/log。

首次安装建议直接克隆 Git 仓库：`git clone https://github.com/Torchmm/orbvi-4p-driver.git "$HOME/orbvi-4p-driver"`。已有同名目录时先检查是否为 Git 仓库，ZIP 解压/未带 `.git` 的复制目录不能执行 `git pull`，按下面的非 Git 目录恢复步骤处理。

主驱动 ROS 包、节点名为 `orbvi_4p_driver`，可执行程序为 `orbvi_4p_driver_node`；仓库目录保持 `orbvi-4p-driver`。默认入口为 `ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py`。消息包 `orbvi_usb_msgs` 和 `/orbvi/` 业务话题名称保持不变。升级改名前的安装时，先按恢复步骤备份旧 build/install/log 再重编；自定义 YAML 顶层节点键需改为 `orbvi_4p_driver:`，并更新运行脚本或 systemd 中的启动命令。

图像平面视图、NV12 预览和兼容 Bayer 转换也包含在同一驱动包内，ROS2 源码工作区只保留驱动包和消息包。默认不启动图像转换节点；需要预览时使用 `ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py publish_derived_images:=true`。

## 编译

命令在机载电脑的 Ubuntu Bash 终端执行。按实际系统安装对应 ROS2：[Ubuntu 22.04 / Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)、[Ubuntu 24.04 / Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)。已经成功运行的安装无需为检查话题重新编译。

首次构建建议先进入干净 Bash，避免 Jetson 原有 `yahboom_ws` 等工作区污染环境。执行下面一行后，在新出现的 shell 中继续；退出这个 shell 用 `exit`：

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin LANG=C.UTF-8 TERM="${TERM:-xterm}" bash --noprofile --norc
```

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

`ROS_SETUP` 必须导出给构建脚本；没有指定时脚本默认 Jazzy。以上步骤遇到错误先停止处理，不继续 source 安装结果。构建、测试都成功后再运行。消息结构已更新，旧消息包和下游订阅程序也要重新编译。

上述 Ubuntu apt 命令显式安装了当前工程各 `package.xml` 的外部依赖；不要求 rosdep 下载成功后才能调用 CMake。网络可用时，可另外用 `rosdep init/update/install` 校验依赖；若访问 `raw.githubusercontent.com` 超时，先使用上述 apt 路径，不要把 rosdep 的网络错误误认为源码编译错误。

## Humble 构建失败后的恢复

本次部署遇到的问题及对应处理：

| 报错 | 原因与处理 |
| --- | --- |
| `rosdep init` / `raw.githubusercontent.com` SSL 超时 | 下载依赖索引失败；使用上面的显式 apt 依赖清单后构建，网络恢复后再运行 rosdep 校验 |
| `fatal: not a git repository` | 当前目录来自 ZIP 或复制时缺少 `.git`；按下方步骤保留目录后重新 clone，不能直接 pull，也不要用 `git init` 代替更新 |
| `target_link_libraries` plain / keyword 混用 | 旧源码的 Humble ament 调用不兼容；[修复 2cf8cff](https://github.com/Torchmm/orbvi-4p-driver/commit/2cf8cff2dab1c773bd4b6fa3e8f6fc17b1e4cbee)已统一 PUBLIC 链接方式，更新源码后重编 |
| `const rclcpp::Clock ... discards qualifiers` | 旧源码通过 const Clock 调用 now；[修复 30e17c5](https://github.com/Torchmm/orbvi-4p-driver/commit/30e17c5b4f594b851e21b613b9f8ae79baf101a0)同时修改 USB 节点和兼容授时节点，更新源码后重编，不加 `-fpermissive` |
| `yahboom_ws/.../ament_prefix_path.dsv` 缺少分号 | 继承了旧工作区，或旧生成的 setup 记录了该路径；使用干净 shell，并备份本工程 build/install/log 后重编 |
| 找 `/opt/ros/jazzy/setup.bash`，实际只有 Humble | 构建脚本未取得 `ROS_SETUP`；执行 `export ROS_SETUP=/opt/ros/humble/setup.bash` |
| 脚本 `Permission denied` | 本页统一用 `bash ./host/build_ros.sh` 和 `bash ./scripts/...`，不依赖复制目录中的可执行位 |
| `set: ... pipefail` / 带 `$'\r'` 的错误 | 旧复制目录含 Windows CRLF；只转换出错脚本的行尾，例如 `sed -i 's/\r$//' host/build_ros.sh`；新 Git 仓库已通过 `.gitattributes` 固定 LF |

若 `git pull` 显示 `fatal: not a git repository`，还没有取得最新修复。先保留旧目录，再克隆到原来的标准路径。以下命令应逐行执行；克隆失败时不要继续编译：

```bash
cd "$HOME"
backup_repo="$HOME/orbvi-4p-driver-backup-$(date -u +%Y%m%dT%H%M%SZ)"
test ! -e "$backup_repo" && mv -- "$HOME/orbvi-4p-driver" "$backup_repo"
git clone https://github.com/Torchmm/orbvi-4p-driver.git "$HOME/orbvi-4p-driver"
```

只有“not a git repository”这一情形才执行上述目录备份。旧源码、配置和构建结果都在 `backup_repo` 中，不会删除。新克隆没有旧构建目录，之后无需再备份 build/install/log，也不要复制旧 install；执行本页编译步骤即可。板端程序和保存参数不受影响。

Humble 中 `Clock::now()` 不是 const 成员。若旧源码报 `const rclcpp::Clock ... discards qualifiers`，更新接收节点源码并重新构建；当前版本已兼容 Humble，不需要重编板端。

如果构建或加载环境仍提到旧的独立授时包，或出现 `yahboom_ws/.../ament_prefix_path.dsv` 错误，说明加载到了旧工作区或构建缓存。进入不继承旧 ROS 环境的 Bash，再按下面步骤重建：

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

先完成上一节 apt 依赖安装。此处 `git pull` 仅适用于已有 `.git` 的正常仓库；若因本地改动或网络失败，先处理该报错再继续。构建失败时不应 source 新旧 ORBVI 安装目录。这个过程不修改 X5 固件或板端保存参数。

## Fast DDS 大图像传输配置

四目 960×816 NV12 每组约 4.7 MB。当前 Jetson 联调使用 Fast DDS，发布和订阅进程均加载 [64 MiB SHM 配置](ros2_ws/src/orbvi_4p_driver/config/orbvi_fastdds_shm64.xml)。它保留 UDP，调整共享内存传输段，不修改图像 best_effort、IMU reliable 或板端采集参数。

按下面方法在电脑上为当前运行用户配置一次，之后该用户新开的交互式 Bash 终端统一继承。节点启动时只输出设置 64 MiB 的提醒；节点和 launch 不读取指定路径、不设置环境变量，也不自动修改电脑配置，实际 XML 由 Fast DDS 根据进程环境加载。

### 1. 安装统一 XML 文件

在机载电脑执行。已有配置时先备份：

```bash
repo_dir="$HOME/orbvi-4p-driver"
sudo install -d -m 0755 /etc/fastdds
if [ -e /etc/fastdds/fastdds.xml ]; then
  sudo cp -a /etc/fastdds/fastdds.xml "/etc/fastdds/fastdds.xml.bak-$(date -u +%Y%m%dT%H%M%SZ)"
fi
sudo install -m 0644 \
  "$repo_dir/host/ros2_ws/src/orbvi_4p_driver/config/orbvi_fastdds_shm64.xml" \
  /etc/fastdds/fastdds.xml
```

### 2. 为当前用户设置环境

执行 `nano ~/.bashrc`，在已有 ROS 环境设置之后的文件末尾加入以下内容，保留一份，替换之前指向 `/tmp` 或源码目录的同名 DDS 设置：

```bash
# ORBVI Fast DDS: 64 MiB shared-memory transport
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fastdds/fastdds.xml
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
```

如果之前还设置过 `FASTDDS_DEFAULT_PROFILES_FILE`，应一并移除旧值或改为同一 `/etc/fastdds/fastdds.xml`，避免不同版本读取到不同文件。

### 3. 新开终端验证后启动

新开 Bash 终端（或在当前交互终端执行 `source ~/.bashrc`），确认环境和文件：

```bash
printenv RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
test -r "$FASTRTPS_DEFAULT_PROFILES_FILE" && echo 'DDS XML readable'
grep '<segment_size>' "$FASTRTPS_DEFAULT_PROFILES_FILE"
df -h /dev/shm
```

预期依次看到 `rmw_fastrtps_cpp`、`/etc/fastdds/fastdds.xml`、`0`，以及 `67108864` 字节的段容量。发布、录制、预览和算法订阅程序都从这样的终端启动；已经运行的进程需要重启才会继承新环境。启动提醒本身不代表配置已生效，继续按话题手册检查接收结果。

`.bashrc` 用于当前用户的交互式非登录 Bash；SSH 登录 shell 是否继承，取决于 `.profile` 或 `.bash_profile` 是否读取它。若新登录后变量为空，可先 `source ~/.bashrc` 验证，再检查已有登录文件的读取语句，见 [Bash 启动文件说明](https://www.gnu.org/software/bash/manual/html_node/Bash-Startup-Files.html)。

其他用户需要各自配置；systemd 不依赖用户 `.bashrc`，服务环境按 [systemd 部署](../docs/QUICKSTART_ZH.md#9-可选机载电脑-systemd-自启动)显式设置，参见 [systemd 环境配置](https://www.freedesktop.org/software/systemd/man/latest/systemd.exec.html)。两个测试进程使用 64 MiB 段，建议 `/dev/shm` 至少留有 256 MiB 可用空间；更多进程需增加余量。

## USB3 运行

板端应已按 [板端部署](../docs/OPERATIONS.md)开机启动常驻服务。先退出 Windows 上位机和其他接收程序，再将 X5 接到机载电脑：

```bash
lsusb
lsusb -t
ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py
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
  cp "$repo_dir/host/ros2_ws/src/orbvi_4p_driver/config/orbvi_usb_nv12.yaml" "$usb2_config"
fi
sed -i 's/require_superspeed: true/require_superspeed: false/' "$usb2_config"
bash ./scripts/usb_device_acl.sh grant 3652:1056
ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py config:="$usb2_config"
```

保留图像 best_effort、IMU reliable、`rotation_degrees: [0, 0, 0, 0]` 和 `time.selection_policy: device_or_host_mapped`。只放开 USB 速率检查不会自动降低数据量，满尺寸默认值不适合 USB2。

时间戳定义：外部授时有效时，图像/IMU Header 直接使用板端同步采集时间；否则先用板端已统一的公共采集时间估计到机载系统时钟的偏移，再由两路共用这一固定偏移。默认收集至少32个观测且跨越500 ms后才发布映射数据，校准就绪前不回退接收时间。图像组及四帧共用最新采集时刻映射后的 Header；IMU 保留自身采样间隔。USB 成批到达只影响递送延迟，不直接写进采样间隔。

旧的用户 YAML 和临时 `device_or_board` 对照配置不会自动更新。将 `time.selection_policy` 改为 `device_or_host_mapped` 并重启节点，或直接使用新的默认 launch。可用 `ros2 param get /orbvi_4p_driver time.selection_policy` 确认；`selected_time_source=3` 表示采集时间软映射到机载时钟，`1` 表示外部同步采集时间。共享模型状态见 `/orbvi/diagnostics` 中的 `orbvi_4p_driver/time/board_to_host`。

## 部署后检查

保持接收节点运行，另开终端，加载同一 ROS 环境。以当前 Humble 工作区安装为例；若启动终端设置了 `ROS_DOMAIN_ID`、RMW 等变量，检查终端也使用相同值：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/orbvi-4p-driver/host/ros2_ws/install/setup.bash"
ros2 topic list -t
ros2 topic info /orbvi/image_group --verbose
ros2 topic info /orbvi/imu0 --verbose
ros2 topic echo /orbvi/image_group --once --field header --qos-reliability best_effort
ros2 topic echo /orbvi/imu0 --once --qos-reliability reliable
ros2 topic echo /orbvi/diagnostics --once
```

再分别执行 `ros2 topic hz /orbvi/image_group`、`ros2 topic hz /orbvi/imu0`，每项观察约 20 秒，Ctrl+C 结束当前检查后再执行下一项；不要退出采集终端。低带宽档应约 5 组/秒，默认档约 10 组/秒，IMU 约 1000 条/秒。Humble 的 `topic hz` 不添加 `--qos-reliability` 参数。

默认业务话题仅为 `/orbvi/image_group`、`/orbvi/imu0`、`/orbvi/diagnostics`；无 CameraInfo、内外参或独立图像话题。完整四路 NV12 的尺寸、字节数、时间标志、USB2 诊断解读和可选画面预览，按 [ROS2 话题检查手册](../docs/ROS2_TOPIC_CHECK.md)逐项检查；不要持续 echo 图像像素数组。

## 其他入口

- [详细安装与固定目录/systemd 部署](../docs/QUICKSTART_ZH.md)：以 Ubuntu 24.04 / Jazzy 举例。
- [图像、话题与时间说明](../docs/nv12-transport.md)。
- 独立 CLI：`bash ./host/build.sh`；无需先构建 CLI 才能构建 ROS2。CLI 与 ROS2 接收器不能同时占用数据接口。

`host/build_ros.sh` 输出为 `host/ros2_ws/install`；联合构建另用 `.build-all/ros/install`，只加载实际构建的那一套。
