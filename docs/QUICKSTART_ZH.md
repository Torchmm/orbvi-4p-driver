# 机载电脑程序编译、部署与运行

本文覆盖 Ubuntu 环境准备、ROS2 编译、USB 权限、手动运行、固定目录部署和可选 systemd 自启动。板端安装见 [板端编译与部署](OPERATIONS.md)。当前默认只发布四目 NV12 图像组、IMU 和诊断，不提供 CameraInfo 或相机内外参。

**首次联调先看 [机载端简明部署入口](../host/README.md)**：包含当前 Jetson / Ubuntu 22.04 / Humble 的依赖清单、构建报错恢复和 USB2 低带宽步骤。用户已确认在该机载环境编译并启动节点；实际数据发布按 [话题检查手册](ROS2_TOPIC_CHECK.md)验收。本文后续固定部署示例采用 Ubuntu 24.04 / Jazzy，不要将该 ROS 路径直接用于 Humble。

## 1. 执行位置和部署方式

以下命令在 **机载电脑的 Ubuntu Bash 终端**执行，推荐在机载电脑本机原生编译。系统采用 Ubuntu 24.04、ROS2 Jazzy，架构可为 amd64 或 arm64；系统支持与安装方式以 [Jazzy 官方文档](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)为准。

机载电脑不需要 X5 BSP，也不需要板端交叉编译器。主机构建使用 host 和 protocol 公共源码，不编译板端 Producer。

| 方式 | 安装目录 | 适用场景 |
| --- | --- | --- |
| 工作区运行，第 4～7 节 | host/ros2_ws/install | 首次联调、日常开发 |
| 固定目录部署，第 8 节 | /opt/orbvi/<版本> | 长期运行、保留版本和回退 |
| systemd，第 9 节，可选 | 使用第 8 节已验证目录 | 无人值守启动 |

先手动跑通，再安装自启动服务。在其他电脑构建的安装目录只有在 CPU 架构、Ubuntu/ROS 和动态依赖匹配时才可能复用；不能把 x86_64 产物直接复制给 arm64 机载电脑。

## 2. 安装 Ubuntu 依赖和 ROS2

### 2.1 确认系统与 UTF-8

```bash
cat /etc/os-release
uname -m
dpkg --print-architecture
locale
```

确认 Ubuntu 24.04、amd64 或 arm64。已有可用 UTF-8 locale 时无需修改；最小系统尚未配置时可执行：

```bash
sudo apt update
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

### 2.2 首次安装：配置 ROS 软件源

已有可用 `/opt/ros/jazzy/setup.bash` 时跳过本节。以下使用官方 ros2-apt-source 方式，需要可访问 Ubuntu 与 GitHub 软件源：

```bash
sudo apt update
sudo apt install -y software-properties-common curl ca-certificates
sudo add-apt-repository -y universe
ros_apt_source_version=$(curl -fsSL -o /dev/null -w '%{url_effective}' \
  https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
ubuntu_codename=$(. /etc/os-release && printf '%s' "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
test -n "$ros_apt_source_version" || exit 1
test "$ubuntu_codename" = noble || exit 1
curl -fL -o /tmp/orbvi-ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_source_version}/ros2-apt-source_${ros_apt_source_version}.${ubuntu_codename}_all.deb"
sudo dpkg -i /tmp/orbvi-ros2-apt-source.deb
sudo apt update
```

任一步失败先解决网络/软件源问题，不要跳过失败步骤继续。官方源配置参考：[安装步骤源码](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/_Apt-Repositories.rst)。

### 2.3 安装运行与编译依赖

```bash
sudo apt install -y ros-jazzy-ros-base \
  build-essential cmake pkg-config libusb-1.0-0-dev libopencv-dev \
  acl usbutils python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-ament-cmake-gtest ros-jazzy-rosidl-default-generators
source /opt/ros/jazzy/setup.bash
command -v ros2
colcon --help
```

ros-base 足够运行接收程序，不要求安装桌面/RViz。主机接收路径依赖 libusb，图像处理包依赖 OpenCV。显示图像的界面工具可以之后另装。

## 3. 放置源码和安装包依赖

将完整工程复制到例如 `$HOME/orbvi-4p-driver`。当前 CMake 按仓库相对位置使用 protocol 和 host 实现，不能只将 ROS src 单独复制到其他工作区。无需复制其他机器生成的 build/install/log。

```bash
repo_dir="$HOME/orbvi-4p-driver"
cd "$repo_dir"
test -f protocol/include/orbvi_usb/protocol.hpp
test -f host/ros2_ws/src/orbvi_usb_ros/package.xml
chmod +x host/build_ros.sh scripts/usb_device_acl.sh
```

初始化 rosdep；已初始化的机器不必重复 sudo rosdep init：

```bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
rosdep install --from-paths host/ros2_ws/src --ignore-src -r -y --rosdistro jazzy
```

rosdep update 用普通用户执行。若 `rosdep init/update` 因访问 `raw.githubusercontent.com` 超时失败，可按 [简明部署入口的显式 apt 依赖清单](../host/README.md#编译)安装当前工程依赖，再继续构建。网络失败与 CMake 编译错误应分别处理，不能把失败的 rosdep 命令算作依赖校验成功。

## 4. 编译与软件测试

打开没有 source 旧工作区的新终端，在仓库根目录执行。若 `.bashrc` 自动 source 其他工作区，或出现 `yahboom_ws/.../ament_prefix_path.dsv` 错误，先按 [Humble 恢复步骤](../host/README.md#humble-构建失败后的恢复)进入干净环境并备份旧构建目录。

```bash
repo_dir="$HOME/orbvi-4p-driver"
cd "$repo_dir"
source /opt/ros/jazzy/setup.bash
bash ./host/build_ros.sh --test --cmake-args -DCMAKE_BUILD_TYPE=Release && source "$repo_dir/host/ros2_ws/install/setup.bash"
ros2 pkg prefix orbvi_usb_msgs
ros2 pkg prefix orbvi_usb_ros
ros2 pkg prefix orbvi_image_proc
ros2 interface show orbvi_usb_msgs/msg/ImageGroup
```

脚本先 colcon build，再 colcon test 和 test-result。确认构建没有 failed/aborted、测试没有失败。pkg prefix 应指向本次工作区，不是旧安装目录。

| 目录 | 内容 |
| --- | --- |
| host/ros2_ws/src | 消息、接收节点、可选图像处理及兼容授时包 |
| host/ros2_ws/build | CMake 缓存、目标文件、测试结果 |
| host/ros2_ws/install | 程序、库、消息类型、launch 和 YAML |
| host/ros2_ws/log | colcon 构建/测试日志 |

无需先运行 host/build.sh；它构建独立 CLI 工具。联合入口 scripts/build_all.sh 使用另一套 `.build-all/ros/install`，不要混用环境。工作区会编译兼容包，但 NV12 launch 不启动额外授时转发节点。

内存紧张时可以改用顺序构建并限制底层并行：

```bash
export CMAKE_BUILD_PARALLEL_LEVEL=2
bash ./host/build_ros.sh --test --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
```

更换源码绝对路径、编译器或 ROS 版本后使用干净构建目录，不沿用其他机器缓存。消息已移除 CameraInfo，升级后下游订阅程序也必须重编译。软件测试不代替 USB、相机和授时实机验收。

## 5. USB 连接与权限

### 5.1 确认板端和链路

板端应已安装配套程序和厂家数据桥，常驻服务运行、模式 nv12-bulk、ISP tuning 有效。默认触发 10 Hz，已有有效保存参数时优先使用它。检查方法见 [板端手册](OPERATIONS.md)。主机启动不会替代板端安装，也不会设置板端分辨率或帧率。

```bash
lsusb
lsusb -t
```

常见 VID 为 3652，PID 为 1056 或 1055。下面以 `3652:1056` 为例，按实际枚举值替换。满尺寸运行应显示 SuperSpeed（例如 5000M）；480M 是 USB2。默认 `usb.require_superspeed: true` 会拒绝 USB2；使用当前低带宽链路时，先在板端 SAVE 640×544/5 Hz，再按 [USB2 联调步骤](../host/README.md#usb2-低带宽联调)将独立主机 YAML 的该项改为 false，用 `config:=...` 启动。只放开速率检查不会降低板端数据量。

### 5.2 临时权限：首次调试使用

在仓库根目录，用之后运行 ROS2 的同一普通用户执行：

```bash
bash ./scripts/usb_device_acl.sh status 3652:1056
bash ./scripts/usb_device_acl.sh grant 3652:1056
bash ./scripts/usb_device_acl.sh status 3652:1056
```

以普通运行用户调用即可，脚本仅在设置 ACL 时调用 sudo，并通过 SUDO_USER 或当前登录名识别授权用户；直接以 root 身份运行且没有普通用户上下文时会拒绝。USB 重插/重新枚举后需重新 grant。脚本要求同 VID:PID 只匹配一台设备，首次调试先只接一台板卡。

### 5.3 持久权限：部署使用

确认仓库示例 VID/PID 适用于现场后，在机载电脑执行：

```bash
sudo groupadd -f plugdev
sudo usermod -aG plugdev "$USER"
sudo install -m 0644 99-orbvi-usb.rules.example /etc/udev/rules.d/99-orbvi-usb.rules
sudo udevadm control --reload-rules
```

重新插拔板卡，并注销再登录该用户，使新组成员资格生效。用 id 确认包含 plugdev，再以普通用户启动；不要靠 sudo ros2 launch 解决权限。规则授予整个复合 USB 设备节点访问权，适用于受信任的采集运行用户。

多板连接需在各自 YAML 设置 usb.bus_number 和 usb.device_address，重枚举后地址可能改变。ADB serial 用于板端管理，不是当前 ROS 接收器的 USB 选择参数。

## 6. 手动启动与检查

### 6.1 启动终端

```bash
repo_dir="$HOME/orbvi-4p-driver"
source /opt/ros/jazzy/setup.bash
source "$repo_dir/host/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$repo_dir/host/ros2_ws/src/orbvi_usb_ros/config/orbvi_fastdds_shm64.xml"
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
ros2 launch orbvi_image_proc orbvi_nv12.launch.py
```

默认只启动 USB→ROS2 接收节点，经 Bulk OUT 发 START/KEEPALIVE，正常退出发 STOP。不要同时运行第二个接收器、CLI 抓流工具或另一份相同 launch。

上述 Fast DDS 64 MiB SHM 配置已在当前 Jetson 短测中将四目实际接收率从约 5.35 Hz 恢复到 10.03 Hz，仍有 1 组首末序号差额。它只配置传输容量，不改变图像 best_effort 或 IMU reliable；尚不能代替长期和录制验收。先检查 `df -h /dev/shm`，两个测试进程建议至少留 256 MiB 余量。源码 XML 可直接加载，重编后也会随 ROS 包安装。

### 6.2 检查终端

另开终端，加载同一环境和相同 ROS_DOMAIN_ID：

```bash
repo_dir="$HOME/orbvi-4p-driver"
source /opt/ros/jazzy/setup.bash
source "$repo_dir/host/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$repo_dir/host/ros2_ws/src/orbvi_usb_ros/config/orbvi_fastdds_shm64.xml"
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
ros2 topic list
ros2 topic info /orbvi/image_group --verbose
ros2 topic info /orbvi/imu0 --verbose
ros2 param get /orbvi_usb_ros time.selection_policy
ros2 topic echo /orbvi/image_group --once --field header --qos-reliability best_effort
ros2 topic echo /orbvi/imu0 --once --qos-reliability reliable
ros2 topic echo /orbvi/diagnostics --once
```

录制、预览和算法程序也要在同样环境下启动。环境变量只影响新启动的进程，已经运行的发布端和订阅端需要分别重启加载；仅修改一个检查终端不会更新现有节点。固定部署时将 XML 路径改为 `/etc/orbvi/orbvi_fastdds_shm64.xml`。

| 默认业务话题 | 类型 | 发布端 QoS | 检查内容 |
| --- | --- | --- | --- |
| /orbvi/image_group | orbvi_usb_msgs/msg/ImageGroup | best_effort，深度 2 | 四路完整 NV12、对应板端设置的组频率（低带宽档约 5 Hz）、时间戳和会话 |
| /orbvi/imu0 | sensor_msgs/msg/Imu | reliable，默认深度 5 | 加速度/角速度连续、时间来源正确 |
| /orbvi/diagnostics | diagnostic_msgs/msg/DiagnosticArray | reliable，深度 10 | USB、组帧、队列/丢弃、授时，默认约 1 Hz |

ROS 还可能出现 rosout、parameter_events，它们不属于三个业务话题。默认没有 CameraInfo 或独立图像话题。算法订阅 ImageGroup 使用 best_effort，订阅 IMU 使用 reliable。

时间策略应为 device_or_board。没有外部输入时，映射准备好后继续发布板端采集时间；外部锁定时跟随，失锁后回退。预热/映射重建期间可能暂时丢样，诊断存在不等于图像和 IMU 已正常发布。不要持续 echo 完整图像数组来判断性能。

分别执行 `ros2 topic hz /orbvi/image_group` 和 `ros2 topic hz /orbvi/imu0`，每项观察约 20 秒，Ctrl+C 结束该项。完整的四目尺寸/字节数检查、授时标志、USB2 诊断解读和画面预览见 [话题检查手册](ROS2_TOPIC_CHECK.md)。仅进程启动或话题存在不算数据验收通过。

### 6.3 退出

启动终端按 Ctrl+C，观察正常退出；板端 Producer 停止，常驻服务保留等待 START。再次运行相同 launch 即可采集。要关闭板端常驻服务，使用板端手册中的 stop。

## 7. 自定义配置与可选预览

默认参数源文件为 `host/ros2_ws/src/orbvi_usb_ros/config/orbvi_usb_nv12.yaml`。可以复制为独立配置：

```bash
mkdir -p "$HOME/.config/orbvi"
cp "$repo_dir/host/ros2_ws/src/orbvi_usb_ros/config/orbvi_usb_nv12.yaml" \
  "$HOME/.config/orbvi/orbvi_usb_nv12.yaml"
ros2 launch orbvi_image_proc orbvi_nv12.launch.py \
  config:="$HOME/.config/orbvi/orbvi_usb_nv12.yaml"
```

退出已有接收器后再运行。编辑复制的文件并重启节点，保留顶层 `orbvi_usb_ros: ros__parameters:` 结构。常用设置为 USB 选择、话题、队列和时间策略。板端已经旋转并按选定分辨率输出，机载端使用 `cameras.rotation_degrees: [0, 0, 0, 0]`，不再旋转。默认1280×1088，其余档位直接沿用USB描述符宽高。升级时，曾复制到用户目录的旧 YAML 也必须把四个90改成0。

正式运行保持 cameras.publish_individual=false、image_group.enabled=true、image_group.reliability=best_effort、time.selection_policy=device_or_board。帧率由板端保存参数或服务默认 GPIO 配置控制，主机订阅器/诊断周期不会改变采集频率。

接收节点已经运行时，推荐另开相同 ROS 环境终端，只运行订阅现有图像组的转换节点：

```bash
ros2 run orbvi_image_proc orbvi_nv12_receiver
```

无需重启采集，不要再启动第二份 USB 接收器。或者先退出原 launch，重新启动时显式启用转换：

```bash
ros2 launch orbvi_image_proc orbvi_nv12.launch.py publish_derived_images:=true
```

重新 launch 时继续传入原来的 `config:=...`，特别是 USB2 配置，避免恢复默认 USB3 要求。预览节点有对应订阅者时才发布 `/orbvi/camN/image_mono` 和 `/orbvi/camN/image_color`，N=0～3，分别为 mono8 和 bgr8；仍无 CameraInfo。显示工具订阅使用 Best Effort，具体操作见 [画面预览](ROS2_TOPIC_CHECK.md#7-可选查看四目画面)。正式算法可直接从组中读取四张 Y 图或转换 RGB/BGR，不必开启预览。NV12 无视频解码步骤，目标机颜色转换耗时仍需实测，详见 [NV12 与消息说明](nv12-transport.md)。

## 8. 固定安装到 /opt/orbvi：正式部署

工作区 install 已能运行。需要与开发目录分离、保留多个版本时，再用本节安装。仍在机载电脑本机编译，不是交叉编译板端程序。

打开新终端，只加载 ROS 基础环境，设置唯一版本。可将 ID 改成与板端配套的发布版本：

```bash
repo_dir="$HOME/orbvi-4p-driver"
host_release_id="orbvi-nv12-$(date -u +%Y%m%dT%H%M%SZ)"
host_build_root="$repo_dir/.build-all/host-releases/$host_release_id"
host_install="/opt/orbvi/$host_release_id"
source /opt/ros/jazzy/setup.bash
test ! -e "$host_install" || exit 1
sudo install -d -o "$USER" -g "$(id -gn)" "$host_install"
cd "$repo_dir/host/ros2_ws"
colcon --log-base "$host_build_root/log" build \
  --base-paths "$repo_dir/host/ros2_ws/src" \
  --build-base "$host_build_root/build" \
  --install-base "$host_install" --merge-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

确认目录不存在后才创建，不要覆盖旧版。只有创建安装目录用 sudo，colcon 仍用普通用户运行。不使用 symlink-install，以免运行产物依赖源码软链接。

使用同一 build/install 路径执行测试：

```bash
source "$host_install/setup.bash"
colcon --log-base "$host_build_root/log-test" test \
  --base-paths "$repo_dir/host/ros2_ws/src" \
  --build-base "$host_build_root/build" \
  --install-base "$host_install" --merge-install \
  --return-code-on-test-failure --event-handlers console_direct+
colcon test-result --test-result-base "$host_build_root/build" --verbose
```

参数参考 [colcon build](https://colcon.readthedocs.io/en/released/reference/verb/build.html)与[test](https://colcon.readthedocs.io/en/released/reference/verb/test.html)。不要对自定义路径直接套 host/build_ros.sh --test：该脚本测试阶段用默认工作区目录，不自动转发自定义路径。

保留独立运行配置。首次安装可执行以下命令；下列 YAML/XML 已存在时先备份、比较，不覆盖现场设置：

```bash
sudo install -d /etc/orbvi
sudo install -m 0644 \
  "$repo_dir/host/ros2_ws/src/orbvi_usb_ros/config/orbvi_usb_nv12.yaml" \
  /etc/orbvi/orbvi_usb_nv12.yaml
sudo install -m 0644 \
  "$repo_dir/host/ros2_ws/src/orbvi_usb_ros/config/orbvi_fastdds_shm64.xml" \
  /etc/orbvi/orbvi_fastdds_shm64.xml
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/orbvi/orbvi_fastdds_shm64.xml
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
printf 'host_install=%s\n' "$host_install"
ros2 pkg prefix orbvi_usb_ros
ros2 launch orbvi_image_proc orbvi_nv12.launch.py \
  config:=/etc/orbvi/orbvi_usb_nv12.yaml
```

记录安装绝对路径。以后新终端 source `/opt/ros/jazzy/setup.bash` 和该版本 setup.bash 即可运行，不要求进入源码目录。先完成第 6 节同样的 USB/QoS/数据检查，再配置自启动。

## 9. 可选：机载电脑 systemd 自启动

前提：第 8 节手动运行正常，普通运行用户已获 plugdev 权限，板端也配置了对应开机服务。systemd 只负责主机进程，不负责安装板卡 Gadget 或启动板端服务。先退出所有手动接收器。

### 9.1 创建固定运行入口

沿用第 8 节 host_install；新终端须先恢复实际路径，例如 `host_install=/opt/orbvi/实际版本`。首次安装执行：

```bash
: "${host_install:?请先设置已验证版本的绝对安装路径}"
test -r "$host_install/setup.bash" || exit 1
run_user=$(id -un)
sudo install -d /usr/local/lib/orbvi
sudo tee /usr/local/lib/orbvi/run-usb-ros.sh >/dev/null <<EOF
#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source "$host_install/setup.bash"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=/etc/orbvi/orbvi_fastdds_shm64.xml
export RMW_FASTRTPS_USE_QOS_FROM_XML=0
test -r "\$FASTRTPS_DEFAULT_PROFILES_FILE"
exec ros2 launch orbvi_image_proc orbvi_nv12.launch.py config:=/etc/orbvi/orbvi_usb_nv12.yaml
EOF
sudo chmod 0755 /usr/local/lib/orbvi/run-usb-ros.sh
```

检查脚本中的绝对路径确实为已验证安装目录，且第 8 节的 `/etc/orbvi/orbvi_fastdds_shm64.xml` 已安装。脚本显式加载 ROS 与 DDS 环境，不依赖 .bashrc 或 `/tmp` 临时配置。算法/录制进程在自己的启动入口加载同一 XML。

### 9.2 安装和启用服务

沿用上一节 run_user，生成服务：

```bash
: "${run_user:?请先执行上一节并设置运行用户}"
sudo tee /etc/systemd/system/orbvi-usb-ros.service >/dev/null <<EOF
[Unit]
Description=ORBVI USB ROS2 receiver
After=network.target

[Service]
Type=simple
User=$run_user
SupplementaryGroups=plugdev
Environment=ROS_DOMAIN_ID=0
Environment=PYTHONUNBUFFERED=1
ExecStart=/usr/local/lib/orbvi/run-usb-ros.sh
Restart=on-failure
RestartSec=3
KillSignal=SIGINT
TimeoutStopSec=45

[Install]
WantedBy=multi-user.target
EOF
sudo systemd-analyze verify /etc/systemd/system/orbvi-usb-ros.service
sudo systemctl daemon-reload
sudo systemctl enable --now orbvi-usb-ros.service
systemctl status orbvi-usb-ros.service --no-pager
journalctl -u orbvi-usb-ros.service -n 100 --no-pager
```

运行用户必须有 USB 权限，ROS_DOMAIN_ID 与算法/检查终端一致。服务不会继承当前终端手动设置的 RMW/DDS 环境；现场依赖这些变量时，应在 unit 中显式加入经过验证的配置。

主机按配置尝试 USB 重连，但板端常驻服务和数据桥就绪后才能正常 START。systemctl active 仅证明进程存在，仍须检查日志和实际数据。服务启用后不要再手动运行第二份接收器。

日常管理，按需选用，不是依次执行的部署步骤：

```bash
sudo systemctl stop orbvi-usb-ros.service
sudo systemctl start orbvi-usb-ros.service
sudo systemctl restart orbvi-usb-ros.service
journalctl -u orbvi-usb-ros.service -f
# 取消自启动并停止：
sudo systemctl disable --now orbvi-usb-ros.service
```

更改 unit 后 daemon-reload；更改 YAML 或运行脚本后重启服务。

## 10. 升级、回退和常见问题

每次升级使用新 `/opt/orbvi/<版本>`，保留旧安装和旧 YAML。停止服务，修改运行脚本 source 的版本路径；消息/协议变化时配套升级板端和下游应用，手动检查后再启动服务。失败时停止新进程、恢复旧路径和 YAML，配套回滚板端，再启动旧版。不要在旧进程运行时覆盖其安装目录。

| 现象 | 处理 |
| --- | --- |
| 找不到 ament/ROS setup | 安装 Jazzy，检查 /opt/ros/jazzy/setup.bash |
| Humble 构建脚本却找 Jazzy | 显式导出 `ROS_SETUP=/opt/ros/humble/setup.bash`，按实际 ROS 版本加载环境 |
| `fatal: not a git repository` | ZIP/复制目录不能 pull；先保留原目录再 clone，不使用 git init 代替更新，见简明入口 |
| `target_link_libraries` 混用 keyword/plain | 更新包含 `orbvi_time_sync_core` ament PUBLIC 修复的源码后重新配置构建 |
| `const rclcpp::Clock ... discards qualifiers` | 更新同时修复 USB/授时两个节点的源码（30e17c5 起），const 辅助函数使用 `this->now()` |
| `rosdep init` SSL handshake timeout | GitHub raw 下载超时，使用简明入口列出的 Ubuntu apt 依赖；不改 TLS 校验设置 |
| source 提示旧工作区 `.dsv` 格式错误 | 从干净 shell 重新构建，避免继承或加载旧 underlay，见 Humble 恢复步骤 |
| 找不到 orbvi_usb_ros | 检查构建与 source，使用 ros2 pkg prefix 排除旧环境 |
| 找不到 protocol | 保持完整仓库结构，不只复制 ROS src |
| USB access denied | ACL/plugdev、udev 是否生效；重插后临时权限是否已丢失 |
| USB busy/claim 失败 | 退出第二份 ROS/CLI 接收器，检查接口占用 |
| 允许 USB2 后诊断仍提示 below SuperSpeed | 当前诊断仍按 USB3 判断等级；结合 connected、require_superspeed、实际频率和发布计数检查，见话题手册 |
| 有诊断、无图像 | 检查板端 streaming、模式/tuning/触发、时间映射和错误计数 |
| 无彩色/mono/CameraInfo | 默认仅图像组，预览才有独立图像；当前不提供 CameraInfo |
| 图像无回调 | 订阅使用 best_effort，可靠订阅无法匹配 best_effort 发布端 |
| 节点计数 10 Hz，但图像订阅约 5 Hz | Fast DDS 场景按第 6 节让发布和订阅进程加载 64 MiB SHM 配置，再做无写盘接收与录制对照；仍有差额时不算零丢组验收通过 |
| 时间日期异常 | 无外部输入使用板端系统时钟，检查板端日期和授时；主机不自动校准自身时钟 |
| 手动正常、systemd 异常 | User/组权限、绝对路径、ROS_DOMAIN_ID、RMW/DDS 环境和 journal |

实机还需记录四路尺寸/步长、实际组频率、IMU连续性、CRC/丢弃、重连、冷启动、授时断开/恢复、RGB转换耗时。完整验收见 [板端手册](OPERATIONS.md)，时间语义见 [外部授时](EXTERNAL_TIME.md)。
