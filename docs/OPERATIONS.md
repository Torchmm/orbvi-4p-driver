# X5 板端编译与部署

本文只部署板端程序。所有命令在 **Jetson 或其他 Linux 电脑的 Bash 终端**执行，通过 ADB 操作 X5；不在 Windows PowerShell 或 X5 交互 shell 中执行。机载 ROS2 另见 [机载端部署](../host/README.md)。

板端上电自动启动授时和 USB 常驻服务，保持 `idle`；收到上位机或 ROS2 接收器的 START 后，才采集、发送相机和 IMU 数据。没有外部 PPS/RMC 也能采集。

## 1. 准备源码和工具

先将本次更新后的**完整源码**同步到 Linux，保留 `board/`、`protocol/`、`scripts/`。下例目录统一为 `~/orbvi-4p-driver`；实际不同时只修改第一行。新终端需重新设置变量。

```bash
cd "$HOME/orbvi-4p-driver"
repo_dir="$PWD"
test -f "$repo_dir/board/build-board.sh"
sudo apt update
sudo apt install -y build-essential g++-aarch64-linux-gnu binutils file adb
```

后文统一用 `bash 脚本`，不依赖本地脚本可执行权限。每段成功后再继续，不要复制终端提示符或多余的行尾反斜杠。

如果源码由 Windows 复制，先规范脚本换行，避免 `set: pipefail: invalid option name`：

```bash
sed -i 's/\r$//' board/build-board.sh
find scripts board/service board/time_sync -type f \( -name '*.sh' -o -name 'orbvi-*' \) -exec sed -i 's/\r$//' {} +
```

## 2. 检查 X5 库

```bash
file -L board/vendor/x5/lib/libcam.so board/vendor/x5/lib/libvpf.so board/vendor/x5/lib/libhbmem.so board/vendor/x5/lib/libalog.so
```

四项都应为 **AArch64 ELF 动态库**。若显示 `ASCII text`，说明符号链接被复制成了文本。确认真实版本文件为 ELF 后，修复链接：

```bash
cd "$repo_dir/board/vendor/x5/lib"
file libcam.so.1.1.0 libvpf.so.1.0.0 libhbmem.so.1.0.0 libalog.so.1.0.1
ln -sfn libcam.so.1.1.0 libcam.so
ln -sfn libcam.so.1.1.0 libcam.so.1
ln -sfn libvpf.so.1.0.0 libvpf.so
ln -sfn libvpf.so.1.0.0 libvpf.so.1
ln -sfn libhbmem.so.1.0.0 libhbmem.so
ln -sfn libhbmem.so.1.0.0 libhbmem.so.1
ln -sfn libalog.so.1.0.1 libalog.so
ln -sfn libalog.so.1.0.1 libalog.so.1
cd "$repo_dir"
```

真实版本文件也不是 ELF 时，重新取得完整 BSP。这里修复的是构建机链接，不替换板卡厂家库。

## 3. 编译并打包

```bash
BUILD_DIR="$repo_dir/.build-all/board" bash ./board/build-board.sh
file "$repo_dir/.build-all/board/orbvi-usb-producer" "$repo_dir/.build-all/board/orbvi-usb-service"
```

两个产物都应为 `ARM aarch64`。脚本默认使用 AArch64 交叉编译器，并检查目标 glibc 2.35 兼容性。工具链不匹配时，设置实际 `CXX`、`SYSROOT` 后重编，不要跳过检查；其他匹配 BSP 可用 `HBN_ROOT` 指定。

编译成功后打包：

```bash
release_id="orbvi-nv12-$(date -u +%Y%m%dT%H%M%SZ)"
release_dir="$repo_dir/.build-all/releases/$release_id"
bash ./scripts/prepare_board_release.sh --release-id "$release_id"
(cd "$release_dir" && sha256sum -c SHA256SUMS)
printf 'release_id=%s\nrelease_dir=%s\n' "$release_id" "$release_dir"
```

校验应全部 `OK`。打包不连接、不启动板卡。换终端后，重新设置实际的 `release_id` 和 `release_dir`。

## 4. 确认 ADB 和板卡环境

```bash
adb devices -l
serial=308118a90a2d0883001414c800000240
adb -s "$serial" get-state
adb -s "$serial" shell 'uname -m; ls -l /run/x5-usb-gadget/bulk.sock /usr/hobot/lib/sensor/sc132gs_tuning.json'
```

上述是本次板卡序列号；换板时改为设备列表第一列，**不要填写 `YOUR_ADB_SERIAL`**。应输出 `device`、`aarch64`，socket 和 tuning 文件均应存在。

可以先 SSH 登录远程机载电脑，再在它的终端使用 ADB；X5 的 USB 必须实际插在该机载电脑上。厂家镜像还须提供 `ff/58/35` 数据接口和 `x5-bulkd`。本流程不刷机、不改 USB Gadget。

## 5. 备份、停止、部署

先退出 Windows 上位机、ROS2 接收器及其他抓流工具。已有服务时备份并停止；首次安装自动跳过：

```bash
backup_dir="$repo_dir/.build-all/deploy-backups/$release_id"
mkdir -p "$backup_dir"
if adb -s "$serial" shell 'test -x /userdata/orbvi-usb/service/orbvi-usb-service-ctl'; then
  adb -s "$serial" pull -Z /userdata/orbvi-usb/service "$backup_dir/service"
  bash ./scripts/board_service_ctl.sh --serial "$serial" stop
fi
bash ./scripts/board_service_ctl.sh --serial "$serial" --local-release "$release_dir" --release-id "$release_id" deploy
```

应看到远端校验全部 `OK` 和 `DEPLOYED (not started, autostart not enabled)`。两个 release 参数必须显式传入；发布目录须是新目录，旧版保留。

**上传或校验失败时不要 start。** 部署脚本会在校验前更新 `release.path`，失败后先排查或按第 9 节回退。若上传出现 EOF/断开，可用 `adb push -Z "$release_dir/." "/userdata/orbvi-usb/releases/$release_id/"` 补传，再到该远端目录运行 `sha256sum -c SHA256SUMS`。服务管理脚本也必须完整上传成功。

## 6. 配置并启动服务

下面整段由本机 Bash 作为一条 ADB 命令传给板卡，不必另进 `adb shell`：

```bash
adb -s "$serial" shell 'set -e
service_dir=/userdata/orbvi-usb/service
printf "%s\n" nv12-bulk > "$service_dir/producer.image-transport"
printf "%s\n" 10 > "$service_dir/producer.trigger-frequency-hz"
printf "%s\n" external-pps-uart > "$service_dir/producer.time-authority"
printf "%s\n" 1000000 > "$service_dir/producer.time-capture-uncertainty-ns"
release=$(cat "$service_dir/release.path")
"$release/orbvi-usb-service" --help
"$release/orbvi-usb-producer" --help'
bash ./scripts/board_service_ctl.sh --serial "$serial" start
bash ./scripts/board_service_ctl.sh --serial "$serial" status
```

正常待命输出包含：

```text
producer=stopped
state=idle
producer_trigger_frequency_hz=10
producer_image_transport=nv12-bulk
```

`idle` 不是失败。上位机点击“开始采集”，或启动 ROS2 接收器后，才应为 `streaming`。每次只能有一个数据接收器。已有有效的 USB 保存参数优先于上述服务默认值。

## 7. 启用上电自启动

本板由 `/etc/init.d/S99auto_startup` 调用 `/userdata/startup.sh`。第 6 节正常后执行：

```bash
bash ./scripts/board_service_ctl.sh --serial "$serial" enable-nv12-autostart
bash ./scripts/board_service_ctl.sh --serial "$serial" status
```

确认 `nv12_autostart=enabled`。命令不重启板卡；以后上电复用或初始化授时服务，再启动空闲常驻服务，不等待外部 PPS/RMC 锁定。已有自定义启动脚本时安装器可能拒绝覆盖，应先核对，不要强行替换。原入口备份为 `/userdata/startup.sh.pre-nv12`。

上位机停止采集后，完全断电再上电，检查自启动：

```bash
adb -s "$serial" wait-for-device
bash ./scripts/board_service_ctl.sh --serial "$serial" status
```

应为 `idle`；再连接上位机或启动 ROS2 验证采集。无需重新编译、deploy 或手动 start 服务。授时接线和 ntpd 配置见 [外部授时](EXTERNAL_TIME.md)。

## 8. 首次采集与参数保存

保证稳定供电后，先在 Windows 上位机选择 **640×544、5 Hz → 暂存参数 → 开始采集**。该档已在 USB2 实测，四路纯图像约 10.44 MB/s；满尺寸 1280×1088、10 Hz 约 83.56 MB/s，应使用 USB3 并重新验收。

```bash
adb -s "$serial" shell 'cat /sys/class/udc/*/current_speed'
bash ./scripts/board_service_ctl.sh --serial "$serial" --lines 100 logs
```

`high-speed` 是 USB2，`super-speed` 是 USB3。USB2 下 ROS2 默认拒绝连接，须按 [机载端 USB2 步骤](../host/README.md#usb2-低带宽联调)放开主机检查，并在板端保存低带宽参数。

| 操作或文件 | 用途 |
| --- | --- |
| 暂存参数 | 只改内存；下一次 START 使用，断电或服务重启不保留 |
| SAVE · 板端保存 | 写入 `/userdata/orbvi-usb/device-parameters.bin`，下次上电加载 |
| `service-state/producer.parameters.bin` | 本次 START 快照，不是开机恢复文件 |
| `service/release.path` | 当前程序发布目录 |
| `logs/nv12-startup.log` | 开机服务日志 |

要保留低带宽档，停止采集后暂存并点击 SAVE。部署新程序不主动覆盖保存参数。没有外部输入时，PPS 未见、RMC 未收到/过期、外部未锁定均属预期；“状态新鲜”仅表示状态回复及时，不表示已同步。

## 9. 日常管理与回退

以下按需使用，不是依次执行：

```bash
bash ./scripts/board_service_ctl.sh --serial "$serial" status
bash ./scripts/board_service_ctl.sh --serial "$serial" --lines 100 logs
bash ./scripts/board_service_ctl.sh --serial "$serial" stop
bash ./scripts/board_service_ctl.sh --serial "$serial" restart
bash ./scripts/board_service_ctl.sh --serial "$serial" disable-nv12-autostart
```

`stop` 停当前服务；`disable-nv12-autostart` 只取消以后开机自启。正常关闭接收器会停止采集，常驻服务保留待命。

已有第 5 节备份时，可回退程序版本。先退出所有接收器，在保留了 `backup_dir` 的终端执行：

```bash
previous_release=$(tr -d '\r\n' < "$backup_dir/service/release.path")
test -n "$previous_release"
bash ./scripts/board_service_ctl.sh --serial "$serial" stop
adb -s "$serial" shell "test -x '$previous_release/orbvi-usb-service' && printf '%s\n' '$previous_release' > /userdata/orbvi-usb/service/release.path"
bash ./scripts/board_service_ctl.sh --serial "$serial" start
bash ./scripts/board_service_ctl.sh --serial "$serial" status
```

这只回退发布指针。若服务脚本/配置也需回退，使用 `service` 备份恢复对应文件；保存参数和已运行的 ntpd 不随发布指针回退。

## 10. 本次遇到的问题

| 报错或现象 | 处理 |
| --- | --- |
| `Permission denied` | 使用本文的 `bash ./…sh`，不依赖脚本可执行位 |
| 无法创建 `/.build-all` | `repo_dir` 未赋值；先进入工程，再 `repo_dir="$PWD"` |
| `nv12 not handled in switch` | 源码旧，更新 `protocol/src/raw10.cpp` 后重编 |
| `ISO C++ prohibits anonymous structs` | 使用当前构建脚本，厂商头文件通过 `-isystem` 引入 |
| `.so: file format not recognized / syntax error` | 按第 2 节恢复符号链接，四个库一起检查 |
| `set: pipefail: invalid option name` | 修复 CRLF；只改脚本换行无需重编 ELF |
| `device 'YOUR_ADB_SERIAL' not found` | 使用第 4 节真实序列号 |
| `SERVICE_CTL_NOT_FOUND` | 尚未安装服务，先 deploy |
| `producer=stopped / state=idle` | 正常待命，接收器发 START 后才采集 |
| 已连接但无四目图像 | 查看 Producer 日志；检查供电、速率、板端参数和是否存在第二个接收器 |
| 新旧程序都连续停帧 | 本次完全断电、更换供电端口后恢复；先检查供电/线缆，再冷启动对照，不能仅凭降分辨率判断根因 |

## 验证范围

本次已实测 X5 开机服务，以及 Windows USB2 的 640×544/5 Hz 四目预览、四路 MP4、同组 PNG、30 秒 IMU 序号连续和参数/授时状态查询。已修复首图前控制应答等待、NV12 输出缓冲释放和图像后批量 IMU 会话 ID 绑定。

用户已确认 Jetson / Ubuntu 22.04 / Humble 上编译并启动 ROS2 节点；实际话题内容、频率与持续性仍按 [机载端话题检查](ROS2_TOPIC_CHECK.md)验收。检查 `/orbvi/image_group`、`/orbvi/imu0`、`/orbvi/diagnostics`，图像 best_effort、IMU reliable；升级消息定义时，下游程序也需重编译。外部 PPS/RMC 锁定、更高图像档位与长时间运行须单独验证。
