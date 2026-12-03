# 板端程序编译、部署与维护

本文对应当前四目 NV12、10 Hz、外部授时优先并允许板端时钟回退的方案。机载电脑安装见 [机载电脑编译与部署](QUICKSTART_ZH.md)。以下是操作说明，不代表已在当前板卡上执行或验收。

## 1. 先区分命令在哪台设备执行

| 设备 | 环境 | 负责的工作 |
| --- | --- | --- |
| Linux 构建机 | Ubuntu，通常 x86_64 | 交叉编译板端 AArch64 程序、打包、通过 ADB 部署 |
| X5 板卡 | 厂家 AArch64 Linux 镜像 | 相机/ISP/IMU 采集、触发、时间映射和 USB 服务 |
| 机载电脑 | Ubuntu 24.04，amd64 或 arm64，ROS2 Jazzy | USB 接收和 ROS2 发布；可以兼任构建机 |

板卡不需要安装 ROS2。板端程序不能在 x86_64 电脑直接运行。本文标为“构建机”的命令在 Linux Bash 中执行，标为“板端 shell”的命令在 `adb shell` 中执行；不能直接把 Bash 命令粘贴到 Windows PowerShell。

若使用 Jetson 作为机载接收电脑，其 ROS2 程序应按 [机载电脑手册](QUICKSTART_ZH.md)编译。本文的 board/build-board.sh 生成的是 X5 板端程序；即便在 Jetson 上构建，也仍需匹配 X5 的 BSP 和目标 glibc，而不是为 Jetson 编译接收节点。

## 2. 准备 Linux 构建环境

### 2.1 安装交叉编译工具

在构建机执行：

```bash
sudo apt update
sudo apt install -y build-essential gcc-aarch64-linux-gnu \
  g++-aarch64-linux-gnu binutils file adb
aarch64-linux-gnu-g++ --version
aarch64-linux-gnu-g++ -dumpmachine
```

目标应为 `aarch64-linux-gnu`。编译器安装完成不代表与板卡 ABI 自动兼容，还需满足第 2.3 节。

将工程复制到 Linux，例如 `$HOME/src/orbvi-4p-driver`。保留 `board/`、`protocol/`、`scripts/` 的相对位置和 `board/vendor/x5/` 的完整内容，不要只复制 `board/src`。

```bash
repo_dir="$HOME/src/orbvi-4p-driver"
cd "$repo_dir"
chmod +x board/build-board.sh scripts/prepare_board_release.sh \
  scripts/board_service_ctl.sh
```

源码脚本使用 LF 换行。若从 Windows 复制后出现 `bash\r` 或 `bad interpreter`，检查传输工具是否改成 CRLF。后续步骤沿用 `repo_dir` 等变量，新终端需重新赋值。

### 2.2 检查 BSP 输入

默认 X5 BSP 在 `board/vendor/x5/`：

| 类型 | 必需文件 |
| --- | --- |
| 头文件 | `include/hbn_api.h`、`hb_camera_interface.h`、`hb_mem_mgr.h`、`isp_feature/isp_pattern.h` |
| 动态库 | `lib/libcam.so`、`libvpf.so`、`libhbmem.so`、`libalog.so` |

使用其他匹配镜像的 SDK 时通过 `HBN_ROOT=/absolute/path/to/x5-sdk` 指定，它必须包含上述 include/lib。主机接收程序不需要该 BSP。

库的无版本名称和部分 SONAME 名称是符号链接，例如 `libcam.so -> libcam.so.1.1.0`。应在 Linux 上用 Git 获取源码并保留这些链接；从 Windows 或压缩包复制后，不能只检查文件名是否存在，还要检查真实文件格式：

```bash
ls -l board/vendor/x5/lib/libcam.so
file -L board/vendor/x5/lib/libcam.so board/vendor/x5/lib/libvpf.so \
  board/vendor/x5/lib/libhbmem.so board/vendor/x5/lib/libalog.so
```

file 应识别为 AArch64 的 ELF 64-bit 动态库。如果显示 ASCII text，而文件内容只是另一个库的名称，表示符号链接被保存成了普通文本。此时链接器会报 `file format not recognized; treating as linker script` 和 `syntax error`；应获取当前仓库中已修正的符号链接，不能仅修 libcam.so 而遗漏其他库的入口与 SONAME 链接。

### 2.3 工具链与目标 glibc

当前脚本按板端 **glibc 2.35** 检查兼容性，带有 C23 strtol 重定向兼容头。编译器选择顺序是显式 `CXX`、系统 `aarch64-linux-gnu-g++-11`、系统 `aarch64-linux-gnu-g++`。

推荐使用匹配板卡镜像的厂家工具链和 sysroot，本仓库不附带完整工具链或系统 sysroot。sysroot 是目标系统的头文件、libc 和链接依赖目录，不等同于 BSP 的几份 `.so`。如果报 `requires glibc newer than ... 2.35`，切换匹配工具链/sysroot再编译，不应跳过检查或替换板卡 glibc。程序静态链接 libstdc++/libgcc，但仍依赖板端 glibc 和厂家库，不是完全静态程序。

## 3. 编译板端程序

在构建机仓库根目录，根据环境选择一种方式。

如果脚本直接执行时提示 `Permission denied`，先在实际工程根目录执行以下命令。通过 Bash 读取脚本不依赖脚本的可执行位，也避免 repo_dir 未设置时把产物目录指向根目录：

```bash
repo_dir="$PWD"
BUILD_DIR="$repo_dir/.build-all/board" bash ./board/build-board.sh
```

上面编译命令是一整行，行尾不要再加反斜杠。也可先 `chmod u+x board/build-board.sh`，再用下面的直接执行方式。仓库已记录该脚本为 100755，压缩包解压或跨系统复制后应使用 `ls -l board/build-board.sh` 核对实际权限。

方式 A：系统交叉工具链已与目标镜像兼容：

```bash
cd "$repo_dir"
BUILD_DIR="$repo_dir/.build-all/board" ./board/build-board.sh
```

方式 B：显式指定匹配工具链和 sysroot，将示例路径换成实际路径：

```bash
cd "$repo_dir"
CXX=/opt/x5-toolchain/bin/aarch64-linux-gnu-g++ \
SYSROOT=/opt/x5-sysroot \
HBN_ROOT="$repo_dir/board/vendor/x5" \
BUILD_DIR="$repo_dir/.build-all/board" \
  ./board/build-board.sh
```

这两种方式只生成本地文件，不连接板卡。主要产物如下：

| 产物 | 用途 | NV12 运行必需 |
| --- | --- | --- |
| `.build-all/board/orbvi-usb-producer` | 相机/ISP/IMU、触发、组帧、发送 | 是 |
| `.build-all/board/orbvi-usb-service` | START/KEEPALIVE/STOP、Producer 生命周期 | 是 |
| `.build-all/board/orbvi-sif-vsync-diag` | 专用硬件诊断 | 否 |
| 同目录 benchmark | 分阶段性能测试 | 否 |

不设置 BUILD_DIR 时，编译脚本默认输出到 `board/.build-board`，而打包脚本默认读取 `.build-all/board`，因此本文统一显式设置目录。NV12 不需要额外构建 RAW8 UVC daemon，也不需要替换实验性 `x5-bulkd-fast`。

```bash
file .build-all/board/orbvi-usb-producer .build-all/board/orbvi-usb-service
readelf -h .build-all/board/orbvi-usb-producer
readelf -d .build-all/board/orbvi-usb-producer
```

架构应为 AArch64。动态库搜索路径包含 `/usr/hobot/lib:/usr/hobot/lib/sensor`。在 x86 构建机上用 readelf 查看依赖；实际动态加载到板端验证，不要用主机 ldd 检查 AArch64 ELF。

## 4. 制作本地发布包

在构建机仓库根目录执行，记录打印出的版本 ID：

```bash
release_id="orbvi-nv12-$(date -u +%Y%m%dT%H%M%SZ)"
release_dir="$repo_dir/.build-all/releases/$release_id"
./scripts/prepare_board_release.sh --release-id "$release_id"
printf 'release_id=%s\nrelease_dir=%s\n' "$release_id" "$release_dir"
(cd "$release_dir" && sha256sum -c SHA256SUMS)
ls -l "$release_dir"
```

发布目录不能已存在。包包含 Producer、常驻服务、`orbvi-time-ctl`、授时说明、SHA256SUMS、构建信息和可用辅助程序；不包含 BSP 动态库、固件或 Gadget 安装器。部署入口会另外从当前源码上传服务管理脚本。

使用其他编译目录时，显式指定产物：

```bash
./scripts/prepare_board_release.sh \
  --producer /absolute/build/orbvi-usb-producer \
  --service /absolute/build/orbvi-usb-service \
  --release-id orbvi-nv12-custom-01
```

## 5. 连接板卡，确认首次安装的前提

### 5.1 选择 ADB 设备

在构建机执行，将占位值换成实际序列号：

```bash
adb devices -l
serial=YOUR_ADB_SERIAL
adb -s "$serial" get-state
adb -s "$serial" shell
```

板端 ADB 账户应有访问相机/IIO/GPIO 和写入 `/userdata` 的权限，通常使用厂家镜像提供的管理账户。以下在板端 shell 执行，只检查环境：

```sh
uname -m
date -u
ls -l /usr/hobot/lib/libcam.so* /usr/hobot/lib/libvpf.so* \
  /usr/hobot/lib/libhbmem.so* /usr/hobot/lib/libalog.so*
ls -l /usr/hobot/lib/sensor/sc132gs_tuning.json
ls -l /sys/bus/iio/devices
ls -l /dev/usb-ffs/x5-data
ls -l /run/x5-usb-gadget/bulk.sock
pidof x5-bulkd
exit
```

需要匹配的相机/IIO驱动、ISP tuning、GPIO417 和已启动的数据桥。`sc132gs_tuning.json` 是 ISP 图像处理配置，不是相机内外参；缺失时应从匹配厂家 BSP/镜像获取，工程不会生成它。硬件约束见 [硬件注意事项](HARDWARE_NOTES.md)。

### 5.2 新板卡与已有板卡的区别

- 已有本工程服务：先按第 6 节备份、停止旧服务，再升级。
- 没有本工程服务，但已有厂家 x5-data 数据通道：从第 7 节首次安装。
- 原厂新板没有 x5-data：先按该镜像的厂家流程完成 Gadget 集成，使 `/dev/usb-ffs/x5-data/ep0`、`ep1`、`ep2` 和 `bulk.sock` 可用，再安装应用。

数据接口契约是 vendor-specific `ff/58/35`，由厂家 x5-bulkd 连接 FunctionFS 与全双工 Unix socket。ADB 可用不代表数据接口已配置。本仓库没有面向任意镜像的一键刷机/Gadget 初始化安装器；[桥接说明](../board/bridge/README.md)讲的是实验性替代桥，不是首次安装脚本。部署 NV12 沿用匹配镜像的数据桥，不要直接切换 ConfigFS/UDC 或启动第二个桥。

同一时刻只能有一个相机/IMU Producer 和一个数据 socket 写入者。不要在常驻采集时再启动独立 Producer 或传输测试源。

## 6. 已有板卡升级：先备份、再停止

先退出机载电脑上的 ROS2 接收器；已配置主机 systemd 时先停止该服务，避免它重新发 START。以下在构建机执行：

```bash
./scripts/board_service_ctl.sh --serial "$serial" status
./scripts/board_service_ctl.sh --serial "$serial" --lines 200 logs
backup_dir="$repo_dir/.build-all/deploy-backups/$release_id"
mkdir -p "$backup_dir"
adb -s "$serial" pull /userdata/orbvi-usb/service "$backup_dir/service"
adb -s "$serial" shell \
  "mkdir -p '/userdata/orbvi-usb/backups/$release_id' && cp -a /userdata/orbvi-usb/service '/userdata/orbvi-usb/backups/$release_id/service'"
./scripts/board_service_ctl.sh --serial "$serial" stop
```

备份包含旧 release.path、服务脚本、图像/帧率/时间配置。旧 release 二进制目录也必须保留。首次安装没有 service 目录时跳过本节；服务未运行时 status 可能返回非零，查看输出判断。

## 7. 上传程序和服务脚本

在构建机执行：

```bash
./scripts/board_service_ctl.sh --serial "$serial" \
  --local-release "$release_dir" \
  --release-id "$release_id" deploy
```

必须显式传入两个 release 参数，脚本保留的旧版默认名称不适合本次发布。deploy 依次创建新 release 目录、上传文件和服务脚本、写 release.path、在板端校验 SHA256SUMS。应看到各项 OK 和 `DEPLOYED (not started, autostart not enabled)`。

脚本在远端校验之前已更新指针。若上传或校验失败，保持服务停止，检查文件或按第 11 节恢复，不能把失败当作部署成功。deploy 不启动采集、不启用自启动、不安装 BSP、不安装或切换 Gadget。

```text
/userdata/orbvi-usb/
  releases/<release-id>/    # 二进制、授时控制器、校验和
  service/                 # release.path、服务脚本、producer.* 配置
  service-state/           # PID、当前状态、采集代次
  logs/                    # 服务和各次 Producer 日志
  backups/<release-id>/     # 第 6 节创建的旧 service 备份
```

## 8. 配置 NV12、10 Hz 和授时观察

在构建机用 `adb -s "$serial" shell` 进入板端，然后执行：

```sh
service_dir=/userdata/orbvi-usb/service
printf '%s\n' nv12-bulk > "$service_dir/producer.image-transport"
printf '%s\n' 10 > "$service_dir/producer.trigger-frequency-hz"
printf '%s\n' external-pps-uart > "$service_dir/producer.time-authority"
printf '%s\n' 1000000 > "$service_dir/producer.time-capture-uncertainty-ns"
release=$(cat "$service_dir/release.path")
"$release/orbvi-usb-service" --help
"$release/orbvi-usb-producer" --help
exit
```

`--help` 检查二进制能否动态加载，不开始采集。若缺库或提示 GLIBC 版本不符，先修复工具链/BSP。板端有 ldd 时可用它检查实际 release 下的 Producer，不应直接覆盖厂家库。

| 配置 | 作用 |
| --- | --- |
| nv12-bulk | VIN→ISP→完整 NV12；仅改主机 YAML 不会切换板端 |
| 10 | GPIO417 每秒触发 10 次，1 ms 脉冲；已有配置文件优先于程序默认值 |
| external-pps-uart | 有效外部授时优先，否则映射到板端系统时钟 |
| 1000000 | 外部捕获误差预算 1 ms，不是实测精度 |

传感器/MIPI 外触发配置保留的 30 Hz 标称值不是当前输出频率，实际帧率由 GPIO 触发控制。修改文件后需受控重启常驻服务。主机还应保持 `time.selection_policy: device_or_board`，允许无外部授时继续发布。

## 9. 启动和确认采集

在构建机执行：

```bash
./scripts/board_service_ctl.sh --serial "$serial" start
./scripts/board_service_ctl.sh --serial "$serial" status
./scripts/board_service_ctl.sh --serial "$serial" --lines 200 logs
```

此时服务等待主机 START，`state=idle`、Producer 未启动是正常的。status 应显示 `producer_image_transport=nv12-bulk` 和 `producer_trigger_frequency_hz=10`。机载电脑按 [主机手册](QUICKSTART_ZH.md)启动后，再查应进入 streaming，Producer 开始采集。

主机正常退出后 Producer 停止，常驻服务通常保留等待下次 START。管理整个服务时，按需选择：

```bash
# 完全停止板端常驻服务
./scripts/board_service_ctl.sh --serial "$serial" stop
# 或者：修改配置后受控停止再启动
./scripts/board_service_ctl.sh --serial "$serial" restart
```

不要在计划保持停止时紧接着执行 restart，不要按进程名无差别终止厂家服务。主机失联有租约超时保护，日常仍应正常退出接收器。

## 10. 可选：外部授时和开机启动

### 10.1 没有外部授时也能先运行

先跑通采集，再接 PPS/RMC。没有输入时无需额外时间转发节点，映射准备好后继续使用板端系统时间对应的采集时间。板端日期错误会反映到话题时间戳，不能视为已校准 UTC。

### 10.2 安装外部授时控制器

发布包不会自动把 orbvi-time-ctl 安装到 service。确认现有 ntpd、UART/PPS 归属后，在板端 shell 安装：

```sh
service_dir=/userdata/orbvi-usb/service
release=$(cat "$service_dir/release.path")
cp "$release/orbvi-time-ctl" "$service_dir/orbvi-time-ctl"
chmod 0755 "$service_dir/orbvi-time-ctl"
```

只有在没有现有兼容 ntpd、已准备好 `/dev/ttyS1`、`/dev/pps1` 和板端 ntpd/ntpq 时，才继续以下新建配置流程：

```sh
mkdir -p /userdata/orbvi-usb/time
export ORBVI_TIME_CONFIG=/userdata/orbvi-usb/time/ntp.conf
/userdata/orbvi-usb/service/orbvi-time-ctl configure
cat "$ORBVI_TIME_CONFIG"
/userdata/orbvi-usb/service/orbvi-time-ctl start
/userdata/orbvi-usb/service/orbvi-time-ctl status
ntpq -n -c peers -c rv -c cv
cat /sys/class/pps/pps1/assert
```

start 允许 ntpd 校正系统时间，包括首次大幅校时。已有厂家 ntpd 应将 ORBVI_TIME_CONFIG 指向其真实配置并复用，不能另启竞争服务。status 仅检查进程，不等于外部时间锁定。有效 RMC、PPS 秒对应关系、设备别名和持久环境详见 [外部授时](EXTERNAL_TIME.md)与[控制器说明](../board/time_sync/README.md)。

### 10.3 统一开机启动：授时与空闲常驻服务

当前 NV12 方案采用 **开机启动服务、收到 START 后才采集**。USB 物理连接本身不触发相机或 IMU；机载 ROS2 接收器启用控制通道后发送 START/KEEPALIVE，正常退出发送 STOP，失联后由租约停止采集。

对于已确认由 `/etc/init.d/S99auto_startup` 调用 `/userdata/startup.sh` 的板卡，先完成第 9 节手动启动验证，再在 Jetson/构建机仓库根目录执行：

```bash
bash ./scripts/board_service_ctl.sh --serial "$serial" enable-nv12-autostart
bash ./scripts/board_service_ctl.sh --serial "$serial" status
```

入口会上传启动脚本和管理工具，检查当前 release 支持 NV12/10Hz、备份原有无业务逻辑的启动文件，再安装开机入口。已有自定义启动逻辑或 RAW8 自启动时会拒绝覆盖，需先核对现场配置。原来的 enable-autostart/disable-autostart 仍用于 RAW8。

此操作只设置后续开机行为，不重启板卡或当前采集服务。当前已部署的配套二进制可继续使用，不需要为自启动重新编译 C++。本板 ADB 仅支持 PTY，入口使用 `adb push` 上传脚本，再用普通 `adb shell` 调用，不使用 `-T` 或经 ADB 标准输入传送多行脚本。

开机顺序如下：

1. 厂家启动 USB Gadget、ADB、x5-bulkd；
2. NV12 开机入口复用已运行的 ntpd；若没有 ntpd，则尝试通过 orbvi-time-ctl 配置/启动授时；
3. 不等待 PPS/RMC 锁定；授时初始化失败时记录日志并继续板端时钟模式；
4. 启动常驻服务，状态为 idle、Producer 为 stopped，等待机载电脑的 START。

授时配置默认持久保存于 `/userdata/orbvi-usb/time/ntp.conf`，运行状态放在 `/run/orbvi-time`；已有 external-time.env 优先。不会修改已运行的厂家 ntpd，也不会启动第二个时钟写入进程。ntpd 运行不等于锁定，外部输入接入后仍须按授时手册验证 PPS、RMC 和时间来源。

启用标记为 `service/nv12.autostart.enabled`，日志为 `logs/nv12-startup.log`。原入口保存在 `/userdata/startup.sh.pre-nv12`。检查新启动日志：

```bash
adb -s "$serial" shell tail -n 100 /userdata/orbvi-usb/logs/nv12-startup.log
```

验证冷启动时先记录 boot_id，再通过 Linux shell 重启板端；部分厂家 ADB 不实现 adb reboot：

```bash
adb -s "$serial" shell cat /proc/sys/kernel/random/boot_id
adb -s "$serial" shell reboot
sleep 3
adb -s "$serial" wait-for-device
sleep 10
adb -s "$serial" shell cat /proc/sys/kernel/random/boot_id
bash ./scripts/board_service_ctl.sh --serial "$serial" status
```

重启前后的 boot_id 应不同。确认 nv12_autostart=enabled、nv12-bulk、10Hz 和 idle，启动机载 ROS2 接收器后才应变为 streaming。不要只凭旧 PID 文件或旧日志判断重启成功。

取消后续开机自启动：

```bash
bash ./scripts/board_service_ctl.sh --serial "$serial" disable-nv12-autostart
```

取消只影响后续启动；当前服务由 stop 命令另行管理。当前模式保持主机控制，机载配置应保留 `usb.control.enabled: true`。

## 11. 回滚版本

先停止主机接收/自启动服务，再停止板端常驻服务。下面在板端 shell 执行，适用于第 6 节已创建备份的升级；把 YOUR_NEW_RELEASE_ID 换成本次升级 ID：

```sh
base=/userdata/orbvi-usb
backup="$base/backups/YOUR_NEW_RELEASE_ID/service"
test -f "$backup/release.path" || exit 1
old_release=$(cat "$backup/release.path")
test -x "$old_release/orbvi-usb-service" || exit 1
test -x "$old_release/orbvi-usb-producer" || exit 1
failed_service="$base/service.failed-$(date -u +%Y%m%dT%H%M%SZ)-$$"
test ! -e "$failed_service" || exit 1
mv "$base/service" "$failed_service"
cp -a "$backup" "$base/service"
"$base/service/orbvi-usb-service-ctl" start
"$base/service/orbvi-usb-service-ctl" status
```

这样恢复旧指针、脚本和配置，新配置保留在 service.failed 目录。回滚失败时先检查目录和日志，不要同时启动两份服务。ntpd 是独立进程，恢复文件不等于回滚其运行状态，应按原归属另外处理。

主机也要恢复匹配的旧安装版本。首次安装没有旧版时停止服务即可保留现场，不涉及刷回厂家系统。

## 12. 故障定位与实机验收

| 现象 | 检查 |
| --- | --- |
| 执行构建脚本 Permission denied | 在工程根目录用 bash ./board/build-board.sh 执行，或 chmod u+x 后直接执行；先将 repo_dir 设为当前工程绝对路径 |
| 链接 BSP 时 file format not recognized / syntax error | 用 file -L 检查 .so；若是仅含目标文件名的文本，拉取符号链接修复并核对所有库入口 |
| ELF 无法运行 | AArch64、glibc、BSP/sensor 库及权限；先在板端执行 --help |
| ADB 有设备但 ROS 找不到 USB | ADB 与 ff/58/35 是不同接口，检查 Gadget、数据桥和主机权限 |
| USB2/480M | 检查线缆、接口和供电，确认 SuperSpeed 后再验收 |
| idle 没有 Producer | 主机未发 START 或未连上；主机未运行时正常 |
| streaming 无图像组 | 模式、ISP tuning、四路相机、GPIO417、IIO、socket 归属和日志 |
| 话题无回调 | 图像订阅 best_effort、IMU reliable，ROS_DOMAIN_ID 和网络/中间件配置兼容 |
| 没有 CameraInfo/独立图像话题 | 默认只发布 ImageGroup、IMU、diagnostics，符合当前设计 |
| 无外部授时却不发布 | 是否误选 require_device_sync；时间映射是否预热/失效/重建 |
| CRC、序号缺口、队列丢弃 | 同时保存两端日志、负载、温度、USB状态，区分传输和处理积压 |

最终验收记录四路 camera_id、尺寸/步长/NV12长度、10 Hz 触发与组频率、IMU连续性、QoS、CRC/序号/队列计数、CPU/内存/温度，以及开始停止、重连、服务重启和冷启动。授时覆盖无输入启动、锁定、单独断 PPS/串口、恢复和正反向跳时，并排除固定一秒错配。

兼容脚本 validate_ros_usb.sh、validate_ros_usb_soak.sh、validate_ros_replay.sh 仍针对 RAW8/RAW10 的独立 image_raw，不能直接用于默认 NV12 ImageGroup 验收。validate_usb_transport.sh 使用专用数据源，不能与正式 Producer 同时运行。旧长测、纯传输和本地测试均不能替代当前链路实机验收。
