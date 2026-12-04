# ORBVI Windows 上位机

Windows 10/11 x64 的原生 C++17 上位机，通过 USB 直接连接板卡。界面使用 Win32，USB 使用系统 WinUSB，MP4 使用 Windows Media Foundation，PNG 使用 WIC。程序为单个 `OrbviControl.exe`，静态链接 MSVC 运行库；运行时无需 Qt、.NET、Python、FFmpeg、ROS2 或 X5 BSP。

## 已实现功能

- 发现、连接、断开 USB 设备。连接保持 IDLE；点击“开始采集”才发送 START，独立线程每秒续租；停止、断开和正常关闭时结束采集并收尾录像。USB 异常后不自动恢复采集。
- 四目彩色预览，按图像实际宽高等比例显示；板端已旋转，上位机不再旋转。预览最多宽 640 像素，截图和视频保留完整传输分辨率。
- 读取参数、按相机或四路联动编辑、暂存、板端持久化保存。显示 pending / saved / startup 的独立版本和保存不确定状态，写入使用版本比较，冲突或超时会报错。
- 相机触发频率、IMU 频率、九档分辨率、曝光模式、曝光时间、模拟增益、数字增益。四路共用帧率和分辨率，曝光和增益可单独设置。
- 四路 H.264 MP4＋逐帧时间戳 CSV＋IMU CSV，可单独录 IMU；同一完整图像组的四张全分辨率 PNG＋元数据。
- PPS 曾到达/当前新鲜、RMC 新鲜、板端时间、ntpd 锁定、外部授时锁定分别显示。状态超过 2.5 秒未刷新即失效；模拟信号明确标注，不能作为真实外部锁定。
- IMU 数值、采集速率、USB 吞吐、协议/序号错误、预览丢弃、录像队列丢弃、写盘错误和可滚动日志。

不提供 CameraInfo、内外参、SLAM 或雷达功能。板端自身授时、启动采集和 ISP 配置仍由现有板端服务负责；上位机查询和控制该服务。

## 首次使用

1. 将本项目配套板端固件编译部署并启动常驻服务，保持 `nv12-bulk`，板端启动后应为 `idle`。必须使用包含 GET/SET/SAVE/TIME 与九档分辨率扩展的配套版本。板端不需要安装本上位机。
2. Windows 通过 USB 3.0 数据线直接连接板卡；关闭会占用相同数据接口的其他接收程序。
3. 为 **ff/58/35 数据接口**安装匹配的 WinUSB 驱动，并注册设备接口 GUID；保留 ADB 接口和 USB 复合父设备原驱动。当前实机数据接口为 X5 Custom Bulk / MI_02；缺驱动会显示 Code 28，并禁用连接。详见 [USB 驱动和实机验收](docs/USB_DRIVER.md)。程序不会自动安装或更换驱动，发布包不包含签名驱动。
4. 运行 `OrbviControl.exe`，点击刷新、选择真实设备、连接。读取参数和授时状态后仍保持空闲。
5. 修改参数后依次点击“暂存参数”→“SAVE · 板端保存”。保存成功代表配置已持久化，下次 START 或重启后的 START 使用该配置；startup 是供给采集进程的配置快照，不是实时传感器读回。无需为每次修改重启整块板卡。
6. 点击“开始采集”。需要改参数时先停止，再暂存、保存并重新开始。没有外部 PPS/RMC 时仍可采集，状态显示板端时钟和未锁定。
7. 选择输出父目录及 MP4/IMU 选项，点击录制；每次创建独立子目录。先结束录制再关闭程序，让 MP4 完成封装；截图保存最近的完整四目组。

默认板端配置为 **1280×1088、10 Hz**；连接后以板端读回配置为准，不会擅自覆盖已保存的设置。

| 参数 | 可选值/范围 | 说明 |
| --- | --- | --- |
| 单目宽×高 | 1280×1088、1200×1020、1120×952、1040×884、960×816、880×748、800×680、720×612、640×544 | 四路同档；板端旋转和缩放 |
| 相机触发 | 1–30 Hz | 默认 10 Hz，实机最高持续速率需验收 |
| IMU | 1–4000 Hz | 实际可用频率受板端 IIO 驱动限制 |
| 曝光模式 | BSP 默认、自动、手动 | 手动时间不得超过帧周期；自动/BSP 模式下手动时间与增益不用于固定曝光 |
| 曝光时间 | 1–1000000 µs | 同时受帧周期和传感器限制 |
| 模拟/数字增益 | 1000–256000 | 1000 表示 1×，实际硬件范围可能更窄 |

录制默认每路 12 Mbps，可设置编码码率。MP4 使用有损 H.264，用于日常回看；原始 NV12 不作为额外文件保存。时间戳和 IMU 以 CSV 保存，视频播放时间基于采集时钟，UTC 校时跳变不会直接拉伸视频。详见 [录像与截图格式](docs/RECORDING.md)。

## 编译环境与命令

安装 Visual Studio 2022 或 Build Tools 2022，选择“使用 C++ 的桌面开发”，包括 MSVC v143 和 Windows 10/11 SDK；安装 CMake 3.20+ 并加入 PATH。无需安装第三方库或包管理器。构建会引用仓库中的 `protocol/` 与三个可移植的板端编码/参数辅助源文件，不能只复制 `app/` 单独编译。

在仓库根目录打开 PowerShell：

```powershell
powershell -ExecutionPolicy Bypass -File .\app\build.ps1
```

默认执行 Release 编译和五组自动化测试，生成 `.build-all/windows-app/Release/OrbviControl.exe`。此命令不连接板卡、不修改 USB 驱动、不部署固件。Debug 构建加 `-Configuration Debug`；仅为快速编译可加 `-SkipTests`。

编译、测试、隐藏演示验收，并打包可分发文件：

```powershell
powershell -ExecutionPolicy Bypass -File .\app\build.ps1 -Smoke -Package
```

发布输出为 `dist/OrbviControl-windows-x64/` 和相邻 ZIP，含 EXE、说明、SHA256SUMS。解压后直接运行。Windows N 版本若缺少 H.264/MP4 媒体组件，需要补齐 Media Feature Pack；程序会显示媒体组件/编码错误。

也可手动构建：

```powershell
cmake -S app -B .build-all/windows-app -G "Visual Studio 17 2022" -A x64
cmake --build .build-all/windows-app --config Release --parallel 4
ctest --test-dir .build-all/windows-app -C Release --output-on-failure
& .\.build-all\windows-app\Release\OrbviControl.exe
```

## 无硬件演示和软件验收

```powershell
& .\.build-all\windows-app\Release\OrbviControl.exe --demo
& .\.build-all\windows-app\Release\OrbviControl.exe --smoke "$PWD\.build-all\app-smoke-001"
```

`--demo` 只连接明确标注的演示设备，仍需手动开始。演示生成真实协议帧，参数保存于 `%LOCALAPPDATA%/OrbviControl/demo-parameters.bin`，与真实板卡独立；可用环境变量 `ORBVI_APP_STATE_DIR` 改为隔离目录。模拟来源同时写入 CSV、JSON 和界面。

`--smoke` 自动隐藏运行：验证连接空闲、点击 START、四路预览、MP4＋IMU、PNG、录像收尾、STOP 及按钮门控；输出窗口 PNG 和 `smoke-result.json`。每次使用新目录。自动验收不替代真实 USB、PPS/RMC 接入、长期吞吐和拔插验收。更多界面操作和命令行参数见 [界面说明](docs/UI.md)。

## 低带宽实机调试

先关闭其他占用 ORBVI 数据接口的程序。连接后选择 `640×544`、`5 Hz`，点击“暂存参数”，再开始采集；不点击 SAVE，重启板卡后仍使用原来保存的设置。四路 NV12 的纯图像数据约为 10.44 MB/s，实际链路还包含协议和 IMU 数据。分辨率和帧率降低只减少传输量，不能保证修复传感器或 ISP 启动故障。

启用测试目标的源码构建还提供显式实机验收工具（不随日常上位机自动运行）：

```powershell
& .\.build-all\windows-app\Release\orbvi_verify_capture.exe --run --profile 8 --fps 5 --seconds 12 --output "$PWD\artifacts\hardware-low-bandwidth-001"
```

运行前关闭 GUI，并为每次验收指定新的输出目录。该命令会暂存参数、START、等待真实四目预览与 IMU、录制和截图，最后 STOP；不会执行 SAVE。只有整套实机验收通过才生成成功的 `result.json`。演示模式的成功结果不能替代这项验证。

## 源码

- `src/controller.cpp`：异步操作、控制应答匹配、参数版本、采集所有权和独立续租。
- `src/winusb_transport.cpp`：SetupAPI 枚举、复合接口校验、有序重叠接收和取消收尾。
- `src/recording.cpp`：后台有界队列、Media Foundation MP4、CSV/JSON、WIC PNG。
- `src/window.cpp`：原生中文界面、四路预览、参数、授时、日志和隐藏软件验收。
- `src/demo_transport.cpp`：显式模拟设备，复用板端协议编码器和参数持久化逻辑。
- `tests/`：图像/参数、控制流程与故障、USB 边界、九档真实 MP4/PNG 解码回验。
