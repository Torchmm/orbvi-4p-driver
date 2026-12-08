# 外部 PPS＋串口授时与 ROS2 时间戳选择

## 当前链路

```text
外部 PPS + 串口 RMC → 板端 ntpd → CLOCK_REALTIME
相机 CLOCK_MONOTONIC_RAW ─┐
IMU CLOCK_MONOTONIC ──────┴→ 采集时间映射 → USB → 原有 ROS2 业务话题
```

机载 ROS2 默认 `device_or_host_mapped`：外部授时有效时直接使用板端同步采集时间；否则以板端相机与 IMU 已统一的公共采集时钟为输入，共用一套到机载系统时间基准的映射。板端继续采集并生成元数据，ROS Header 的选择来源单独标记。

当前使用 ntpd 的 NMEA/PPS 驱动，尚未接入 PTP；也不会自动校准机载电脑的系统时钟。来源不必是 GNSS，MCU 等设备可以提供相同协议的有效输入。

## 输入与控制器

| 项目 | 默认值或要求 |
| --- | --- |
| 串口 | `/dev/ttyS1`，115200，8N1 |
| PPS | `/dev/pps1` |
| 只读 PPS 观察 | `/sys/class/pps/pps1/assert` |
| 串口报文 | 带正确校验和、有效日期时间、状态 A 的 NMEA RMC |
| ntpd refid | 控制器 GPS，Producer 观察 `.GPS.`，自定义时需保持一致 |

只给任意文本时间、仅 ZDA 或没有推进的旧 RMC，都不能作为本实现的有效串口新鲜度证据。PPS 极性、延迟补偿和 RMC 对应前一/当前/下一 PPS 秒，必须在实际输入端确认。

`board/time_sync/orbvi-time-ctl` 提供 configure/start/status/stop。Producer 的后台观察服务只读时钟、ntpq 和 PPS sysfs，不打开 UART/PPS 字符设备，也不自行修改系统时间。

- 有兼容厂家 ntpd：指定其实际配置文件，经设备别名、进程与配置检查后复用，不启动第二个写时钟进程；stop 不结束这个外部进程。
- 没有现有服务：先配置设备别名与配置，再显式启动控制器。初始校时允许大幅修正日期，正常运行由 ntpd 持续驯服系统时间。
- 其他时钟写入程序、UART/PPS 占用和 UDP123 冲突会阻止启动；失败时清理自身启动的进程。

发布包中的 orbvi-time-ctl 不会因打包就自动安装到 service 目录。将经过核对的控制器安装到 `/userdata/orbvi-usb/service/orbvi-time-ctl` 后，可在板端执行：

```sh
mkdir -p /userdata/orbvi-usb/time
export ORBVI_TIME_CONFIG=/userdata/orbvi-usb/time/ntp.conf
/userdata/orbvi-usb/service/orbvi-time-ctl configure
/userdata/orbvi-usb/service/orbvi-time-ctl start
/userdata/orbvi-usb/service/orbvi-time-ctl status
```

configure 不覆盖已有配置。复用厂家 ntpd 时不要按上述路径另建竞争配置，应把 ORBVI_TIME_CONFIG 指向该进程实际使用的配置。status 只检查进程，不代表已锁定 UTC。详细变量、设备别名与自启动标记见 [板端控制器说明](../board/time_sync/README.md)。

## 锁定、回退和恢复

外部锁定要求 ntpd 已选中有效 NMEA/PPS 参考、系统状态同步、PPS 序号持续推进，以及 ntpq clock variables 中 RMC 日历秒持续推进。查询超时为 500 ms，外部新鲜度限制为 2.5 秒。

默认 `time.selection_policy: device_or_host_mapped`：

| 状况 | 发布行为 | 标记 |
| --- | --- | --- |
| 没有外部输入，公共采集时间有效且软映射就绪 | 两路共用固定偏移，将采集时间转换到机载系统时间基准 | selected_time_source=3（HOST_MAPPED）；绝对 UTC 有效位仍为 false |
| 外部锁定且元数据有效、新鲜、误差在预算内 | 直接使用板端同步采集时间，不套用软映射偏移 | selected_time_source=1（DEVICE_SYNC） |
| 丢失外部锁定或时钟代次变化 | 用新代次重建共享软映射，旧代次数据拒绝进入新模型 | 预热期间暂不发布不能正确标时的数据 |
| 元数据无效/过期、采集映射未就绪 | 计入拒绝/等待诊断，不逐条补接收时间 | 原始数据时间语义不被替换 |

相机 SIF 的 MONOTONIC_RAW 与 IMU IIO 的 MONOTONIC 不能直接混用。板端已分别把采集时间转换为公共 CLOCK_REALTIME，对应元数据 `synchronized_timestamp_ns`；主机只用这一公共时钟建立共享偏移。

```text
Header时间 = 板端公共采集时间 + offset
初始offset = 校准窗口内 min(机载接收系统时间 - 板端公共采集时间)
```

默认至少32个观测且接收端 steady 时间跨度达到500 ms（`time.host_mapping_calibration_ms`）才冻结偏移。图像与 IMU 共用同一对象及偏移，USB 批量发送或线程调度不再直接改变 Header 的采样间隔。图像组及四帧使用组内最新采集时间的映射结果，IMU 使用自身采样时间；原始/板端同步时间数组不修改。

设备会话/同步代次变化、机载系统时钟明显跳变会重新校准，并在 `orbvi_4p_driver/time/board_to_host` 报告模型版本、ready、偏移、校准跨度和时钟跳变。等待计数 `host_mapping_waiting` 在启动预热时增加属于预期。来源/时钟基准切换可能产生时间轴跳变，下游 VIO 应重新开始相应测试。

这是单向 USB 软对齐，固定单向传输延迟与真实时钟偏移无法分离，不能宣称硬件 UTC/PTP 精度。为保持同一代次内采样间隔，偏移冻结后不按每条接收记录更新，也不持续拟合频率漂移；长时间运行需检查递送残差与时钟漂移，严格跨设备同步仍需外部授时。`estimated_error_ns` 是板端误差预算，不包含上述不可分离误差。

## 其他显式策略

| 参数 | 用途 |
| --- | --- |
| `require_device_sync` | 只发布外部可信采集时间 |
| `device_or_board` | 对照策略：外部有效时跟随，否则保留板端本地采集时间及日期 |
| `auto_device_or_host` | 兼容策略：外部无效时直接标接收时间，会把批量递送抖动带入 Header，不推荐用于 VIO |
| `legacy_monotonic_map` | 原有主机下包络映射/回放兼容路径 |

自动策略拒绝 `use_sim_time=true`。默认元数据新鲜度上限2500 ms、估计误差预算5,000,000 ns；预算不等于已测绝对精度。旧独立 YAML 和临时对照配置不会自动升级，需改为新策略或改用默认 launch 后重启。默认模型不回退到接收时刻，采集时间无效时诊断继续发布。

板端 simulated-mcu、trusted-gnss、disabled 保留为显式兼容模式。时间选择直接由接收节点完成，无需单独的重新发布节点。

## 验证与版本

实机必须排除 PPS/RMC 固定一秒错配，并测量错误初始日期下首次锁定、分别拔除串口/PPS、恢复、正反向跳时、实际采集时钟身份和持续发布误差。GPIO417 相机触发与 PPS 授时是独立机制；见 [硬件注意事项](HARDWARE_NOTES.md)。

本地测试位于 `host/tests/native/`、`scripts/tests/test_external_time_service.sh` 和 `scripts/tests/test_userdata_startup.sh`。它们验证软件状态机和资源归属，不校验物理精度。

时间来源、状态编号与有效位见 [时间元数据](TIME_METADATA_PROTOCOL.md)。旧主机可能拒绝外部来源5或板端时钟状态5，应配套升级板端、公共库和主机；ROS 消息结构升级还需重编译下游订阅端。
