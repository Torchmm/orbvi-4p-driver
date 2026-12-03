# 外部 PPS＋串口授时与板端时钟回退

## 当前链路

```text
外部 PPS + 串口 RMC → 板端 ntpd → CLOCK_REALTIME
相机 CLOCK_MONOTONIC_RAW ─┐
IMU CLOCK_MONOTONIC ──────┴→ 采集时间映射 → USB → 原有 ROS2 业务话题
```

有外部有效授时就跟随；未接入、ntpd 未运行或失锁时继续使用板端 CLOCK_REALTIME 对应的采集时间。回退不会使用 PC 接收时间。板端系统时间未获外部校准时，其日期和绝对误差可能不准确。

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

默认 `time.selection_policy: device_or_board`：

| 状况 | 发布行为 | 标记 |
| --- | --- | --- |
| 没有外部输入 | 映射准备好后继续使用板端采集时间 | BOARD_CLOCK、SYSTEM_CLOCK，绝对时间有效位为 false |
| 外部锁定 | 使用外部校准后的板端采集时间 | UTC_LOCKED、EXTERNAL_PPS_UART，绝对时间有效位为 true |
| 丢失 PPS 或串口新鲜度 | 撤销外部锁定，回到板端时钟并继续发布 | 新同步代次，不宣称外部 UTC 可信度 |
| 恢复有效锁定 | 跟随外部时间 | 新同步代次 |
| 初始预热、时钟跳变或映射无效 | 丢弃不能正确标时的样本，重建后恢复 | 诊断继续输出 |

相机与 IMU 的时钟映射分别建立。系统时间正反向跳变、映射过期和锁定变化均管理同步代次；旧采集数据和旧代次队列不能套用新模型发布。校时可能改变日历时间，不能承诺跨校时边界绝无时间戳跳变。

图像组公共头和四帧头使用组内最新的映射采集时间；四路原始/映射时间保留在数组中。IMU 保留自身采样时间。它们不是同一采样频率，也不会强制对齐到某帧图像。

## 其他显式策略

| 参数 | 用途 |
| --- | --- |
| `require_device_sync` | 仅外部可信时间，未锁定/失锁时暂停数据发布 |
| `auto_device_or_host` | 兼容或回放时允许 PC 接收时间回退 |
| `legacy_monotonic_map` | 原有主机下包络映射，仅兼容用途 |

前两种设备采集时间策略 device_or_board / require_device_sync 拒绝 use_sim_time；仿真回放需显式选兼容策略。默认新鲜度上限 2500 ms、估计误差上限 5,000,000 ns；板端外部捕获不确定度默认预算 1,000,000 ns。预算不等于已经测得的精度。

板端 simulated-mcu、trusted-gnss、disabled 保留为显式兼容模式，不是默认回退机制。生产链路无需启动额外 time_sync 重新发布节点。

## 验证与版本

实机必须排除 PPS/RMC 固定一秒错配，并测量错误初始日期下首次锁定、分别拔除串口/PPS、恢复、正反向跳时、实际采集时钟身份和持续发布误差。GPIO417 相机触发与 PPS 授时是独立机制；见 [硬件注意事项](HARDWARE_NOTES.md)。

本地测试位于 `host/tests/native/`、`scripts/tests/test_external_time_service.sh` 和 `scripts/tests/test_userdata_startup.sh`。它们验证软件状态机和资源归属，不校验物理精度。

时间来源、状态编号与有效位见 [时间元数据](TIME_METADATA_PROTOCOL.md)。旧主机可能拒绝外部来源5或板端时钟状态5，应配套升级板端、公共库和主机；ROS 消息结构升级还需重编译下游订阅端。
