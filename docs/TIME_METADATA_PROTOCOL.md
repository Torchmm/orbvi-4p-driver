# 采集时间元数据

本文描述当前 X5US 图像 v2、IMU v3 及 ROS2 图像组使用的时间语义。行为与配置见 [外部授时](EXTERNAL_TIME.md)，公共帧边界见 [X5US 协议](X5US_V2_PROTOCOL.md)。

## 公共语义

元数据版本为1，包含状态、原始时钟域、来源、有效位、原始时间、映射时间、同步代次、新鲜度、估计误差和会话身份。共同触发或 FSYNC 有效不代表外部 UTC 可信。

| 状态值 | 名称 | 含义 |
| --- | --- | --- |
| 0 | UNSYNCED | 尚无可用采集时间映射 |
| 1 | PPS_LOCKED_SIMULATED | 模拟来源锁定，不是绝对 UTC |
| 2 | UTC_LOCKED | 外部可信时间锁定 |
| 3 | HOLDOVER | 保留给兼容路径的失锁状态 |
| 4 | INVALID | 映射无效 |
| 5 | BOARD_CLOCK | 有效映射到板端系统时钟，不宣称外部 UTC |

原始时钟域：1=BOARD_MONOTONIC_RAW，2=BOARD_MONOTONIC，3=BOARD_REALTIME，4=SENSOR_HARDWARE，5=GNSS_UTC，6=PTP。常用输入是相机1、IMU2。

来源：0=UNKNOWN，1=MCU，2=GNSS，3=PTP，4=SYSTEM_CLOCK，5=EXTERNAL_PPS_UART。枚举中的 PTP 来源不表示本工程已经接入 PTP。

| flags 位 | 含义 |
| --- | --- |
| 0 | absolute_time_valid |
| 1 | sensor_time_mapping_valid |
| 2 | camera_common_trigger_valid |
| 3 | imu_fsync_valid |
| 4 | PPS/UART paired |
| 5 | system clock disciplined |

映射有效时必须有非零映射时间、代次和会话身份。绝对时间有效要求 UTC_LOCKED 且来源为 GNSS/PTP/EXTERNAL_PPS_UART。BOARD_CLOCK 必须来源 SYSTEM_CLOCK、映射有效且不带绝对时间/PPS配对/受控系统时钟有效位。未知位或不一致组合被拒绝。

默认路径外部失锁时直接进入新的 BOARD_CLOCK 代次，而不是把旧 UTC 数据继续标成可信。BOARD_CLOCK 的 sync_age_ms 衡量本地时钟观察的新鲜度，外部锁定时衡量锁定证据的新鲜度；误差是软件估计及配置预算，不能作为实测精度。

## IMAGE payload v2

描述符共144字节，前64字节保留图像 v1 布局，像素紧随整个描述符。时间扩展偏移相对于 payload 起点，整数为小端：

| 偏移 | 长度 | 字段 |
| --- | --- | --- |
| 64 | 2 | 时间元数据版本 |
| 66、67、68 | 各1 | state、clock_domain、source |
| 69 | 3 | 保留零 |
| 72 | 4 | flags |
| 76 | 4 | 保留零 |
| 80、88、96 | 各8 | 原始时间、映射时间、sync_generation |
| 104 | 4 | sync_age_ms |
| 108 | 4 | 保留零 |
| 112 | 8 | estimated_error_ns |
| 120 | 16 | transport session ID |
| 136、140 | 各4 | 曝光时长 us、曝光有效标记0或1 |

偏移52的描述符 CRC 覆盖全部144字节，计算时该字段清零。像素 CRC 覆盖完整像素数据，包括平面填充。元数据 session 必须等于外层 session，原始时间必须匹配外层采集时间。图像 v1 无扩展，解码后的时间元数据版本为0。

## IMU payload v3

固定168字节，0～91字节保留 IMU v2 字段，扩展如下：

| 偏移 | 长度 | 字段 |
| --- | --- | --- |
| 92 | 2 | 时间元数据版本 |
| 94、95、96 | 各1 | state、clock_domain、source |
| 97 | 3 | 保留零 |
| 100 | 4 | flags |
| 104、112、120 | 各8 | 原始时间、映射时间、sync_generation |
| 128 | 4 | sync_age_ms |
| 132 | 4 | 保留零 |
| 136 | 8 | estimated_error_ns |
| 144 | 16 | transport session ID |
| 160 | 4 | 保留零 |
| 164 | 4 | 前164字节的 CRC32/ISO-HDLC |

SESSION 需声明 TimeMetadata capability 与 IMU v3。原始时间等于加速度/陀螺仪配对时间中的较早者；FSYNC 字段与有效位一致。旧 IMU v1/v2 可解析，但时间元数据版本为0，不能被默认设备选时策略当作可信映射。

## ROS2 图像组

`selected_time_source` 与设备来源不是同一个字段：0=HOST_FALLBACK（显式兼容接收时间），1=DEVICE_SYNC（外部可信时间），2=BOARD_CLOCK（本地板端采集时间），3=HOST_MAPPED（公共采集时间软映射到机载时间基准）。默认 `device_or_host_mapped` 在无外部授时时选择3，外部有效时选择1；不会以0补齐无效采集时间。设备元数据仍保留真实来源/有效位，软映射不设置绝对 UTC 有效位。`estimated_error_ns` 保留板端模型误差预算，不包含无法分离的单向 USB 软映射误差。

组保留四路 raw_timestamp_ns、synchronized_timestamp_ns、曝光信息与完整帧头。普通 Header 使用选定公共采集时间，数组保留每路差异。共享发布屏障管理相机与 IMU 的代次切换，拒绝旧队列跨代次混入。

CameraInfo 已移除，ImageFrame 增加独立 Header；ROS 消息变化与 USB payload 版本不是同一件事。下游 ROS 包需一起重编译。

## RAW8 UVC 兼容路径

保留 v2 基础元数据行和 TSM3 时间扩展，以及早期版本只读兼容。旧记录缺少扩展时只能按显式兼容策略使用。当前产品主路径为 NV12 Bulk，不以旧 UVC 元数据或验收记录证明新路径性能；细节以 `protocol/src/raw8_uvc.cpp` 和对应测试为准。
