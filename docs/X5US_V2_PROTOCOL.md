# X5US v2 数据与控制协议

本文以 `protocol/include/orbvi_usb/`、`protocol/src/` 和板端 WireEncoder 为准。协议测试证明编解码与状态机，不证明任何指定板卡已部署或达到目标吞吐。

## 1. USB 与桥接边界

常用 VID 为0x3652，PID为0x1056/0x1055。接收端按 vendor 接口 class/subclass/protocol `ff/58/35` 发现 Bulk 端点，不把某个接口编号或端点地址当成永久 API。ADB 不是图像数据接口。

板端 Producer 默认向现有 `x5-bulkd` 的 Unix stream socket 写数据。数据桥不解析 X5US；USB transfer、socket write/read 都不是协议消息边界。Bulk IN 传数据与控制响应，Bulk OUT 使用单独的 X5UC 请求帧。

## 2. v2 帧边界

```text
COBS(56字节公共头 + payload) 00
```

每次连接数据 socket 创建新的非零128位 session ID，首先发送一个零分隔符，再发送 sequence=0 的 SESSION_INITIAL。前导零清除旧连接残留的半帧。之后的记录使用会话内全局 uint64 序号，周期 SESSION 也占用序号。

主机只在有效 SESSION 后接收数据。新会话清理半组、队列和连续性状态；工作项附带内部会话代次，防止已取出的旧任务跨会话发布。丢失/插入分隔符、错误 CRC、过长帧都按边界丢弃恢复，不在 COBS 数据内部扫描 X5US 魔数。

## 3. 公共头

全部整数为小端，头固定56字节，后接恰好 payload_size 字节。

| 偏移 | 长度 | 字段 |
| --- | --- | --- |
| 0 | 4 | ASCII X5US |
| 4、5、6、7 | 各1 | version=2、type、flags、header_size=56 |
| 8 | 4 | payload_size |
| 12 | 4 | header CRC32/ISO-HDLC |
| 16、24 | 各8 | record sequence、类型对应的原始采集时间 ns |
| 32 | 16 | session ID |
| 48 | 4 | payload CRC32/ISO-HDLC |
| 52 | 4 | 保留零 |

头 CRC 覆盖全部56字节，计算时偏移12字段清零；payload CRC 覆盖全部 payload。CRC 使用反射多项式0xEDB88320、初值/最终异或0xFFFFFFFF，测试向量123456789为0xCBF43926。全局 payload 上限64MiB，另有更严格的按类型限制。

| type | 含义 | 当前用途 |
| --- | --- | --- |
| 0 | SESSION | 连接和格式协商 |
| 3 | IMU | 当前主路径 payload v3；兼容v1/v2 |
| 4 | IMAGE | 当前主路径 payload v2；兼容v1 |
| 0x80 | COMMAND | Bulk IN 上的控制响应 |

MJPEG=1、VIO=2 是保留的兼容类型，不代表默认链路提供压缩视频或位姿估计。flags bit0 仅用于 sequence=0 的初始 SESSION，普通记录 flags 为0。

## 4. SESSION payload v1

固定64字节：

| 偏移 | 长度 | 字段 |
| --- | --- | --- |
| 0、4 | 各4 | payload version=1、capabilities |
| 8 | 8 | boot 范围的 Producer generation |
| 16 | 16 | boot ID |
| 32、40 | 各8 | Producer 起始 MONOTONIC 时间、组时间容差 ns |
| 48、52 | 各4 | camera mask、最大 payload |
| 56、60 | 各4 | 图像 payload version、IMU payload version |

Capability bits：IMAGE=0、IMU=1、VIO=2、FOUR_CAMERA_FSYNC=3、PERIODIC_SESSION=4、TIME_METADATA=5。字段与能力必须一致；四目共同触发要求 mask=0xf 和非零时间容差。图像 v2 / IMU v3 需要 TimeMetadata 能力。

## 5. IMAGE

v1 描述符64字节；v2 描述符144字节，复用前64字节并添加时间/曝光元数据。像素从整个描述符之后开始，必须按 payload_version 计算偏移。

| 偏移 | 长度 | 公共图像字段 |
| --- | --- | --- |
| 0、4、8、12 | 各4 | payload version、camera ID、frame ID、group ID |
| 16、20、24、28 | 各4 | width、height、stride、pixel format |
| 32、36 | 各4 | data_size、flags |
| 40 | 8 | BSP sys_timestamps |
| 48、52 | 各4 | 像素 CRC、描述符 CRC |
| 56、60 | 各4 | color filter、已应用的像素方向 |

flags bit0/bit1 表示像素/描述符 CRC，均必须存在。描述符 CRC 将偏移52字段置零后覆盖整个描述符；像素 CRC 包括填充。原始采集时间在外层公共头中。

Pixel format：1=RAW10_LE16（低10位）、2=RAW10_MIPI_PACKED、3=RAW8、4=RAW10_LE16_MSB（高10位）、5=NV12。Color filter：0=unknown、1=mono、2=RGGB、3=GRBG、4=GBRG、5=BGGR。Direction：0=native、1=90°顺时针、2=180°、3=270°顺时针，描述已存储像素，不是要求主机再次旋转。

NV12 为全部 Y 行后接 height/2 行交织 UV，wire 中两个平面共享 stride；宽高与 stride 为正偶数，stride不小于width，data_size恰好为stride×(height+height/2)，color filter为unknown。单图像数据上限为16MiB，ROS 视图工具的分配上限不能当成wire上限。

v2 扩展的偏移和校验见 [时间元数据](TIME_METADATA_PROTOCOL.md)。ROS 消息另有独立 Header 和字段布局，不是 USB payload 的内存直接映射。

## 6. IMU

v1 为36字节：版本/状态、float32加速度XYZ（m/s²）、角速度XYZ（rad/s）、温度。v2 为96字节，增加配对和 FSYNC 信息；v3 为168字节，在v2前92字节后加入时间元数据和新的尾部CRC。

| 偏移 | 长度 | v2/v3 公共字段 |
| --- | --- | --- |
| 0、4 | 各4 | payload version、status |
| 8、20 | 各12 | 加速度XYZ、角速度XYZ |
| 32、36 | 各4 | 温度float32、保留零 |
| 40、48、56、64、72 | 各8 | 样本序号、加速度时间、角速度时间、FSYNC时间、sensor ticks |
| 80、84 | 各4 | FSYNC序号、代次 |
| 88、90、91 | 2/1/1 | FSYNC delta ticks、事件、保留零 |

status bit0=FSYNC有效，bit1=配对验证有效。无有效FSYNC时其关联字段必须为零。v2在偏移92保存前92字节CRC；v3扩展与偏移164的CRC见 [时间元数据](TIME_METADATA_PROTOCOL.md)。加速度和角速度保留各自时间，外层时间为配对中的较早者。

## 7. 控制请求 X5UC

Bulk OUT 请求固定40字节，不使用上述COBS数据帧：

| 偏移 | 长度 | 字段 |
| --- | --- | --- |
| 0 | 4 | ASCII X5UC |
| 4、5、6 | 1/1/2 | version=1、opcode、size=40 |
| 8 | 8 | 非零 request ID |
| 16、20 | 各4 | camera mask、flags |
| 24 | 8 | maximum skew ns |
| 32、36 | 各4 | lease timeout ms、前36字节CRC |

Opcode 1=START、2=STOP、3=KEEPALIVE、4=STATUS 保持原语义。START 的 flags 保留外部触发、软件触发、RAW10 打包语义；传输模式仍由板端服务配置。新增 5=GET_PARAMETERS、6=SET_PARAMETER、7=SAVE_PARAMETERS、8=GET_TIME_STATUS。

原命令响应仍为 X5US COMMAND 记录、40 字节 v1 payload。新命令使用 v2 payload，不改变外层帧或 X5UC 请求版本。旧固件无法响应新命令；超时不能判定写入成功。

### 7.1 参数请求

| 命令 | camera mask（16） | flags（20） | uint64（24） | uint32（32） |
| --- | --- | --- | --- | --- |
| GET_PARAMETERS=5 | 0 | 0 | 0 | 0 |
| SET_PARAMETER=6 | 相机位掩码；全局为 0 | parameter ID | 整数参数值 | 预期 pending revision；0 不比较 |
| SAVE_PARAMETERS=7 | 0 | 0 | 0 | 预期 pending revision；0 不比较 |
| GET_TIME_STATUS=8 | 0 | 0 | 0 | 0 |

| parameter ID | 参数 | 作用域 | 协议范围与单位 |
| --- | --- | --- | --- |
| 1 | trigger_hz | 全局 | 1..30 Hz，默认 10 |
| 2 | imu_hz | 全局 | 1..4000 Hz，默认 1000；实际须由 IIO 驱动支持 |
| 3 | exposure_mode | 相机 | 0=沿用 BSP 默认，1=自动曝光，2=手动曝光 |
| 4 | exposure_us | 相机 | 1..1000000 微秒；手动模式不能超过触发周期 |
| 5 | analog_gain_milli | 相机 | 1000..256000，1000 表示 1 倍 |
| 6 | digital_gain_milli | 相机 | 同上 |
| 7 | resolution_profile | 全局 | 0..8；九档实际USB宽高见下文 |

resolution_profile：0=1280×1088、1=1200×1020、2=1120×952、3=1040×884、4=960×816、5=880×748、6=800×680、7=720×612、8=640×544。四路共用，默认0，旋转在板端完成，机载端不旋转。缩小档位要求 nv12-bulk；RAW 模式仍允许写0以清除不兼容设置。

相机位掩码为 1、2、4、8 的组合，0xf 为四路联动。协议范围是校验边界，不代表传感器支持整个范围。曝光/增益控制要求 nv12-bulk；切换到 RAW 传输后仍允许将 exposure_mode 写为 0，以清除已有覆盖并恢复 BSP 默认；默认保留 BSP 行为。设置曝光时间或增益不会隐式切换手动模式；自动模式下手动目标值仅暂存。

SET 只修改 RAM 配置，成功变更使 revision 加 1；值相同返回 already-in-state，不增加 revision。校验失败时整次更新无效。SAVE 将暂存配置持久保存；未保存的修改在服务重启后丢失。revision 不匹配返回 revision-conflict，并附带最新参数快照。

新配置在下一次 STOP→START 时使用，不能将 SAVE 成功显示为“当前硬件已应用”。START 固化本次配置，自动崩溃重启仍使用同一份；期间 SET/SAVE 不改变当前采集。Producer 设置触发和 IIO 频率，曝光通过 ISP API 设置并检查回读；驱动不支持、设置失败或回读不匹配会导致本次采集启动失败并记录日志。SDK 回读不代替目标板实测。

### 7.2 COMMAND v2 响应

所有整数 little-endian。新命令始终返回 v2；失败时 body 可以为空，参数操作通常附带最新参数快照。

| 偏移 | 长度 | 字段 |
| --- | --- | --- |
| 0、4 | 各 4 | payload version=2、opcode |
| 8 | 8 | 非零 request ID |
| 16、20 | 各 4 | ControlStatus、ControlState |
| 24、28、32 | 各 4 | Producer PID、重启计数、detail code（当前为 0） |
| 36 | 4 | body 字节数，最大 512 |
| 40 | body length | 命令专属 body |
| 40+body length | 4 | 前面全部 payload 字节的 CRC-32/ISO-HDLC |

ControlStatus：0=accepted、1=already-in-state、2=invalid-request、3=busy、4=internal-error、5=unsupported、6=out-of-range、7=revision-conflict、8=storage-error。只有 accepted/already-in-state 是成功。ControlState：0=idle、1=starting、2=streaming、3=stopping、4=fault。

GET/SET/SAVE 的 body 为 256 字节参数快照。前 16 字节依次 uint32：pending revision、saved revision、startup revision、flags。随后依次为 pending、saved、startup 三份 80 字节配置。flags bit0=已保存配置有效，bit1=本次/最近启动配置有效，bit2=持久化文件加载失败、当前使用默认值，bit3=保存持久性未确认。无相应有效位时忽略对应配置及 revision。

每份配置仍为80字节：0=uint32 version（新写入为2），4=trigger_hz，8=imu_hz，12=resolution_profile；16 起为 camera0..3，各 16 字节，依次 uint32 exposure_mode、exposure_us、analog_gain_milli、digital_gain_milli。

读取配置兼容旧 version=1、offset12=0 的布局，自动迁移为 resolution_profile=0，保留其他参数和 revision；保存时写入version2。此兼容也适用于旧持久化文件，外层文件长度和CRC保护方式不变。旧控制请求仍兼容，新参数快照需要更新后的SDK解码。

SAVE 替换文件后目录 fsync 仍可能失败；此时返回 storage-error，重新读取可见文件并更新 saved 快照，同时设置 bit3。该位存在时不能显示“持久化保存成功”，应重试 SAVE；重试会再次落盘，成功后清除此位。

startup 是送给 Producer 的启动配置，**不是实时传感器回读或硬件生效确认**。上位机应显示“启动配置版本”，结合采集状态、启动日志与实际帧到达判断是否成功。

### 7.3 授时状态

GET_TIME_STATUS 的 body 固定 56 字节。空闲时也观察时间，仅通过 sysfs 和固定 ntpq 查询读取证据，不抢占 ntpd 的 UART/PPS 字符设备。

| 偏移 | 类型 | 字段 |
| --- | --- | --- |
| 0、4 | uint32 | version=1、flags |
| 8、16 | uint64 | 板端 REALTIME ns、采样 MONOTONIC ns |
| 24、32 | uint64 | PPS sequence、assert REALTIME ns |
| 40 | uint64 | 有效 RMC 解析出的 UTC ns；没有有效记录时为 0 |
| 48、52 | uint32 | 距最近观察到 PPS/RMC 记录推进的毫秒数；未知为 0xffffffff |

flags：bit0=启用授时观察（包括显式模拟模式），bit1=存在有效 PPS 历史记录，bit2=PPS 新鲜且持续推进，bit3=有效 RMC 新鲜且持续推进，bit4=ntpd 锁定，bit5=综合外部锁定（bit0/2/3/4 同时成立且 bit7 未设置），bit6=ntpq 查询有效，bit7=显式 simulated-mcu 兼容模式（不宣称外部 UTC 锁定）。

静态历史记录不会报告综合锁定；输入过期或查询失败撤销锁定。状态本身超过 2.5 秒未更新也撤销新鲜/锁定位。上位机分别显示 PPS、串口时间和综合锁定；图像/IMU 的时间映射有效性仍以每帧 TimeMetadata 为准。未锁定继续采集，用板端时钟；本接口不会校准 Windows 时钟。

### 7.4 主机接口与并发

公开 C++ 接口为 `orbvi_usb/device_control.hpp`，发送入口沿用 `send_libusb_control_request`。请求构造示例：

```cpp
auto get = orbvi::usb::make_device_request(
    orbvi::usb::ControlOpcode::get_parameters, request_id);
auto set = orbvi::usb::make_set_parameter_request(
    request_id, orbvi::usb::ParameterId::trigger_hz, 0, 10, pending_revision);
auto resolution = orbvi::usb::make_set_parameter_request(
    request_id, orbvi::usb::ParameterId::resolution_profile, 0, 4, pending_revision);
// 档位4：960x816，四路一致，在下一次START生效。
auto save = orbvi::usb::make_device_request(
    orbvi::usb::ControlOpcode::save_parameters, request_id, pending_revision);
auto time = orbvi::usb::make_device_request(
    orbvi::usb::ControlOpcode::get_time_status, request_id);
// 每个请求分别生成唯一 request_id，通过同一个已 claim 的句柄发送。
// X5US StreamParser 交付 COMMAND 后，用 decode_device_reply 解码并匹配
// opcode/request_id，再 decode_parameter_snapshot / decode_time_status。
```

请求串行发送并限制未完成数量，建议一次只等待一个请求、超时不少于 3 秒。采集期间继续发送原 START request ID 对应的 KEEPALIVE；查询和保存不会续租。接收器必须持续消费完整图像/IMU 数据流，不能只读一个 USB 包作为回复。

空闲时服务直接发送 SESSION/COMMAND；采集中通过私有 SOCK_SEQPACKET 将回复交给 Producer，由同一个编码器安排在完整四目组之后，保留会话与序号，不插入组中间或并发写入 bulk.sock。队列满、断连或 Producer 重启可能丢失回复；超时表示结果未知，变更超时后先 GET 再决定重试，用 revision 比较避免过期写入。

## 8. 完整组与兼容

板端按完整组验证和排队，主机按SESSION要求组装全部相机。CRC、身份、组内时间或转换错误丢弃完整组；队列压力淘汰完整组，不把相机当成独立工作队列。连接中断可能只写出一部分字节，主机保留后按复位/会话边界丢弃，不能将其发布为完整组。

旧v1解析器与RAW8 UVC布局保留作显式兼容，不能在同一连接混用协议。默认NV12的ROS层原子消息说明见 [NV12文档](nv12-transport.md)。
