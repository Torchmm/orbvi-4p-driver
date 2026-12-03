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

Opcode：1=START、2=STOP、3=KEEPALIVE、4=STATUS。flags保留外部触发、软件触发、RAW10打包语义；NV12采集模式与频率由板端服务配置，不是仅靠主机START切换。

响应为Bulk IN的X5US COMMAND记录，payload固定40字节，包含opcode/request ID、接受状态、服务状态、Producer PID、重启计数和详细错误码。完整布局以 `protocol/src/control_protocol.cpp` 为准。

## 8. 完整组与兼容

板端按完整组验证和排队，主机按SESSION要求组装全部相机。CRC、身份、组内时间或转换错误丢弃完整组；队列压力淘汰完整组，不把相机当成独立工作队列。连接中断可能只写出一部分字节，主机保留后按复位/会话边界丢弃，不能将其发布为完整组。

旧v1解析器与RAW8 UVC布局保留作显式兼容，不能在同一连接混用协议。默认NV12的ROS层原子消息说明见 [NV12文档](nv12-transport.md)。
