# 机载端 ROS2 话题检查

适用于接收节点已经成功运行后的检查。以下以当前 Jetson 的 Ubuntu 22.04 / ROS2 Humble 为例；Jazzy 将基础环境路径中的 `humble` 改为 `jazzy`。安装、编译和已遇到错误的处理见 [机载端部署入口](../host/README.md)。

## 1. 保持采集运行，另开检查终端

保留正在运行 `ros2 launch ...` 的终端，所有检查在机载电脑的第二个终端执行。不要再启动第二份 USB 接收节点或 CLI 抓流程序；下面的 ROS 订阅者可以与现有节点同时运行。

```bash
source /opt/ros/humble/setup.bash
source "$HOME/orbvi-4p-driver/host/ros2_ws/install/setup.bash"
ros2 pkg prefix orbvi_4p_driver
printenv ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY FASTRTPS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
```

安装路径必须与运行节点使用的版本一致；若部署在 `/opt/orbvi/<版本>`，加载那个版本的 `setup.bash`。`ROS_DOMAIN_ID`、RMW 和 DDS 配置使用启动终端的相同值，不要只在检查终端改为 0。若加载环境时仍报 `yahboom_ws` 的 `.dsv` 错误，按 [干净环境恢复步骤](../host/README.md#humble-构建失败后的恢复)处理。

先按 [电脑一次性 DDS 配置](../host/README.md#fast-dds-大图像传输配置)将 XML 放到 `/etc/fastdds/fastdds.xml`，在当前用户的 `.bashrc` 设置环境，再新开 Bash 终端。预期 RMW 为 `rmw_fastrtps_cpp`、XML 为该统一路径、`RMW_FASTRTPS_USE_QOS_FROM_XML=0`。节点启动时只打印设置 64 MiB 的提示，不主动读取 XML、设置环境或校验是否生效。

发布、录制、预览和算法订阅进程均继承这套电脑配置，原来使用 `/tmp/...test.xml` 的进程应重启。systemd 服务按部署手册显式设置环境，不读取 `.bashrc`。其它 RMW 场景使用实际已验证的配置，不能把此 XML 用于 Cyclone DDS。

## 2. 检查话题类型和发布端 QoS

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /orbvi/image_group --verbose
ros2 topic info /orbvi/imu0 --verbose
ros2 topic info /orbvi/diagnostics --verbose
ros2 interface show orbvi_usb_msgs/msg/ImageGroup
```

默认接收节点为 `/orbvi_4p_driver`。三个业务话题的 **Publisher** 信息应为：

| 话题 | 类型 | Reliability | History / Depth |
| --- | --- | --- | --- |
| `/orbvi/image_group` | `orbvi_usb_msgs/msg/ImageGroup` | BEST_EFFORT | KEEP_LAST / 2 |
| `/orbvi/imu0` | `sensor_msgs/msg/Imu` | RELIABLE | KEEP_LAST / 5 |
| `/orbvi/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | RELIABLE | KEEP_LAST / 10 |

每个话题正常应有 1 个发布端。还可能看到 `/rosout`、`/parameter_events` 等 ROS 基础话题；默认没有 CameraInfo 和独立图像话题。只看到话题名称表示发现了发布端，下一步还要确认收到样本。

图像订阅者必须能匹配 best_effort 发布端；IMU 的业务订阅者按要求使用 reliable。QoS 兼容规则见 [ROS2 Humble 官方说明](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html#qos-compatibilities)。

## 3. 检查实际接收频率

逐项执行，每项观察约 20 秒后按 Ctrl+C 结束，再执行下一项：

```bash
ros2 topic hz /orbvi/image_group
ros2 topic hz /orbvi/imu0
ros2 topic hz /orbvi/diagnostics
```

| 数据 | 预期 |
| --- | --- |
| 图像组，板端已保存 640×544 / 5 Hz | 约 5 组/秒 |
| 图像组，未修改默认 10 Hz | 约 10 组/秒 |
| IMU | 约 1000 条/秒，允许实际采样率的小幅差异 |
| 诊断 | 默认约 1 条/秒 |

**一组包含四张图像**：5 组/秒表示每个相机约 5 帧/秒。帧率沿用板端保存参数；修改主机 YAML 或订阅频率不会设置板端帧率。

Humble 的 `topic hz` 使用传感器 QoS，可以接收上述图像和 IMU；它没有 `--qos-reliability` 参数。它测量的是当前订阅者接收速率，不能单独证明发布端无丢样，也不能作为 IMU reliable 业务订阅的验收。需结合第 6 节计数判断。命令行为参考 [Humble hz 实现](https://github.com/ros2/ros2cli/blob/humble/ros2topic/ros2topic/verb/hz.py)。

## 4. 检查一条 IMU 和图像时间戳

```bash
ros2 topic echo /orbvi/imu0 --once --qos-reliability reliable
ros2 topic echo /orbvi/image_group --once --field header --qos-reliability best_effort
ros2 param get /orbvi_4p_driver time.selection_policy
```

IMU 应有持续变化的采集时间戳、`angular_velocity`（rad/s）和 `linear_acceleration`（m/s²）。静置时角速度接近零，加速度包含重力；本工程没有姿态解算，`orientation_covariance[0] = -1` 表示不提供姿态，属于预期。

时间策略应为 `auto_device_or_host`。有效外部授时使用板端同步采集时间；否则直接使用机载系统接收时间，不映射板端采样间隔。图像组四帧 Header 与组 Header 相同，IMU 使用各自选定时间，二者不要求逐条相等。接收时间可因批量到达而重复；两种来源切换可能改变日历基准，应结合 `selected_time_source`、`sync_generation` 和诊断判断。

未接 PPS/RMC 时，板端日期可能仍为 2000 年，但默认 ROS Header 应接近机载电脑当前系统时间，`selected_time_source=0`；设备仍可报告 BOARD_CLOCK、`absolute_time_valid=false`。同步有效后来源为1，Header 改用板端同步采集时间。若未同步时 Header 仍是旧板端日期，检查是否加载了仍写 `device_or_board` 的旧独立 YAML。

`--once` 收到一条后退出，`--field header` 避免输出大型像素数组；如一直等待，按 Ctrl+C 后排查第 8 节。参数见 [Humble echo 实现](https://github.com/ros2/ros2cli/blob/humble/ros2topic/ros2topic/verb/echo.py)。

## 5. 确认一组确实含四张完整 NV12

在检查终端复制整个代码块。它只订阅现有话题，最多等待 10 秒，打印元数据和字节数，不打印像素、不保存文件、不访问 USB：

```bash
python3 - <<'PY'
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from orbvi_usb_msgs.msg import ImageGroup

rclpy.init()
node = rclpy.create_node('orbvi_group_check')
results = []

def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec

def check(msg):
    print('group=', msg.group_sequence, 'stamp_ns=', stamp_ns(msg.header))
    print('sync_state=', msg.sync_state,
          'selected_time_source=', msg.selected_time_source,
          'sync_generation=', msg.sync_generation)
    print('sensor_time_mapping_valid=', msg.sensor_time_mapping_valid,
          'absolute_time_valid=', msg.absolute_time_valid)
    valid = len(msg.frames) == 4 and sorted(f.camera_id for f in msg.frames) == [0, 1, 2, 3]
    for f in msg.frames:
        expected = f.stride_y * f.height + f.stride_uv * (f.height // 2)
        same_stamp = stamp_ns(f.header) == stamp_ns(msg.header)
        layout_ok = (f.encoding == 'nv12' and f.width > 0 and f.height > 0
                     and f.width % 2 == 0 and f.height % 2 == 0
                     and f.stride_y >= f.width and f.stride_uv >= f.width
                     and len(f.data) == expected)
        valid = valid and layout_ok and same_stamp
        print(f'cam{f.camera_id}: {f.width}x{f.height} {f.encoding}, '
              f'stride_y={f.stride_y}, stride_uv={f.stride_uv}, '
              f'bytes={len(f.data)}, expected={expected}, '
              f'layout_ok={layout_ok}, same_stamp={same_stamp}')
    print('四目结构检查:', '通过' if valid else '失败')
    results.append(valid)

qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE)
subscription = node.create_subscription(ImageGroup, '/orbvi/image_group', check, qos)
try:
    deadline = time.monotonic() + 10
    while rclpy.ok() and not results and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not results:
        print('超时：10 秒内没有收到图像组，请检查采集日志、QoS 和 DDS 环境。')
        code = 2
    else:
        code = 0 if results[-1] else 1
finally:
    node.destroy_node()
    rclpy.shutdown()
raise SystemExit(code)
PY
```

低带宽档应看到 cam0～cam3 均为 **640×544、nv12**。字节数按各平面步长计算，不能总是假设没有行填充；若 Y/UV 步长均为 640，每张应为 **522240 字节**。四帧 Header 时间戳应与组 Header 一致，原始每路采集时间另存于 `raw_timestamp_ns` 等数组。

无外部授时时，设备通常为 `sync_state=5`（BOARD_CLOCK）、`absolute_time_valid=False`，但默认 ROS 选择 `selected_time_source=0`（机载接收时间）；设备映射有效位是否已就绪不决定主机接收时间。外部 UTC 锁定对应状态 2 / 来源 1，并需检查有效位。这项检查只确认一组的结构完整；画面内容、持续性和授时精度要分别检查。

## 6. 检查诊断和丢弃计数

```bash
ros2 topic echo /orbvi/diagnostics --once --qos-reliability reliable
```

稳定采集后记录一次，过约 30 秒再执行一次，比较累计计数的增量：

| 字段 | 检查方法 |
| --- | --- |
| `connected` / `speed_mbps` / `require_superspeed` | 应已连接；USB3 通常 5000，允许 USB2 时为 480 且 require_superspeed=0 |
| `image_groups_received` / `image_groups_published` | 持续增长；30 秒、5 Hz 大约增加 150 组 |
| `imu_received` / `imu_published` | 持续增长；30 秒大约增加 30000 条 |
| `parser_checksum_errors` / `image_groups_crc_dropped` | 稳定期间不应持续增加 |
| `parser_sequence_gaps` / `image_group_id_gaps` | 检查链路序号或图像组缺失是否增加 |
| `parser_queue_overflows` / `image_groups_queue_dropped` / `imu_queue_dropped` | 持续增加表示接收或处理跟不上 |
| `image_groups_mapping_dropped` / `imu_mapping_dropped` | 启动预热或重新授时可能增加；稳定后持续增长需检查时间映射 |
| `control_errors` / `disconnects` | 检查控制请求失败或 USB 断连是否继续出现 |

当前版本即使已配置允许 USB2，USB 诊断仍可能显示 **ERROR / `USB is below SuperSpeed`**。这是诊断对链路速率的现有判定，不能据此断定没有数据。USB2 联调同时看 `connected=1`、`require_superspeed=0`、`speed_mbps=480`、发布计数增长和实测频率；满尺寸应更换 USB3 链路。

发布计数反映节点已调用发布接口，**不证明每个 DDS 订阅者收齐**。图像 best_effort 允许下游丢整组；IMU reliable 的完整连续性还需由实际业务订阅者或录制结果验证。诊断消息 Header 的主机时间也不能替代图像/IMU 的采集时间。

### 6.1 设置 1000 / 10 Hz，但 topic hz 显示偏低

设置值、节点收到的速率、节点发布的速率和检查订阅者收到的速率是不同环节。不要仅根据 `topic hz` 的 584 / 7 Hz 就修改采样参数或 QoS。先关闭额外预览和其他频率检查，保留接收节点，执行 `lsusb -t`；再用下面的轻量诊断订阅计算约 30 秒内的节点计数增量，无需订阅大型图像或高频 IMU：

```bash
python3 - <<'PY'
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray

rclpy.init()
node = rclpy.create_node('orbvi_rate_check')
snapshots = []

def receive(msg):
    values = {s.name: {v.key: v.value for v in s.values} for s in msg.status}
    if 'orbvi_4p_driver/x5us' in values:
        snapshots.append((time.monotonic(), values))

subscription = node.create_subscription(
    DiagnosticArray, '/orbvi/diagnostics', receive,
    QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
try:
    print('正在采样诊断计数，约需 30 秒……', flush=True)
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if len(snapshots) > 1 and snapshots[-1][0] - snapshots[0][0] >= 30:
            break
    if len(snapshots) < 2:
        raise RuntimeError('未收到足够诊断，请检查节点与 ROS 环境')
    t0, before = snapshots[0]
    t1, after = snapshots[-1]
    if t1 - t0 < 30:
        raise RuntimeError('诊断未连续覆盖 30 秒，请恢复稳定发布后重测')
    a = before['orbvi_4p_driver/x5us']
    b = after['orbvi_4p_driver/x5us']
    if a.get('session_id') != b.get('session_id'):
        raise RuntimeError('测量期间会话改变，请在稳定采集后重测')
    print(f'统计时间 {t1 - t0:.2f} 秒')
    for name in ['orbvi_4p_driver/usb', 'orbvi_4p_driver/camera0']:
        keep = ['connected', 'speed_mbps', 'require_superspeed', 'width', 'height', 'encoding']
        print(name, {k: v for k, v in after.get(name, {}).items() if k in keep})
    rates = ['image_groups_received', 'image_groups_published', 'imu_received', 'imu_published']
    drops = ['image_groups_queue_dropped', 'image_groups_stale_dropped',
             'image_groups_mapping_dropped', 'image_groups_crc_dropped',
             'image_groups_transform_dropped',
             'imu_queue_dropped', 'imu_stale_dropped', 'imu_mapping_dropped',
             'imu_decode_dropped',
             'parser_checksum_errors', 'parser_sequence_gaps', 'image_group_id_gaps']
    for key in rates + drops:
        delta = int(b[key]) - int(a[key])
        if delta < 0:
            raise RuntimeError('累计计数重置，请重新测量')
        print(f'{key}: +{delta}' + (f', {delta / (t1-t0):.2f}/s' if key in rates else ''))
    for key in ['parser_queue_overflows', 'parser_worker_errors', 'control_errors', 'disconnects']:
        delta = int(after['orbvi_4p_driver/usb'][key]) - int(before['orbvi_4p_driver/usb'][key])
        print(f'{key}: +{delta}')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

本脚本用本机单调时间和累计计数计算近似速率，不受板端日历日期影响。它不会验证下游 IMU 全部收齐，但能定位在哪个环节变慢：

| 结果 | 优先排查 |
| --- | --- |
| received、published 都接近 1000 / 10，而 hz 偏低 | 检查订阅者的 DDS/QoS、CPU 调度及负载，不能据此降低板端采样率 |
| received 已明显低于目标 | 板端实际采集、USB 带宽/阻塞、协议解析或进入队列前的丢弃，需结合板端日志与错误计数定位 |
| received 正常、published 偏低 | 队列/过期/映射丢弃、图像处理与 DDS 发布耗时；看相应计数是否增加 |
| 图像和 IMU 同时下降 | 两者共用 USB 链路与主机处理资源，应先查共同环节，不能只改 IMU QoS |

还需核对实际分辨率。无行填充时四目 NV12 的像素带宽为 `宽 × 高 × 1.5 × 4 × 组频率`，尚不含协议和 USB 开销：

| 每路分辨率 / 组频率 | 四目像素数据量 |
| --- | --- |
| 1280×1088 / 10 Hz | 约 83.56 MB/s |
| 960×816 / 10 Hz | 约 47.00 MB/s |
| 640×544 / 10 Hz | 约 20.89 MB/s |
| 640×544 / 5 Hz | 约 10.44 MB/s |

若 `lsusb -t` 为 480M，USB2 的标称线速折合仅 60 MB/s，实际有效载荷更低；满尺寸四目 10 Hz 已超过理论上限，必须使用 USB3，或选用更低分辨率/帧率。960×816 / 10 Hz 也不能仅凭小于 60 MB/s 就认定实际链路足够。USB 供电、线缆和连接稳定性另行结合断连/错误计数检查。

### 6.2 本次 Jetson 的实际诊断结果

本节保留时间策略调整前的历史吞吐实测；当前默认时间选择以第 4 节的 `auto_device_or_host` 为准。

用户在 USB3（5000M）、四目 960×816 / 10 Hz、IMU 1000 Hz 设置下，曾用 `topic hz` 看到图像约 6～7 Hz、IMU 约 584 Hz。结束测频后，两次诊断 Header 相隔 **39.001436875 秒**，同一会话的计数为：

| 字段 | 第一次 | 第二次 | 增量 / 实际速率 |
| --- | --- | --- | --- |
| image_groups_received / published | 8011 | 8401 | 390 组 / **10.00 Hz** |
| imu_received / published | 806338 | 845569 | 39231 条 / **1005.89 Hz** |
| USB bytes | 37991293841 | 39840626215 | 约 **47.42 MB/s** |

该区间图像/IMU CRC、队列、过期、映射等丢弃为零；USB errors 保持 21、disconnects 保持 1，没有新增。图像组流水线平均约 3.83 ms/组，其中发布调用平均约 1.13 ms/组。

这证明**该诊断区间内节点接收并调用发布的速率正常**，不能把此前 hz 的低读数当成板端采样设置失败。先前测频时是否发生订阅者漏收、调度不足或额外负载，还需在运行单个 hz 的同时比较同一时段诊断增量；不要仅凭上述正常区间就宣称所有业务订阅者已收齐。Humble hz 对 IMU 也使用传感器 best_effort 订阅，和业务要求的 reliable 订阅不同。

### 6.3 同期录制和无写盘接收进一步发现漏组

随后用户在本地 SSD 录制 44.935849251 秒，图像组只有 236 条（整段平均约 5.25 Hz），IMU 45247 条（约 1006.92 Hz）。图像自身首条仅延迟 0.208 秒、覆盖约 44.700 秒，不能用订阅建立较晚解释。同期诊断 44.002 秒内，节点接收/发布增加 440 组（10 Hz），CRC、队列、时间映射等丢弃为零。

停止录制后的原始字节订阅也只收到 161 组/30.097 秒，首末序号 8244～8545 覆盖 302 组，回调数差额 141。故问题不只是 SSD 写盘，范围已缩小到节点发布调用之后的 DDS/订阅接收路径。每组约 4.7 MB，而 IMU 小消息速率正常。

### 6.4 Fast DDS 64 MiB SHM 对照结果

确认 RMW 为 `rmw_fastrtps_cpp` 后，在发布与订阅进程均加载 [64 MiB SHM XML](../host/ros2_ws/src/orbvi_4p_driver/config/orbvi_fastdds_shm64.xml)，其它采集和 QoS 参数不变：

| 无写盘订阅 | 原配置 | 64 MiB SHM 配置 |
| --- | --- | --- |
| 测量时间 | 30.097 秒 | 30.097 秒 |
| 回调组数 | 161 | 302 |
| 接收频率 | 约 5.35 Hz | 约 10.03 Hz |
| 首末序号覆盖组数 | 302 | 303 |
| 覆盖组数与回调数差额 | 141 | 1 |

这项对照表明传输容量配置对当前漏组问题有明显影响。Fast DDS 2.6 官方说明共享内存段容量过小会增加丢失风险，见 [Shared Memory Transport](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/transport/shared_memory/shared_memory.html)。该配置保留 UDP，给每个参与者设置 64 MiB SHM 段，不设置发布/订阅端可靠性；图像 best_effort、IMU reliable 仍由应用指定。

**仍不能宣称零丢组或长期验收通过**：302 次回调与首末序号覆盖的 303 组仍有 1 组差额。首末覆盖差额不是逐条序号审计，不能确定漏组发生时刻，也不能单凭此排除重复/乱序。应延长测量、重复冷启动，并在同样 DDS 环境下重新录制验证；验收保持图像 best_effort、IMU reliable 和原有 10 Hz 采集设置。

### 6.5 不写盘的原始消息接收检查

保持接收节点运行，结束其它录制、预览和图像测频订阅。检查终端先加载第 1 节的同一 DDS 环境，再复制整个代码块。每帧仅统计原始序列化字节，结束时只解析首末两组；将 `duration = 30.0` 改为 `300.0` 可检查约 5 分钟：

```bash
python3 - <<'PY'
import time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.utilities import get_rmw_implementation_identifier
from orbvi_usb_msgs.msg import ImageGroup

duration = 30.0
rclpy.init()
node = rclpy.create_node('orbvi_raw_rate_check')
stats = {'n': 0, 'first': None, 'last': None, 'start': 0.0}

def receive(raw):
    if stats['first'] is None:
        stats['first'] = raw
        stats['start'] = time.monotonic()
    stats['last'] = raw
    stats['n'] += 1

qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE)
subscription = node.create_subscription(
    ImageGroup, '/orbvi/image_group', receive, qos, raw=True)
print('RMW:', get_rmw_implementation_identifier(), flush=True)
print(f'收到首组后统计约 {duration:g} 秒……', flush=True)
try:
    deadline = time.monotonic() + duration + 10
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if stats['n'] and time.monotonic() - stats['start'] >= duration:
            break
    if not stats['n']:
        raise SystemExit('没有收到图像组。')
    elapsed = time.monotonic() - stats['start']
    print(f'收到 {stats["n"]} 组 / {elapsed:.3f}s = {stats["n"]/elapsed:.3f}Hz')
    first = deserialize_message(stats['first'], ImageGroup)
    last = deserialize_message(stats['last'], ImageGroup)
    print('首末组序号:', first.group_sequence, last.group_sequence)
    if (bytes(first.session_id) == bytes(last.session_id)
            and first.boot_id == last.boot_id and last.group_sequence >= first.group_sequence):
        span = last.group_sequence - first.group_sequence + 1
        print('首末序号覆盖组数:', span, '实际回调组数:', stats['n'],
              '差额:', span - stats['n'])
    else:
        print('会话或序号发生变化，不能直接比较。')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

频率接近 10 Hz 且覆盖差额为零，可作为短时接收正常的证据；该检查不做逐条序号审计，不能单独证明无重复/乱序或严格零丢组。若仅剩少量差额，先记录多次短测和 5 分钟结果；若恢复明显但仍持续大量缺失，继续检查 DDS 接收负载、传输缓冲、实际配置是否被两个进程加载。

## 7. 可选：查看四目画面

节点已在运行时，另开已加载相同 ROS 环境的终端，**只启动转换节点**：

```bash
ros2 run orbvi_image_proc orbvi_nv12_receiver
```

它订阅已有 `/orbvi/image_group`，不占用 USB，不改变板端参数，也不旋转图像。有订阅者时才从 Y 生成 mono8 或将 NV12 转为 bgr8，调试话题为 `/orbvi/cam0/image_color` 至 `/orbvi/cam3/image_color`，以及对应的 `image_mono`。

若机载电脑有图形桌面，可选安装并在另一个相同环境终端运行：

```bash
sudo apt install -y ros-humble-rviz2
rviz2
```

在 RViz2 中 Add → Image，Topic 选 `/orbvi/cam0/image_color`，将 Reliability Policy 设为 **Best Effort**；再添加另外三路 Image。使用 Image 显示项，无需 CameraInfo。仅 SSH 字符终端没有图形显示时，先完成前面的元数据与频率检查，画面检查在有桌面/远程桌面的环境进行。

调试结束后关闭 RViz2，Ctrl+C 停止转换节点即可；原 USB 接收节点继续采集。正式算法直接订阅图像组，无需保留这些派生图像话题。可视化还会占用 DDS 和颜色转换资源，应与纯接收频率检查分开进行。

## 8. 没有数据时的排查顺序

1. **话题也看不到**：确认 source 的版本、ROS_DOMAIN_ID、RMW/DDS 环境一致；确认启动终端进程仍在运行。
2. **有话题、echo/hz 一直等待**：检查 USB 接收节点日志、板端是否进入 streaming、USB 权限和时间映射；图像订阅使用 best_effort，勿只根据发布端名称判断有数据。
3. **只有诊断增长**：检查诊断内图像/IMU received 是否增长。两者都不增长先查 USB/START/板端采集；received 增长但 published 不增长再查丢弃及时间策略。
4. **USB2 无图或频率很低**：确认板端已 SAVE 640×544 / 5 Hz，主机使用 `require_superspeed: false` 的配置；主机 YAML 不会自动降低板端数据量。
5. **能收组但预览黑屏**：确认转换节点存在、选择的是 camN/image_color、显示订阅为 Best Effort；结构校验成功也不能代替画面内容检查。

可先保存 `topic info`、`topic hz` 和两次诊断输出，再根据实际结果定位；无需为执行这些检查重新编译或重启板卡。
