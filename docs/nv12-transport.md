# NV12 图像组、话题与图像恢复

## 数据路径

板端 `--image-transport nv12-bulk` 使用 VIN 到硬件 ISP 的 DDR 路径，获取原生 1088×1280 NV12。板端将 Y 和 UV 色度对一并顺时针旋转 90°，按选择的档位缩放后，将四个相机组成完整同步组经 X5US Bulk 发送。USB 实际宽高默认 1280×1088，机载端 `cameras.rotation_degrees: [0, 0, 0, 0]`，直接发布收到的方向和尺寸。

ISP 使用 `--tuning` 指定的文件，默认 `/usr/hobot/lib/sensor/sc132gs_tuning.json`，无效配置会使初始化失败。这里的 ISP tuning 用于图像生成，不是相机内参或相机间外参。本工程不加载或提供几何标定，也不发布 CameraInfo。

板端需显式选中 NV12：常驻服务参数为 `--producer-image-transport nv12-bulk`，监督进程配置文件为 `producer.image-transport`。主机 YAML 本身不能切换板端 ISP 模式。

## 帧率与数据量

默认 GPIO417 触发为 10 Hz，即周期 100 ms、脉冲宽度 1 ms。没有已保存 USB 参数时，以服务的 `producer.trigger-frequency-hz` 配置作为默认值；存在有效持久化参数时优先加载它。USB 暂存设置在下一次 START 固化并传给 Producer，直到本次采集结束都不会改变。

SC132GS 外部从模式保留 30 Hz 上限相关的 sensor/MIPI 配置；实际采集频率跟随触发脉冲。若使用独立外部触发源而不启用软件触发，频率由该外部源决定。PPS 是独立授时参考，不控制图像帧率。

四路原生图像在 10 Hz 时有 83,558,400 字节/秒的有效 NV12 像素数据，未计协议开销。分辨率或帧率变化需重新验收，不承诺仅凭理论 USB 带宽就能持续无丢帧。

## 九档分辨率

通过 USB `SET_PARAMETER` 设置 parameter ID=7（`resolution_profile`），camera mask=0，value=下表档位编号。四路使用相同档位。SET 后可直接 STOP→START 使用；需要重启仍保留则先 SAVE。默认仍为档位 0、10 Hz，截图中的 960×816 是档位 4，不会自动改成默认值。

| 档位编号 | USB / ROS 实际宽×高 | 四路 NV12 像素数据，10 Hz（MB/s） |
| --- | --- | --- |
| 0 | 1280×1088 | 83.56 |
| 1 | 1200×1020 | 73.44 |
| 2 | 1120×952 | 63.97 |
| 3 | 1040×884 | 55.16 |
| 4 | 960×816 | 47.00 |
| 5 | 880×748 | 39.49 |
| 6 | 800×680 | 32.64 |
| 7 | 720×612 | 26.44 |
| 8 | 640×544 | 20.89 |

数据量不包含协议、USB、DDS 开销。主机从图像描述符和 ImageFrame 获取实际宽高，不能硬编码为默认尺寸。所有档位比例相同，保持完整视野，不裁剪。分辨率改变后，下游自行管理的标定参数应与实际图像尺寸对应，本工程不提供 CameraInfo。

实现路径：VIN → ISP 原生 NV12 → 板端分块旋转 → 按需 VSE 缩放 → X5US。满尺寸直接旋转到发送缓冲，缩小档位先旋转到缓存 HBM，再通过独立 VSE feedback 节点缩放。CPU 写入在交给 VSE 前 flush，VSE 输出在复制前 invalidate；只发送有效图像行，不发送硬件填充区域。原始 ISP 帧号、采集时间戳和四目同步关系保留，不采用 VSE 新生成的帧号或处理完成时间。

[VSE 官方接口与 feedback 示例](https://developer.d-robotics.cc/sdk_doc/versions/2.0.0/en/samples/sample_vse.html)说明了输入送帧、输出取帧的使用方式；[X5 模块对齐要求](https://developer.d-robotics.cc/sdk_doc/versions/2.0.0/en/multimedia_development/0-Overview_zh_CN.html)要求 VSE 输出宽度为 16 的倍数。先在板端旋转后，表中所有宽度都满足要求。实际板端 CPU 旋转、VSE 缩放及持续帧率仍需实机测量；模拟 SDK 测试不验证硬件缩放滤波质量或持续吞吐。

升级时需要一起更新板端 Producer、常驻服务和主机 YAML。旧 YAML 中的 `[90, 90, 90, 90]` 必须改为 `[0, 0, 0, 0]`，否则会再次旋转板端已完成方向变换的图像。

## 默认发布

```bash
ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py
```

| 话题 | 消息类型 | QoS | 默认用途 |
| --- | --- | --- | --- |
| `/orbvi/image_group` | `orbvi_usb_msgs/ImageGroup` | best_effort、KEEP_LAST 2 | 单个 DDS 样本中的完整四目 NV12 |
| `/orbvi/imu0` | `sensor_msgs/Imu` | reliable、KEEP_LAST 5 | 加速度、角速度与采集时间 |
| `/orbvi/diagnostics` | `diagnostic_msgs/DiagnosticArray` | reliable、KEEP_LAST 10 | 默认每秒一次运行状态 |

IMU 与单路图像拥有独立 QoS 对象；`qos.sensor_depth` 控制对应历史深度，可靠性分别设置。图像组深度由 `image_group.qos_depth` 控制。Reliable 是 DDS 层交付策略，不能补回采集、USB 或应用队列已经丢弃的样本。

`cameras.publish_individual: false` 和 `four_camera_group.enabled: false` 避免重复大图发布。默认启动器不启动预览节点，因此不创建独立 image_raw、image_mono、image_color 话题。ROS 框架自身的系统话题不在上述业务话题列表内。

## 图像组包含什么

`ImageGroup` 由公共 Header、组号、boot/session 身份、时间来源/有效性、四路原始及映射时间、可选曝光时长和固定四个 ImageFrame 组成。

每个 `ImageFrame` 包含：

| 字段 | 含义 |
| --- | --- |
| `header` | 公共选定采集时间戳及本相机的 frame_id |
| `camera_id` | 按顺序为 0、1、2、3 |
| `width`、`height` | 当前存储图像的宽高 |
| `encoding` | 当前路径为 nv12 |
| `stride_y`、`stride_uv` | 两个平面的行步长，包含填充 |
| `data` | 完整 Y 平面，随后为完整交织 UV 平面 |

数组没有 CameraInfo、内参、畸变或外参。默认 `device_or_host_mapped`：有效外部授时取组内最新同步采集时间；否则将该公共采集时刻用与 IMU 相同的固定偏移映射为机载系统时间。四个 Frame Header 使用同一选定时间，原始/板端同步时间数组保持不变。IMU 用相同映射处理自身采样时刻，保留间隔，不按接收时刻重新标时。来源3表示 HOST_MAPPED；校准期间不补接收时间。曝光字段是寄存器快照，不是经物理校准的曝光开始时间。

一次 DDS 接收得到整个组，无法只交付其中两张；best_effort 仍可能丢弃整个样本。CRC、组装、会话和有界队列处理也可能丢弃不完整或过期的组。

## 在机载电脑上恢复图像

NV12 是未压缩像素布局，不需要视频解压。每张图像的 UV 起点为：

```text
UV_offset = stride_y × height
总字节数 = stride_y × height + stride_uv × (height / 2)
```

宽高为正偶数；按步长取行，不能假定始终无填充，也不能把 UV 当作完整尺寸的独立灰度图。

### 灰度

Y 本身就是 mono8 亮度平面。下游可包含 `orbvi_4p_driver/nv12_view.hpp`，使用 `checked_y_view(group, camera)` 获取只读视图。视图持有原消息的 shared_ptr，不复制像素；异步算法必须保留视图，不能只保留裸指针。

这是接收消息到算法之间的像素视图复用，不代表 USB、ROS 序列化与 DDS 整条链路零复制。

### 彩色

分别构造带实际步长的 Y 和 UV 视图后，用 OpenCV：

```cpp
cv::Mat y(frame.height, frame.width, CV_8UC1, y_data, frame.stride_y);
cv::Mat uv(frame.height / 2, frame.width / 2, CV_8UC2, uv_data, frame.stride_uv);
cv::Mat rgb;
cv::cvtColorTwoPlane(y, uv, rgb, cv::COLOR_YUV2RGB_NV12);
```

上述为布局示意，y_data/uv_data 必须指向仍由原消息持有的有效数据。RGB 转换需要逐像素计算和输出内存，四路耗时必须在实际机载电脑上测量；不能给出未经测量的毫秒数。NV12 的 4:2:0 色度子采样不会因转换而恢复到原始完整色度分辨率。

## 可选预览

```bash
ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py publish_derived_images:=true
```

这会额外启动预览节点，在对应话题有订阅者时生成 `/orbvi/camN/image_mono`（mono8）和 `/orbvi/camN/image_color`（bgr8），N 为 0～3；不生成 CameraInfo。正式算法通常直接消费图像组，只转换需要的平面或相机。

## 诊断与验收

Diagnostics 包含 USB 速度/字节/重连/控制状态、CRC 与序号错误、队列积压及丢弃、图像尺寸编码、IMU 温度与样本序号、时间来源和同步代次。当前图像与 IMU 发布可靠性分别显示。

实机检查四张图像的方向、色彩顺序、步长、完整组频率、IMU 连续性与外部授时切换，记录队列、CPU/内存/温度及断线恢复。ISP 时间戳是否对应原始 VIN 事件及真实曝光时刻，需另行验证。

本地 NV12 测试覆盖布局、旋转、CRC、编码/解码、组装、生命周期和 BSP 模拟，不能代替真实 ISP、OpenCV、DDS 与持续吞吐验收。旧兼容探针订阅独立 image_raw，不适用于默认图像组验收。

ROS 消息结构已变化，升级需一起重建消息包、接收端和订阅程序。USB 图像/时间布局见 [X5US 协议](X5US_V2_PROTOCOL.md)与[时间元数据](TIME_METADATA_PROTOCOL.md)。
