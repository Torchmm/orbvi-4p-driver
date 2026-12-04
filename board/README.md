# X5 板端采集与发送

板端负责四目相机、硬件 ISP、IIO IMU、GPIO417 触发、完整组排队、时间映射、X5US 编码和常驻控制服务。两端共享实现来自 `../protocol/`，生产构建不依赖主机工程。

## 当前产品配置

| 项目 | 设置 |
| --- | --- |
| 图像模式 | 显式选择 nv12-bulk，VIN经ISP输出完整NV12 |
| 图像尺寸与方向 | ISP 原生1088×1280；板端旋转后默认USB输出1280×1088，支持九档分辨率；主机不旋转 |
| 常驻服务触发 | 默认10Hz、GPIO417、1ms脉冲 |
| 时间来源 | external-pps-uart：外部有效则跟随，否则映射到本地板端时钟 |
| 发送 | 单个Producer写入现有数据桥socket，图像和IMU通过Bulk发送 |
| 几何标定 | 不加载或传输相机内外参，不生成CameraInfo |

NV12需要有效的ISP tuning，默认 `/usr/hobot/lib/sensor/sc132gs_tuning.json`。它是ISP图像处理配置，不是几何内外参。采集进程和服务仍保留RAW10/RAW8兼容模式，程序的旧默认模式不会因主机NV12 YAML而自动切换。

常驻服务配置文件位于 `/userdata/orbvi-usb/service/`：

- `producer.image-transport`：当前设置为 nv12-bulk；
- `producer.trigger-frequency-hz`：未保存USB参数时使用的默认触发频率，默认10；
- `producer.time-authority`：默认 external-pps-uart；
- `producer.time-capture-uncertainty-ns`：外部误差预算，默认1000000。

USB 参数保存在 `/userdata/orbvi-usb/device-parameters.bin`，有效的已保存配置优先于服务默认值；修改参数在下一次启动采集时生效。分辨率档位及数据路径见 [NV12说明](../docs/nv12-transport.md#九档分辨率)。

工具链/BSP 准备、交叉编译、打包、ADB 首次安装/升级、启动检查与回滚见 [板端编译与部署详解](../docs/OPERATIONS.md)。

统一自启动先复用/初始化授时，再启动空闲常驻服务。USB 连接本身不开始采集；只有机载电脑 START 指令会启动相机和 IMU，STOP 或租约超时停止。无有效外部授时继续使用板端时钟。

## 构建

在具备AArch64交叉工具链的Linux构建机、仓库根目录执行：

```bash
BUILD_DIR="$PWD/.build-all/board" bash ./board/build-board.sh
```

默认BSP位于 `board/vendor/x5/`，可用HBN_ROOT覆盖；CXX和SYSROOT可指定编译器与目标sysroot。主程序运行使用板端镜像的厂家动态库，发布包不复制替换这些库。

脚本生成Producer、常驻服务和可用诊断/benchmark程序，不连接板卡、不部署、不修改系统时间。RAW8 UVC daemon只有显式提供UVC_GADGET_ROOT时构建；当前NV12不需要该daemon。

板端源码的主机侧测试：

```bash
bash ./board/build-host-tests.sh
```

这是Linux fake/stub测试，不读取真实GPIO、相机或IMU。Windows可使用 `host/tests/native/` 中的跨端测试入口，但不能据此宣称Linux ABI、ISP或板端调度已经验证。

## 源码职责

| 源码 | 职责 |
| --- | --- |
| `src/main.cpp` | Producer参数、流水线生命周期、采集与停止协调 |
| `src/x5_camera_group.cpp` | VIN/ISP初始化、帧租借/复制/释放、组装与时间差检查 |
| `src/iio_source.cpp` | 加速度/角速度配对、单位转换及可用FSYNC信息 |
| `src/gpio_trigger.cpp` | 有界频率GPIO脉冲、调度、暂停与恢复 |
| `src/time_metadata_service.cpp` | 只读交叉时钟、ntpq与PPS观察 |
| `src/time_metadata_mapper.cpp` | 采集时间映射、来源状态、代次与过期 |
| `src/parallel_image_processor.cpp` | 固定worker处理，保留NV12、兼容RAW打包与编码 |
| `src/async_publisher.cpp`、`src/wire_encoder.cpp` | 完整组队列、写入、CRC/COBS及会话 |
| `src/service_main.cpp` | START/KEEPALIVE/STOP控制与Producer管理 |

完整组失败、队列淘汰、重连会话语义见 [X5US协议](../docs/X5US_V2_PROTOCOL.md)。共享socket或GPIO已有owner时，不应启动第二个Producer。

## 时间与硬件边界

授时控制由 [time_sync/orbvi-time-ctl](time_sync/orbvi-time-ctl)显式启动或复用ntpd，Producer本身不设置系统时钟。外部输入缺失时继续提供板端采集时间，不代表该日历时间已经校准。

共同GPIO触发、采集时间戳和物理曝光同步需要分别验证。不要重新启用旧SIF PPS0内核试验；见 [硬件注意事项](../docs/HARDWARE_NOTES.md)。

USB桥接资源、configfs和厂家服务有独立生命周期，见 [桥接说明](bridge/README.md)。本地benchmark仅衡量指定处理阶段，不能替代当前NV12/10Hz端到端验收。
