# RAW10 兼容格式与离线工具

当前默认图像路径为硬件 ISP NV12。本文件仅用于仍保留的 RAW10 兼容数据、离线样本检查和开发测试，不把 RAW10 性能数字作为 NV12 验收结果。

## 格式

| 名称 | 存储 |
| --- | --- |
| `le16-lsb` | 每像素小端16位，低10位有效，高6位为零 |
| `le16-msb` | 每像素小端16位，高10位有效，低6位为零 |
| `mipi-packed` | 四像素五字节，前四字节保存高8位，第五字节分组保存各自低2位 |

MIPI打包要求宽度可被4整除。两种16位容器的有效行字节数为width×2，打包格式为width/4×5。stride包含填充，buffer长度必须恰好为stride×height。

公共API位于 `protocol/include/orbvi_usb/raw10.hpp`，提供布局检查、LSB/MSB探测、样本编解码、无损格式转换、90°旋转和Bayer相位处理。RAW8不是RAW10的无损替代；NV12是ISP处理后的另一种图像表示。

## 构建和使用

在仓库根目录：

```bash
./host/build.sh
.build-host/orbvi_raw10_verify --help
```

检查保存的X5US v2流：

```bash
.build-host/orbvi_raw10_verify --stream /absolute/path/capture.x5us
```

检查单个RAW10图像payload（含图像描述符，不是完整COBS记录）：

```bash
.build-host/orbvi_raw10_verify --payload /absolute/path/camera0.payload
```

检查未标注对齐的原始VIN文件，尺寸按真实采集配置填写：

```bash
.build-host/orbvi_raw10_verify --raw camera0.raw \
  --width 1088 --height 1280 --stride 2176 --format auto-le16 --cfa rggb
```

对全零或强度范围过小的图像，对齐可能无法唯一判定；工具不会猜测。padding默认要求为零，显式允许非零padding时也不能声称字节级可逆。

确认输入格式后，转换为打包RAW10并旋转：

```bash
.build-host/orbvi_raw10_verify --raw camera0.raw \
  --width 1088 --height 1280 --stride 2176 --format le16-lsb --cfa rggb \
  --rotate cw --output camera0-rotated.raw10p --output-format mipi-packed
```

输出只包含像素字节，需要同时保存工具打印的尺寸、步长、格式、方向与CFA。退出码0表示通过，1表示校验失败，2表示用法或文件I/O错误。工具不会打开USB或启动板端采集。

## 测试与样本

合成测试检查实际样本值、padding、CRC、格式往返和跨tile旋转。可选真实样本的恢复路径与SHA256见 [样本说明](../artifacts/README.md)；文件不随源码提供，缺失时相关测试会跳过或不注册。

板端RAW10/并行编码benchmark和纯USB benchmark分别测不同阶段，不能推导完整NV12或ROS2持续吞吐。当前验收范围见 [运维手册](OPERATIONS.md)。
