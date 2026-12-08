# ORBVI 图像组使用与可选预览

默认入口接收NV12完整四目组，不启动重复图像发布：

```bash
ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py
```

启动器使用 `orbvi_4p_driver/config/orbvi_usb_nv12.yaml`，只启动USB桥接节点。业务话题为 `/orbvi/image_group`、`/orbvi/imu0`、`/orbvi/diagnostics`。板端需预先选择nv12-bulk模式；默认10Hz触发由板端负责。

当前 Jetson/Fast DDS 环境先按 [电脑一次性配置](../../../README.md#fast-dds-大图像传输配置)安装 `/etc/fastdds/fastdds.xml` 并设置运行用户的 `.bashrc`，发布、预览、录制和算法订阅进程统一继承 64 MiB SHM 环境。USB 节点启动时输出设置提示，launch 与节点不主动读取 XML 或修改环境。

本包不估计位姿、不集成OKVIS或其他SLAM，也不提供CameraInfo或几何内外参。

## 直接读取四路Y平面

`orbvi_image_proc/nv12_view.hpp` 检查四路camera_id、NV12尺寸/步长和完整字节长度，并提供持有消息所有权的只读Y视图：

```cpp
using Group = orbvi_usb_msgs::msg::ImageGroup;
void on_group(Group::ConstSharedPtr group) {
  auto view = orbvi::image_proc::checked_y_view(group, 0);
  // 异步任务应按值持有view，算法完成前不能只保留裸指针。
  enqueue([view] {
    consume_mono8(view.data(), view.width(), view.height(), view.stride());
  });
}
```

enqueue/consume_mono8为应用侧示意接口。相机编号为0～3。Y视图不复制像素，但USB接收与普通ROS/DDS序列化不因此变成全链路零复制。

RGB使用同一帧的Y和UV转换，不需要视频解压；实际四路转换耗时需在机载电脑测量。布局和Header语义见 [NV12说明](../../../../docs/nv12-transport.md)。

## 显式启用预览

```bash
ros2 launch orbvi_image_proc orbvi_nv12.launch.py publish_derived_images:=true
```

额外节点在有对应订阅者时生成 `/orbvi/camN/image_mono`（mono8）和 `/orbvi/camN/image_color`（bgr8），N为0～3。输入与输出图像使用best_effort；Frame Header继承原图像组的选定时间和每相机frame_id。没有CameraInfo话题。

## Bayer兼容转换

`orbvi_image_proc.launch.py` 用于旧RAW8/RAW10 Bayer独立image_raw输入，输出灰度及rgb8彩色图，默认同样按订阅需求转换。它不是NV12默认启动器，不能用其编码说明替代NV12预览的bgr8说明。

本地视图生命周期检查与布局测试不等同于Linux ROS2/OpenCV或实机性能验收。
