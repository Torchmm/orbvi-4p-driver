# orbvi_4p_driver

The bridge receives four-camera images and IMU over X5US Bulk, validates
CRC/session/group identity, and publishes acquisition timestamps. RAW8 UVC
remains an explicit compatibility transport. Default frame triggering on the
board is 10 Hz. No geometric intrinsics/extrinsics or CameraInfo are loaded,
published or embedded in messages.

## NV12 startup and topics

Build with `bash ./host/build_ros.sh --test`, source `host/ros2_ws/install/setup.bash`,
and run:

```sh
ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py
```

The board service must select `--producer-image-transport nv12-bulk` and have
valid ISP tuning. This source change does not deploy or alter an installed board.

The default NV12 profile publishes only these product topics:

- `/orbvi/image_group`: one complete four-camera NV12 group per DDS sample, best_effort;
- `/orbvi/imu0`: IMU samples, reliable;
- `/orbvi/diagnostics`: transport, queues, stream and timestamp status at 1 Hz.

For the current Jetson/Fast DDS deployment, install the sample
`config/orbvi_fastdds_shm64.xml` as `/etc/fastdds/fastdds.xml` once and set
`FASTRTPS_DEFAULT_PROFILES_FILE` to that path in the running user's `.bashrc`,
along with `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` and
`RMW_FASTRTPS_USE_QOS_FROM_XML=0`. New interactive Bash terminals share this
configuration; systemd services need explicit Environment entries.
The bridge prints a 64 MiB setup reminder when ImageGroup is enabled. Neither
the bridge nor its launch reads this XML or changes the environment itself;
Fast DDS loads it from the process environment. This retains UDP and uses a 64 MiB SHM
transport segment; application endpoint QoS still selects image best_effort and
IMU reliable. See the [host startup steps](../../../README.md#fast-dds-大图像传输配置).
The profile improved a user-reported 30-second raw subscriber test from about
5.35 Hz to 10.03 Hz, with one remaining first/last-sequence count discrepancy.
This is not a long-duration zero-loss acceptance result.

Each ImageFrame carries a header, camera ID, dimensions, encoding, plane strides
and complete Y+UV pixel bytes. The common group header provides the selected
capture time; per-camera raw/mapped capture times are also retained. No video
compression or decompression is involved. Direct Y views avoid pixel copies;
RGB conversion cost must be measured on the actual onboard computer.

Separate image publishers are not created when `cameras.publish_individual`
is false. Optional preview conversion can be enabled with
`ros2 launch orbvi_4p_driver orbvi_4p_driver.launch.py publish_derived_images:=true`;
it provides mono8/bgr8 topics
without CameraInfo. The legacy FourCameraGroup message also has no CameraInfo.

The image helpers and preview tools belong to this driver package. Include
`orbvi_4p_driver/nv12_view.hpp` for an owned, read-only Y plane view, or run
`ros2 run orbvi_4p_driver orbvi_nv12_receiver` alongside an existing receiver
to preview without opening USB again. Legacy Bayer input can use
`ros2 launch orbvi_4p_driver orbvi_bayer.launch.py` explicitly.

CameraInfo removal and per-frame headers change the ROS2 message schema.
Rebuild orbvi_usb_msgs, the bridge and all downstream subscribers together.
The board USB wire layout is unchanged.

## Time selection

Default `device_or_host_mapped` passes fresh trusted external UTC acquisition
stamps through unchanged. Otherwise it maps the shared board realtime capture
stamp into the host system epoch. It never mixes raw camera MONOTONIC_RAW with
IMU MONOTONIC and never substitutes individual receive timestamps for samples.

One mapper serves images and IMU. After >=32 observations spanning >=500 ms,
it freezes a common lower-envelope offset, preserving acquisition intervals.
Invalid/stale metadata and calibration warmup suppress publication rather than
fabricating times. Source 3 is HOST_MAPPED, source 1 is trusted DEVICE_SYNC.
Raw metadata and external absolute-valid flags are preserved independently.

Session/device-clock generations and large host-clock steps rebuild the model.
One-way USB delay cannot be separated from offset; this is not hardware UTC
synchronization. The frozen-offset model does not continuously correct oscillator
drift; audit the shared diagnostic residuals on long runs. Board error metadata
does not include this unbounded soft-alignment uncertainty.

`device_or_board`, `require_device_sync`, `auto_device_or_host` and
`legacy_monotonic_map` remain explicit comparison/compatibility policies.
Existing copied YAML needs updating and the receiver must restart. See
[external time](../../../../docs/EXTERNAL_TIME.md).

## Verification

Portable checks are in `host/tests/native/`. ROS message serialization, replay
and topic tests require Linux/ROS2. Real ISP timestamp identity, RGB conversion
latency and sustained USB/DDS performance require hardware acceptance.

The user has confirmed build and node startup on Jetson / Ubuntu 22.04 / Humble.
See the [deployment recovery guide](../../../README.md) for the encountered
Humble build issues and [topic acceptance steps](../../../../docs/ROS2_TOPIC_CHECK.md)
for types/QoS, rates, four-frame NV12 structure, timestamps and diagnostics.

See [NV12 transport](../../../../docs/nv12-transport.md) for wire layout,
launch options and read-only Y view lifetime.
