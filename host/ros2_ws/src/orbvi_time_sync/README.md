# orbvi_time_sync

This is a legacy diagnostic/compatibility sidecar. The current production path
disciplines the board system clock from external PPS/UART and publishes the
external capture time directly on ordinary topics in `orbvi_usb_ros`; this node
is not required for that path. See the repository's `docs/EXTERNAL_TIME.md`.

This package is an independent ROS 2 Jazzy timestamp adapter. It does not open
USB, configure FunctionFS, or change the frozen `orbvi_usb_ros` data path.

It consumes affine `ClockObservation` samples, publishes versioned
`ClockModel` state, reconstructs the r2 board-monotonic stamp from existing r2
diagnostics, and republishes images and IMU on separate
`/orbvi/time_sync/...` topics.

The default configuration suppresses output until the applicable model is
`LOCKED` or `HOLDOVER` and `absolute_time_valid=true`. For an explicitly
relative VIO timeline set `mapping.require_absolute:=false` **and** set
`mapping.target_domain:=6` (`HOST_MONOTONIC`). Doing so does not create UTC
synchronization; do not leave a relative model labeled as `GNSS_UTC`.

The current r2 control protocol has no four-timestamp clock-exchange message
and no PPS/UTC observation message. The separate read-only
`orbvi_ntpd_observer` coexists with the vendor time service and produces `OBS`
records without opening UART/PPS character devices or touching r2. The direct
`orbvi_gnss_observer` remains a maintenance fallback for an explicitly
approved UART-owner change. The installed `orbvi_clock_observation_bridge`
validates either stream and publishes it here. Live absolute output still
requires real PPS, validated UTC semantics and an explicitly trusted source.
Simulated observations are suitable only for software tests.

Camera SIF software timestamps are `CLOCK_MONOTONIC_RAW`, while IMU IIO and
FSYNC timestamps are `CLOCK_MONOTONIC`. The node therefore supports separate
`orbvi.camera_source_domain` and `orbvi.imu_source_domain` parameters. Their
safe compatibility default remains the legacy `orbvi.source_domain`. Set the
camera domain to 12 (`BOARD_MONOTONIC_RAW`) only when the observation stream
also supplies a locked RAW-to-target model; otherwise camera output is
intentionally suppressed. This addition changes only the optional sidecar and
does not alter the original ORBVI topics or USB path.

Build and test:

```bash
cd orbvi_usb/host/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to orbvi_time_sync --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-Werror
colcon test --packages-select orbvi_time_sync_msgs orbvi_time_sync
colcon test-result --verbose
```

Run after the existing ORBVI node and a real clock-observation source:

```bash
source /opt/ros/jazzy/setup.bash
source orbvi_usb/host/ros2_ws/install/setup.bash
ros2 launch orbvi_time_sync orbvi_time_sync.launch.py
```

Bridge a reviewed observer stream in a separate terminal:

```bash
source /opt/ros/jazzy/setup.bash
source orbvi_usb/host/ros2_ws/install/setup.bash
<reviewed-observer-command> | \
  ros2 run orbvi_time_sync orbvi_clock_observation_bridge
```

The bridge accepts only the documented 12-field `OBS` CSV record, forwards
other observer lines as diagnostics, rejects malformed observations and never
changes the absolute-trust bit. It preserves the board PPS sample in
`source_time_ns` but re-stamps `receive_monotonic_ns` with the Ubuntu host
clock because monotonic epochs cannot be compared across machines. In
supervised mode, unexpected EOF is an error.

This package is an optional observer/compatibility path. Production image and
IMU timestamps are already synchronized on the board and published directly by
orbvi_usb_ros; this package is not needed by the NV12 launch.

For an automatically reconnected, non-interactive one-cable ADB sideband, use
`host/tools/time_sync/run_gnss_observer_adb.sh` from the project root. It does not change
X5US or the Gadget. The final choice between retaining this ADB sideband and an
approved compatible control extension is a product integration decision.

The installed launch can start both the timestamp sidecar and this supervisor:

```bash
ros2 launch orbvi_time_sync orbvi_time_sync.launch.py \
  enable_gnss_observer:=true \
  adb_serial:=<SERIAL> \
  pps_capture_uncertainty_ns:=<BOUND_NS> \
  observer_expected_sha256:=<SHA256>
```

The observer is disabled by default; when enabled, `observer_mode` defaults to
the vendor-ntpd coexistence path. Direct mode additionally requires
`gnss_baud` and `rmc_utc_second_offset`. Missing mode-specific parameters are
rejected before launch. `trusted_gnss_source` also defaults to false.

