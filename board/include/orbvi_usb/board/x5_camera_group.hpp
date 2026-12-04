#pragma once

#include "orbvi_usb/board/types.hpp"
#include "orbvi_usb/device_control.hpp"

#include <atomic>
#include <cstdint>
#include <csignal>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace orbvi::usb::board {

struct X5CameraGroupOptions {
  // VIN DDR -> hardware ISP (DDR_MODE) -> NV12. RAW capture remains available.
  bool nv12 = false;
  std::uint32_t resolution_profile = 0;
  std::array<CameraParameters, 4> exposure_settings{};
  std::string isp_calibration_path;
  std::uint32_t camera_mask = 0x0fU;
  bool external_trigger = true;
  // Diagnostic-only opt-in. The production default leaves the existing VIN
  // timestamp configuration unchanged.
  bool enable_sif_vsync_timestamp = false;
  // Opt-in diagnostic matching the vendor demo's --read-exposure behavior.
  // It adds sensor-register I/O and therefore remains disabled by default.
  bool read_exposure = false;
  // A metadata-only diagnostic can avoid copying ~334 MB/s of RAW10 while it
  // validates hardware event timestamps. Production keeps this enabled.
  bool copy_pixels = true;
  // Zero means unlimited. A multi-camera run requires a nonzero skew limit;
  // callers must choose it from measured hardware data, not a hidden default.
  std::uint64_t maximum_groups = 0;
  std::uint64_t maximum_skew_ns = 0;
  std::uint32_t acquire_slice_ms = 100;
  std::uint32_t stalled_timeout_ms = 3000;
  std::uint32_t vin_buffer_count = 6;
};

struct X5CameraGroupMetrics {
  std::uint64_t acquired_frames = 0;
  std::uint64_t accepted_groups = 0;
  std::uint64_t skew_rejected_opportunities = 0;
  std::uint64_t released_frames = 0;
  std::uint64_t copied_bytes = 0;
  // Updated for every complete selected-camera candidate, including one that
  // is rejected by maximum_skew_ns.
  std::uint64_t maximum_observed_skew_ns = 0;
  // Updated only after a complete candidate passes the skew threshold.
  std::uint64_t maximum_accepted_skew_ns = 0;
  std::array<std::uint64_t, 4> acquired_per_camera{};
  std::array<std::uint64_t, 4> released_per_camera{};
  // NV12 matching stores at most eight fully owned candidates per camera.
  // When full, continue draining the ISP and discard the newest arrival so
  // older candidates needed by a lagging camera remain available.
  std::uint64_t owned_queue_dropped_frames = 0;
  std::array<std::uint64_t, 4> owned_queue_dropped_per_camera{};
  std::uint64_t exposure_register_snapshots = 0;
  std::uint64_t exposure_register_errors = 0;
};

// The callback receives a fully owned frame set and may move it into an
// asynchronous queue. NV12 ISP/VSE buffers are released immediately after each
// copy, before timestamp matching or callbacks. RAW VIN buffers remain leased
// until the callback returns and are then released as one cleanup step.
using RawFrameGroupCallback = std::function<bool(RawFrameGroup&&)>;
using X5CameraReadyCallback = std::function<void()>;
using X5CameraPreparedCallback = std::function<void()>;
using X5CameraStoppingCallback = std::function<void()>;

class X5CameraGroup {
 public:
  explicit X5CameraGroup(X5CameraGroupOptions options = {});
  ~X5CameraGroup();
  X5CameraGroup(const X5CameraGroup&) = delete;
  X5CameraGroup& operator=(const X5CameraGroup&) = delete;

  // Single-use. Returns 0 for a bounded/callback-requested stop, 130 when the
  // supplied signal flag is set, and 1 for acquisition, callback or cleanup
  // failure. In external-trigger mode all four sensors are prepared before any
  // selected flow is started, including a one-camera capture.
  //
  // When supplied, prepared_callback is invoked exactly once after every
  // required sensor/VIN flow has been prepared but before any selected flow is
  // started. This is the point at which an external GPIO pulse source must be
  // armed: the BSP's hbn_vflow_start performs an MIPI-HS reception check and
  // cannot finish in slave mode until trigger edges arrive. ready_callback is
  // then invoked after every selected flow has started, immediately before the
  // acquisition loop. Neither callback runs after an earlier initialization
  // failure. stopping_callback is invoked immediately after acquisition ends
  // (success, stop, or error) and before any flow/sensor cleanup, allowing an
  // external pulse source to be stopped before camera teardown. A thrown
  // callback exception fails the run and cleanup still occurs.
  int run(const RawFrameGroupCallback& callback,
          const volatile sig_atomic_t* signal_stop = nullptr,
          const X5CameraReadyCallback& ready_callback = {},
          const X5CameraPreparedCallback& prepared_callback = {},
          const X5CameraStoppingCallback& stopping_callback = {});
  void request_stop() noexcept;
  [[nodiscard]] X5CameraGroupMetrics metrics() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace orbvi::usb::board
