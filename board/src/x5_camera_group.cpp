#include "orbvi_usb/board/x5_camera_group.hpp"
#include "orbvi_usb/board/nv12_transform.hpp"

#include "hb_camera_interface.h"
#include "hb_mem_mgr.h"
#include "hbn_api.h"
#include "vin_cfg.h"
#include "isp_cfg.h"
#include "hbn_isp_api.h"
#include "vse_cfg.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>

namespace orbvi::usb::board {

namespace {

constexpr std::uint32_t kCameraCount = 4;
constexpr std::uint32_t kWidth = 1088;
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kRaw10 = 0x2b;
constexpr std::uint64_t kNanosecondsPerSecond = 1000000000ULL;
constexpr std::uint64_t kNanosecondsPerMicrosecond = 1000ULL;
constexpr std::uint32_t kSc132gsExposureHigh = 0x3e00U;
constexpr std::uint32_t kSc132gsExposureMiddle = 0x3e01U;
constexpr std::uint32_t kSc132gsExposureLow = 0x3e02U;
constexpr std::uint32_t kSc132gsVtsHigh = 0x320eU;
constexpr std::uint32_t kSc132gsVtsLow = 0x320fU;
constexpr std::size_t kOwnedFrameCapacity = 8;

std::uint64_t steady_now_ns() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

unsigned selected_count(std::uint32_t mask) noexcept {
  unsigned count = 0;
  for (unsigned camera = 0; camera < kCameraCount; ++camera) {
    if ((mask & (1U << camera)) != 0) ++count;
  }
  return count;
}

void require_status(int status, const char* operation, unsigned camera) {
  if (status == 0) return;
  throw std::runtime_error("camera" + std::to_string(camera) + ": " +
                           operation + " failed (" +
                           std::to_string(status) + ")");
}

void copy_sif_vsync_timestamp(const timeval& value,
                              OwnedRawFrame& output) noexcept {
  output.sif_vsync_seconds = static_cast<std::int64_t>(value.tv_sec);
  output.sif_vsync_microseconds = static_cast<std::int64_t>(value.tv_usec);
  if (value.tv_sec < 0 || value.tv_usec < 0 || value.tv_usec >= 1000000 ||
      (value.tv_sec == 0 && value.tv_usec == 0)) {
    return;
  }
  const auto seconds = static_cast<std::uint64_t>(value.tv_sec);
  const auto microseconds = static_cast<std::uint64_t>(value.tv_usec);
  if (seconds >
      (std::numeric_limits<std::uint64_t>::max() -
       microseconds * kNanosecondsPerMicrosecond) /
          kNanosecondsPerSecond) {
    return;
  }
  output.sif_vsync_timestamp_ns =
      seconds * kNanosecondsPerSecond +
      microseconds * kNanosecondsPerMicrosecond;
  output.sif_vsync_timestamp_valid = true;
}

Nv12ConstView read_nv12_buffer(const hb_mem_graphic_buf_t& buffer,
    std::uint32_t width, std::uint32_t height, unsigned port) {
  if (buffer.format != MEM_PIX_FMT_NV12 || buffer.plane_cnt != 2 ||
      !buffer.virt_addr[0] || !buffer.virt_addr[1] ||
      buffer.width != static_cast<int32_t>(width) || buffer.height != static_cast<int32_t>(height) ||
      buffer.stride < static_cast<int32_t>(width))
    throw std::runtime_error("invalid NV12 buffer geometry or format");
  const auto stride = static_cast<std::size_t>(buffer.stride);
  for (unsigned plane = 0; plane < 2; ++plane) {
    const auto required = static_cast<std::uint64_t>(stride) * (plane ? height / 2 : height);
    if (required > buffer.size[plane]) throw std::runtime_error("truncated NV12 plane");
    require_status(hb_mem_invalidate_buf_with_vaddr(
        reinterpret_cast<std::uint64_t>(buffer.virt_addr[plane]), required), "invalidate NV12 plane", port);
  }
  return {buffer.virt_addr[0], buffer.virt_addr[1], width, height, stride, stride,
           static_cast<std::size_t>(buffer.size[0]), static_cast<std::size_t>(buffer.size[1])};
}

}  // namespace

struct X5CameraGroup::Impl {
  struct Camera {
    unsigned port = 0;
    camera_handle_t sensor{};
    hbn_vnode_handle_t vin{};
    hbn_vnode_handle_t isp{};
    hbn_vnode_handle_t vse{};
    hbn_vflow_handle_t flow{};
    bool sensor_open = false;
    bool vin_open = false;
    bool isp_open = false;
    bool vse_open = false, vse_started = false, scaled_leased = false;
    bool rotation_buffer_allocated = false;
    hb_mem_graphic_buf_t rotation_buffer{};
    hbn_vnode_image_t scaled_image{};
    bool vin_in_flow = false;
    bool isp_in_flow = false;
    bool flow_open = false;
    bool started = false;
    bool leased = false;
    std::uint32_t lines_per_second = 0;
    mipi_config_t mipi{};
    camera_config_t config{};
    hbn_vnode_image_t image{};
    hbn_frame_info_t last_acquired_info{};
    std::deque<OwnedRawFrame> pending_frames;
    std::uint64_t acquire_attempts = 0, acquire_failures = 0;
    int last_acquire_status = 0;
  };

  explicit Impl(X5CameraGroupOptions requested) : options(requested) {
    for (unsigned camera = 0; camera < cameras.size(); ++camera) {
      cameras[camera].port = camera;
    }
  }

  X5CameraGroupOptions options;
  std::array<Camera, kCameraCount> cameras{};
  std::atomic_bool stop_requested{false};
  X5CameraGroupMetrics statistics{};
  std::uint32_t next_group_id = 0;
  bool memory_open = false;
  bool used = false;

  bool selected(unsigned camera) const noexcept {
    return (options.camera_mask & (1U << camera)) != 0;
  }

  bool stopping(const volatile sig_atomic_t* signal_stop) const noexcept {
    return stop_requested.load(std::memory_order_relaxed) ||
           (signal_stop && *signal_stop != 0);
  }

  void validate_options() const {
    if (options.resolution_profile >= kImageResolutions.size() ||
        (!options.nv12 && options.resolution_profile != 0))
      throw std::invalid_argument("resolution profile requires NV12 and must be 0..8");
    if (options.nv12 && (options.isp_calibration_path.empty() ||
                        options.isp_calibration_path == "disable" ||
                        options.isp_calibration_path.size() >= CAMERA_MODULE_NAME_LEN ||
                        options.enable_sif_vsync_timestamp)) {
      throw std::invalid_argument(
          "NV12 requires an ISP calibration path shorter than CAMERA_MODULE_NAME_LEN; "
          "SIF-only timestamp diagnostic is not supported on ISP output");
    }
    if (options.camera_mask == 0 || (options.camera_mask & ~0x0fU) != 0) {
      throw std::invalid_argument("camera_mask must select camera 0..3");
    }
    if (options.acquire_slice_ms == 0 || options.stalled_timeout_ms == 0 ||
        options.vin_buffer_count < 2 || options.vin_buffer_count > 32) {
      throw std::invalid_argument("invalid X5 capture timeout or buffer count");
    }
    if (selected_count(options.camera_mask) > 1 &&
        options.maximum_skew_ns == 0) {
      throw std::invalid_argument(
          "multi-camera capture requires an explicit maximum_skew_ns");
    }
  }

  void prepare(Camera& camera) {
    const unsigned fps = options.external_trigger ? 30U : 60U;
    camera.mipi = {};
    camera.mipi.rx_enable = 1;
    auto& rx = camera.mipi.rx_attr;
    rx.lane = 1;
    rx.datatype = kRaw10;
    rx.fps = fps;
    rx.mclk = 1;
    rx.mipiclk = 1200;
    rx.width = kWidth;
    rx.height = kHeight;
    rx.linelenth = 1400;
    rx.framelenth = 1500;
    rx.settle = 20;
    rx.channel_num = 1;

    camera.config = {};
    std::snprintf(camera.config.name, sizeof(camera.config.name), "%s",
                  "sc132gs");
    camera.config.addr = camera.port % 2U ? 0x32 : 0x30;
    camera.config.sensor_mode = options.external_trigger ? 6 : 1;
    camera.config.fps = fps;
    camera.config.width = kWidth;
    camera.config.height = kHeight;
    camera.config.format = kRaw10;
    camera.config.gpio_enable_bit = 1;
    camera.config.mipi_cfg = &camera.mipi;
    std::snprintf(camera.config.calib_lname,
                  sizeof(camera.config.calib_lname), "%s",
                  options.nv12 ? options.isp_calibration_path.c_str() : "disable");

    vin_node_attr_t node{};
    node.cim_attr.mipi_rx = camera.port;
    node.cim_attr.ipi_channel = 1;
    node.cim_attr.func.enable_frame_id = 1;
    if (options.enable_sif_vsync_timestamp) {
      node.cim_attr.func.time_stamp_en = 1;
      node.cim_attr.func.time_stamp_mode = TS_IPI_VSYNC;
    }
    vin_ichn_attr_t input{};
    input.width = kWidth;
    input.height = kHeight;
    input.format = kRaw10;
    vin_ochn_attr_t output{};
    output.ddr_en = 1;
    output.ochn_attr_type = VIN_BASIC_ATTR;
    output.vin_basic_attr.format = kRaw10;
    output.vin_basic_attr.wstride = kWidth * 2U;
    vin_attr_ex_t extra{};
    extra.vin_attr_ex_mask = 0x80;
    extra.ex_attr_type = static_cast<decltype(extra.ex_attr_type)>(7);
    extra.mclk_ex_attr.mclk_freq = 24000000;
    hbn_buf_alloc_attr_t buffers{};
    buffers.buffers_num = static_cast<int32_t>(options.vin_buffer_count);
    buffers.is_contig = 1;
    buffers.flags = HB_MEM_USAGE_CPU_READ_OFTEN |
                    HB_MEM_USAGE_CPU_WRITE_OFTEN | HB_MEM_USAGE_CACHED;

    require_status(hbn_camera_create(&camera.config, &camera.sensor),
                   "hbn_camera_create", camera.port);
    camera.sensor_open = true;
    require_status(
        hbn_vnode_open(HB_VIN, camera.port, AUTO_ALLOC_ID, &camera.vin),
        "hbn_vnode_open", camera.port);
    camera.vin_open = true;
    require_status(hbn_vnode_set_attr(camera.vin, &node),
                   "hbn_vnode_set_attr", camera.port);
    require_status(hbn_vnode_set_ichn_attr(camera.vin, 0, &input),
                   "hbn_vnode_set_ichn_attr", camera.port);
    require_status(hbn_vnode_set_ochn_attr(camera.vin, 0, &output),
                   "hbn_vnode_set_ochn_attr", camera.port);
    require_status(hbn_vnode_set_attr_ex(camera.vin, &extra),
                   "hbn_vnode_set_attr_ex", camera.port);
    require_status(hbn_vnode_set_ochn_buf_attr(camera.vin, 0, &buffers),
                   "hbn_vnode_set_ochn_buf_attr", camera.port);
    require_status(hbn_vflow_create(&camera.flow), "hbn_vflow_create",
                   camera.port);
    camera.flow_open = true;
    require_status(hbn_vflow_add_vnode(camera.flow, camera.vin),
                   "hbn_vflow_add_vnode", camera.port);
    camera.vin_in_flow = true;
    if (options.nv12 && selected(camera.port)) {
      // DDR_MODE supports multiple production streams; the online MCM mode
      // is documented by the BSP as diagnostic-only. All contexts share ISP0.
      require_status(hbn_vnode_open(HB_ISP, 0, AUTO_ALLOC_ID, &camera.isp),
                     "hbn_vnode_open ISP", camera.port);
      camera.isp_open = true;
      isp_attr_t isp{};
      isp.input_mode = DDR_MODE;
      isp.sched_mode = ROUND_ROBIN;
      isp.sensor_mode = ISP_NORMAL_M;
      isp.crop.w = kWidth;
      isp.crop.h = kHeight;
      isp_ichn_attr_t isp_input{};
      isp_input.width = kWidth;
      isp_input.height = kHeight;
      isp_input.fmt = FRM_FMT_RAW;
      isp_input.bit_width = 10;
      isp_ochn_attr_t isp_output{};
      isp_output.ddr_en = CAM_TRUE;
      isp_output.fmt = FRM_FMT_NV12;
      isp_output.bit_width = 8;
      require_status(hbn_vnode_set_attr(camera.isp, &isp),
                     "hbn_vnode_set_attr ISP", camera.port);
      require_status(hbn_vnode_set_ichn_attr(camera.isp, 0, &isp_input),
                     "hbn_vnode_set_ichn_attr ISP", camera.port);
      require_status(hbn_vnode_set_ochn_attr(camera.isp, 0, &isp_output),
                     "hbn_vnode_set_ochn_attr ISP", camera.port);
      require_status(hbn_vnode_set_ochn_buf_attr(camera.isp, 0, &buffers),
                     "hbn_vnode_set_ochn_buf_attr ISP", camera.port);
      require_status(hbn_vflow_add_vnode(camera.flow, camera.isp),
                     "hbn_vflow_add_vnode ISP", camera.port);
      camera.isp_in_flow = true;
      if (options.resolution_profile != 0) prepare_scaler(camera);
      require_status(hbn_vflow_bind_vnode(camera.flow, camera.vin, 0, camera.isp, 0),
                     "hbn_vflow_bind_vnode VIN -> ISP", camera.port);
    }
    require_status(hbn_camera_attach_to_vin(camera.sensor, camera.vin),
                   "hbn_camera_attach_to_vin", camera.port);
  }

  void prepare_scaler(Camera& camera) {
    const auto target = kImageResolutions[options.resolution_profile];
    require_status(hbn_vnode_open(HB_VSE, 0, AUTO_ALLOC_ID, &camera.vse), "open VSE", camera.port);
    camera.vse_open = true;
    vse_attr_t attr{}; // zero fps disables VSE dropping; GPIO owns cadence.
    vse_ichn_attr_t input{};
    input.width = kHeight; input.height = kWidth; input.fmt = FRM_FMT_NV12; input.bit_width = 8;
    vse_ochn_attr_t output{};
    output.chn_en = CAM_TRUE;
    output.target_w = target.width; output.target_h = target.height;
    output.fmt = FRM_FMT_NV12; output.bit_width = 8;
    // No crop: the complete rotated sensor view is scaled proportionally.
    hbn_buf_alloc_attr_t buffers{};
    buffers.buffers_num = 2; buffers.is_contig = 1;
    buffers.flags = HB_MEM_USAGE_CPU_READ_OFTEN | HB_MEM_USAGE_CACHED;
    require_status(hbn_vnode_set_attr(camera.vse, &attr), "set VSE", camera.port);
    require_status(hbn_vnode_set_ichn_attr(camera.vse, 0, &input), "set VSE input", camera.port);
    require_status(hbn_vnode_set_ochn_attr(camera.vse, 0, &output), "set VSE output", camera.port);
    require_status(hbn_vnode_set_ochn_buf_attr(camera.vse, 0, &buffers), "set VSE buffers", camera.port);
    require_status(hb_mem_alloc_graph_buf(kHeight, kWidth, MEM_PIX_FMT_NV12,
        HB_MEM_USAGE_CPU_WRITE_OFTEN | HB_MEM_USAGE_CPU_READ_OFTEN | HB_MEM_USAGE_CACHED |
        HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF, kHeight, kWidth, &camera.rotation_buffer),
        "allocate rotated NV12 buffer", camera.port);
    camera.rotation_buffer_allocated = true;
  }

  void start(Camera& camera) {
    require_status(hbn_vflow_start(camera.flow), "hbn_vflow_start",
                   camera.port);
    camera.started = true;
    if (camera.vse_open) {
      require_status(hbn_vnode_start(camera.vse), "start VSE feedback", camera.port);
      camera.vse_started = true;
    }
    const auto& control = options.exposure_settings[camera.port];
    if (control.exposure_mode != ExposureMode::bsp_default) {
      if (!options.nv12 || !camera.isp_open)
        throw std::runtime_error("exposure override requires NV12 ISP");
      hbn_isp_exposure_attr_t attr{};
      require_status(hbn_isp_get_exposure_attr(camera.isp, &attr), "get ISP exposure", camera.port);
      attr.mode = control.exposure_mode == ExposureMode::automatic ? HBN_ISP_MODE_AUTO : HBN_ISP_MODE_MANUAL;
      if (control.exposure_mode == ExposureMode::manual) {
        attr.manual_attr.exp_time = static_cast<float>(control.exposure_us) / 1000000.0F;
        attr.manual_attr.again = static_cast<float>(control.analog_gain_milli) / 1000.0F;
        attr.manual_attr.dgain = static_cast<float>(control.digital_gain_milli) / 1000.0F;
        // Manual sensor gains are explicit; use neutral ISP gain instead of
        // inheriting an inactive/zero manual field from automatic exposure.
        attr.manual_attr.ispgain = 1.0F;
      }
      require_status(hbn_isp_set_exposure_attr(camera.isp, &attr), "set ISP exposure", camera.port);
      bool confirmed = false;
      const auto close = [](float got, float wanted) {
        return std::isfinite(got) && std::abs(got - wanted) <= std::max(0.000001F, std::abs(wanted) * 0.05F);
      };
      for (unsigned attempt = 0; attempt < 20; ++attempt) {
        hbn_isp_exposure_attr_t readback{};
        require_status(hbn_isp_get_exposure_attr(camera.isp, &readback), "read back ISP exposure", camera.port);
        confirmed = readback.mode == attr.mode && (control.exposure_mode != ExposureMode::manual ||
            (close(readback.manual_attr.exp_time, attr.manual_attr.exp_time) &&
             close(readback.manual_attr.again, attr.manual_attr.again) &&
             close(readback.manual_attr.dgain, attr.manual_attr.dgain)));
        if (confirmed) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
      }
      if (!confirmed) throw std::runtime_error("camera" + std::to_string(camera.port) +
                                               ": ISP exposure readback did not match requested settings");
    }
    if (options.read_exposure) initialize_exposure_timing(camera);
  }

  static bool read_sensor_byte(const Camera& camera, std::uint32_t address,
                               std::uint8_t& value) noexcept {
    const int32_t result = hbn_camera_read_register(
        camera.sensor, CAMERA_SENSOR_REG, address);
    if (result < 0 || result > 0xff) return false;
    value = static_cast<std::uint8_t>(result);
    return true;
  }

  void initialize_exposure_timing(Camera& camera) noexcept {
    std::uint8_t high = 0;
    std::uint8_t low = 0;
    if (!read_sensor_byte(camera, kSc132gsVtsHigh, high) ||
        !read_sensor_byte(camera, kSc132gsVtsLow, low)) {
      ++statistics.exposure_register_errors;
      std::fprintf(stderr,
                   "camera%u: cannot read SC132GS VTS; exposure metadata "
                   "will remain invalid\n",
                   camera.port);
      return;
    }
    const std::uint32_t vts =
        (static_cast<std::uint32_t>(high) << 8U) | low;
    if (vts == 0 || camera.config.fps == 0 ||
        vts > std::numeric_limits<std::uint32_t>::max() /
                  static_cast<std::uint32_t>(camera.config.fps)) {
      ++statistics.exposure_register_errors;
      std::fprintf(stderr, "camera%u: invalid SC132GS VTS/fps (%u/%d)\n",
                   camera.port, vts, camera.config.fps);
      return;
    }
    camera.lines_per_second =
        vts * static_cast<std::uint32_t>(camera.config.fps);
  }

  void copy_exposure(const Camera& camera, OwnedRawFrame& output) noexcept {
    if (!options.read_exposure || camera.lines_per_second == 0) return;
    // Re-read the upper two bytes after the three-byte snapshot. If an
    // exposure update straddled the read, reject it rather than publishing a
    // mixed register value. One retry bounds the added I2C work.
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
      std::uint8_t high = 0;
      std::uint8_t middle = 0;
      std::uint8_t low = 0;
      std::uint8_t verify_high = 0;
      std::uint8_t verify_middle = 0;
      if (!read_sensor_byte(camera, kSc132gsExposureHigh, high) ||
          !read_sensor_byte(camera, kSc132gsExposureMiddle, middle) ||
          !read_sensor_byte(camera, kSc132gsExposureLow, low) ||
          !read_sensor_byte(camera, kSc132gsExposureHigh, verify_high) ||
          !read_sensor_byte(camera, kSc132gsExposureMiddle, verify_middle)) {
        ++statistics.exposure_register_errors;
        return;
      }
      if (high != verify_high || middle != verify_middle) continue;
      const std::uint32_t lines =
          ((static_cast<std::uint32_t>(high) & 0x0fU) << 12U) |
          (static_cast<std::uint32_t>(middle) << 4U) |
          ((static_cast<std::uint32_t>(low) >> 4U) & 0x0fU);
      if (lines == 0) {
        ++statistics.exposure_register_errors;
        return;
      }
      const std::uint64_t numerator =
          static_cast<std::uint64_t>(lines) * 1000000ULL +
          camera.lines_per_second / 2U;
      const std::uint64_t duration_us = numerator / camera.lines_per_second;
      if (duration_us == 0 ||
          duration_us > std::numeric_limits<std::uint32_t>::max()) {
        ++statistics.exposure_register_errors;
        return;
      }
      output.exposure_lines = lines;
      output.exposure_duration_us = static_cast<std::uint32_t>(duration_us);
      output.exposure_duration_valid = true;
      ++statistics.exposure_register_snapshots;
      return;
    }
    ++statistics.exposure_register_errors;
  }

  int acquire(Camera& camera) noexcept {
    if (camera.leased) return -1;
    ++camera.acquire_attempts;
    // One unavailable output must not keep the other ISP contexts undrained.
    // Zero timeout has BSP-specific semantics; use an explicit 1 ms bound.
    const auto timeout = options.nv12 ? std::min(options.acquire_slice_ms, 1U) : options.acquire_slice_ms;
    const int status = hbn_vnode_getframe(options.nv12 ? camera.isp : camera.vin, 0,
                                          timeout,
                                          &camera.image);
    camera.last_acquire_status = status;
    if (status == 0) {
      camera.last_acquired_info = camera.image.info;
      camera.leased = true;
      ++statistics.acquired_frames;
      ++statistics.acquired_per_camera[camera.port];
    } else ++camera.acquire_failures;
    return status;
  }

  void log_nv12_pending(const char* reason) const noexcept {
    std::fprintf(stderr, "NV12 %s: owned_queue_dropped=%llu\n", reason,
                 static_cast<unsigned long long>(statistics.owned_queue_dropped_frames));
    for (const auto& camera : cameras) {
      if (!selected(camera.port)) continue;
      std::fprintf(stderr,
          "camera%u: acquired=%llu released=%llu attempts=%llu get_failures=%llu last_status=%d "
          "leased=%u pending=%zu last_frame_id=%u last_raw_ns=%llu last_system_ns=%llu bufferindex=%d\n",
          camera.port, static_cast<unsigned long long>(statistics.acquired_per_camera[camera.port]),
          static_cast<unsigned long long>(statistics.released_per_camera[camera.port]),
          static_cast<unsigned long long>(camera.acquire_attempts), static_cast<unsigned long long>(camera.acquire_failures),
          camera.last_acquire_status, camera.leased ? 1U : 0U, camera.pending_frames.size(),
          camera.last_acquired_info.frame_id, static_cast<unsigned long long>(camera.last_acquired_info.timestamps),
          static_cast<unsigned long long>(camera.last_acquired_info.sys_timestamps), camera.last_acquired_info.bufferindex);
      if (!camera.pending_frames.empty()) {
        const auto& first = camera.pending_frames.front();
        std::fprintf(stderr, "camera%u: pending_frame_id=%u pending_raw_ns=%llu pending_system_ns=%llu\n",
            camera.port, first.frame_id, static_cast<unsigned long long>(first.sensor_timestamp_ns),
            static_cast<unsigned long long>(first.system_timestamp_ns));
      }
    }
  }

  void drain_nv12(Camera& camera) {
    if (acquire(camera) != 0) return;
    // Synchronization must never keep a vendor output leased while another
    // camera catches up: their ISP contexts share scheduling/backpressure.
    if (camera.pending_frames.size() == kOwnedFrameCapacity) {
      ++statistics.owned_queue_dropped_frames;
      ++statistics.owned_queue_dropped_per_camera[camera.port];
      if (statistics.owned_queue_dropped_frames <= 3)
        log_nv12_pending("owned queue full; discarding newest arrival");
      if (release(camera) != 0) throw std::runtime_error("failed to release dropped NV12 frame");
      return;
    }
    OwnedRawFrame owned;
    try { owned = copy_frame(camera); }
    catch (...) { release(camera); throw; }
    if (release(camera) != 0) throw std::runtime_error("failed to release copied NV12 frame");
    camera.pending_frames.push_back(std::move(owned));
  }

  int release(Camera& camera) noexcept {
    int scaled_status = 0;
    if (camera.scaled_leased) {
      scaled_status = hbn_vnode_releaseframe(camera.vse, 0, &camera.scaled_image);
      if (scaled_status == 0) camera.scaled_leased = false;
      else std::fprintf(stderr, "camera%u: VSE release failed (%d)\n", camera.port, scaled_status);
    }
    if (!camera.leased) return scaled_status;
    const int status = hbn_vnode_releaseframe(options.nv12 ? camera.isp : camera.vin,
                                             0, &camera.image);
    if (status == 0) {
      camera.leased = false;
      ++statistics.released_frames;
      ++statistics.released_per_camera[camera.port];
    } else {
      std::fprintf(stderr, "camera%u: hbn_vnode_releaseframe failed (%d)\n",
                   camera.port, status);
    }
    return status != 0 ? status : scaled_status;
  }

  bool release_selected() noexcept {
    bool success = true;
    for (int camera = static_cast<int>(kCameraCount) - 1; camera >= 0;
         --camera) {
      if (selected(static_cast<unsigned>(camera)) &&
          release(cameras[static_cast<unsigned>(camera)]) != 0) {
        success = false;
      }
    }
    return success;
  }

  int close(Camera& camera) noexcept {
    int result = release(camera);
    if (result != 0 && (camera.leased || camera.scaled_leased)) {
      std::fprintf(stderr,
                   "camera%u: retrying leased frame release during close\n",
                   camera.port);
      result = release(camera);
    }
    if (camera.started) {
      const int status = hbn_vflow_stop(camera.flow);
      if (status != 0) {
        std::fprintf(stderr, "camera%u: hbn_vflow_stop failed (%d)\n",
                     camera.port, status);
        result = -1;
      }
      camera.started = false;
    }
    if (camera.vse_open) {
      if (camera.vse_started) {
        const auto status = hbn_vnode_stop(camera.vse);
        if (status != 0) result = status;
        camera.vse_started = false;
      }
      hbn_vnode_close(camera.vse);
      camera.vse_open = false;
      camera.scaled_leased = false;
    }
    if (camera.rotation_buffer_allocated) {
      const auto status = hb_mem_free_buf(camera.rotation_buffer.fd[0]);
      if (status != 0) result = status;
      camera.rotation_buffer_allocated = false;
    }
    if (camera.isp_open) {
      if (camera.leased) {
        result = -1;
        camera.leased = false;
      }
      if (!camera.isp_in_flow) hbn_vnode_close(camera.isp);
      camera.isp_open = false;
    }
    if (camera.vin_open) {
      if (camera.leased) {
        std::fprintf(stderr,
                     "camera%u: frame remains leased after release retry; "
                     "closing VIN and marking cleanup failed\n",
                     camera.port);
        result = -1;
        // The handle becomes invalid below. Clear the bookkeeping only here,
        // after the bounded retry, so neither run cleanup nor the destructor
        // can issue releaseframe against an already-closed VIN handle.
        camera.leased = false;
      }
      if (!camera.vin_in_flow) hbn_vnode_close(camera.vin);
      camera.vin_open = false;
    }
    if (camera.sensor_open) {
      const int status = hbn_camera_destroy(camera.sensor);
      if (status != 0) {
        std::fprintf(stderr, "camera%u: hbn_camera_destroy failed (%d)\n",
                     camera.port, status);
        result = -1;
      }
      camera.sensor_open = false;
    }
    if (camera.flow_open) {
      hbn_vflow_destroy(camera.flow);
      camera.flow_open = false;
      camera.vin_in_flow = false;
      camera.isp_in_flow = false;
    }
    camera.pending_frames.clear();
    return result;
  }

  bool cleanup() noexcept {
    bool success = true;
    for (int camera = static_cast<int>(kCameraCount) - 1; camera >= 0;
         --camera) {
      if (close(cameras[static_cast<unsigned>(camera)]) != 0) success = false;
    }
    if (memory_open) {
      if (hb_mem_module_close() != 0) {
        std::fprintf(stderr, "hb_mem_module_close failed\n");
        success = false;
      }
      memory_open = false;
    }
    return success;
  }

  OwnedRawFrame copy_frame(Camera& camera) {
    OwnedRawFrame output;
    output.camera_id = camera.port;
    output.frame_id = camera.image.info.frame_id;
    output.sensor_timestamp_ns = camera.image.info.timestamps;
    output.system_timestamp_ns = camera.image.info.sys_timestamps;
    copy_exposure(camera, output);
    if (options.enable_sif_vsync_timestamp) {
      copy_sif_vsync_timestamp(camera.image.info.tv, output);
    }
    if (!options.copy_pixels) return output;

    const auto& buffer = camera.image.buffer;
    if (options.nv12) {
      if (output.sensor_timestamp_ns == 0) throw std::runtime_error("missing original ISP timestamp");
      const auto source = read_nv12_buffer(buffer, kWidth, kHeight, camera.port);
      const auto target = kImageResolutions[options.resolution_profile];
      output.width = target.width;
      output.height = target.height;
      output.stride = target.width;
      output.orientation = OwnedRawFrame::Orientation::rotate_90_cw;
      output.pixel_format = RawPixelFormat::nv12;
      output.color_filter = RawColorFilter::unknown;
      const auto y_bytes = static_cast<std::size_t>(target.width) * target.height;
      output.pixels.resize(y_bytes * 3 / 2);
      if (options.resolution_profile == 0) {
        rotate_nv12_90_cw(source, {output.pixels.data(), output.pixels.data() + y_bytes,
            target.width, target.width, y_bytes, y_bytes / 2});
      } else {
        // Rotate at native resolution first: all requested final widths are
        // 16-aligned for VSE, with no crop or aspect-ratio adjustment.
        auto& rotated = camera.rotation_buffer;
        if (rotated.width != static_cast<int32_t>(kHeight) ||
            rotated.height != static_cast<int32_t>(kWidth) || rotated.stride < static_cast<int32_t>(kHeight) ||
            rotated.plane_cnt != 2 || rotated.format != MEM_PIX_FMT_NV12)
          throw std::runtime_error("invalid allocated NV12 rotation buffer");
        rotate_nv12_90_cw(source, {rotated.virt_addr[0], rotated.virt_addr[1],
            static_cast<std::size_t>(rotated.stride), static_cast<std::size_t>(rotated.stride),
            static_cast<std::size_t>(rotated.size[0]), static_cast<std::size_t>(rotated.size[1])});
        for (unsigned plane = 0; plane < 2; ++plane) {
          const auto bytes = static_cast<std::uint64_t>(rotated.stride) * (plane ? kWidth / 2 : kWidth);
          if (bytes > rotated.size[plane]) throw std::runtime_error("short rotation allocation");
          require_status(hb_mem_flush_buf_with_vaddr(reinterpret_cast<std::uint64_t>(rotated.virt_addr[plane]), bytes),
                         "flush rotated NV12", camera.port);
        }
        hbn_vnode_image_t input{};
        input.info = camera.image.info;
        // This is the reusable feedback input slot, not the ISP pool index.
        input.info.bufferindex = 0;
        input.buffer = rotated;
        require_status(hbn_vnode_sendframe(camera.vse, 0, &input), "send VSE input", camera.port);
        require_status(hbn_vnode_getframe(camera.vse, 0, options.stalled_timeout_ms, &camera.scaled_image),
                       "get VSE output", camera.port);
        camera.scaled_leased = true;
        const auto scaled = read_nv12_buffer(camera.scaled_image.buffer, target.width, target.height, camera.port);
        for (unsigned plane = 0; plane < 2; ++plane) {
          const auto rows = plane ? target.height / 2 : target.height;
          const auto* src = plane ? scaled.uv : scaled.y;
          auto* dst = output.pixels.data() + (plane ? y_bytes : 0);
          const auto stride = plane ? scaled.uv_stride : scaled.y_stride;
          for (std::size_t row = 0; row < rows; ++row)
            std::memcpy(dst + row * target.width, src + row * stride, target.width);
        }
      }
      statistics.copied_bytes += output.pixels.size();
      return output;
    }
    if (buffer.plane_cnt < 1 || !buffer.virt_addr[0] || buffer.width <= 0 ||
        buffer.height <= 0 || buffer.stride <= 0) {
      throw std::runtime_error("camera" + std::to_string(camera.port) +
                               ": invalid VIN buffer");
    }
    const auto width = static_cast<std::uint32_t>(buffer.width);
    const auto height = static_cast<std::uint32_t>(buffer.height);
    const auto stride = static_cast<std::uint32_t>(buffer.stride);
    if (stride < static_cast<std::uint64_t>(width) * 2U) {
      throw std::runtime_error("camera" + std::to_string(camera.port) +
                               ": RAW10 stride is shorter than width*2");
    }
    const std::uint64_t byte_count =
        static_cast<std::uint64_t>(stride) * height;
    if (byte_count == 0 || byte_count > buffer.size[0] ||
        byte_count > std::numeric_limits<std::size_t>::max()) {
      throw std::runtime_error("camera" + std::to_string(camera.port) +
                               ": VIN buffer size mismatch");
    }
    require_status(
        hb_mem_invalidate_buf_with_vaddr(
            reinterpret_cast<std::uint64_t>(buffer.virt_addr[0]), byte_count),
        "hb_mem_invalidate_buf_with_vaddr", camera.port);

    output.width = width;
    output.height = height;
    output.stride = stride;
    output.pixel_format = RawPixelFormat::unknown;
    output.color_filter = RawColorFilter::unknown;
    const auto* begin = static_cast<const std::uint8_t*>(buffer.virt_addr[0]);
    const std::size_t active_row_bytes = static_cast<std::size_t>(width) * 2U;
    if (stride == active_row_bytes) {
      output.pixels.assign(begin,
                           begin + static_cast<std::size_t>(byte_count));
    } else {
      output.pixels.assign(static_cast<std::size_t>(byte_count), 0);
      for (std::size_t row = 0; row < height; ++row) {
        std::memcpy(output.pixels.data() + row * stride,
                    begin + row * stride, active_row_bytes);
      }
    }
    statistics.copied_bytes += byte_count;
    return output;
  }
};

X5CameraGroup::X5CameraGroup(X5CameraGroupOptions options)
    : impl_(std::make_unique<Impl>(options)) {}

X5CameraGroup::~X5CameraGroup() {
  if (impl_) impl_->cleanup();
}

void X5CameraGroup::request_stop() noexcept {
  impl_->stop_requested.store(true, std::memory_order_relaxed);
}

X5CameraGroupMetrics X5CameraGroup::metrics() const noexcept {
  return impl_->statistics;
}

int X5CameraGroup::run(const RawFrameGroupCallback& callback,
                       const volatile sig_atomic_t* signal_stop,
                       const X5CameraReadyCallback& ready_callback,
                       const X5CameraPreparedCallback& prepared_callback,
                       const X5CameraStoppingCallback& stopping_callback) {
  if (impl_->used || !callback) return 1;
  impl_->used = true;
  int result = 0;
  bool callback_requested_stop = false;
  try {
    impl_->validate_options();
    if (!impl_->stopping(signal_stop)) {
      if (hb_mem_module_open() != 0) {
        throw std::runtime_error("hb_mem_module_open failed");
      }
      impl_->memory_open = true;

      // Shared FSYNC requires every sensor to be configured as a slave before
      // a selected VIN flow starts. Free-running mode only owns selected
      // cameras.
      for (unsigned camera = 0; camera < kCameraCount; ++camera) {
        if (impl_->options.external_trigger || impl_->selected(camera)) {
          impl_->prepare(impl_->cameras[camera]);
        }
      }
      if (prepared_callback) prepared_callback();
      if (!impl_->stopping(signal_stop)) {
        for (unsigned camera = 0; camera < kCameraCount; ++camera) {
          if (impl_->selected(camera)) impl_->start(impl_->cameras[camera]);
        }
      }

      std::uint64_t last_complete_ns = steady_now_ns();
      bool startup_notified = false;
      while (!impl_->stopping(signal_stop) &&
             (impl_->options.maximum_groups == 0 ||
              impl_->statistics.accepted_groups <
                  impl_->options.maximum_groups)) {
        if (!startup_notified) {
          if (ready_callback) ready_callback();
          startup_notified = true;
          if (impl_->stopping(signal_stop)) break;
        }
        if (impl_->options.nv12 && steady_now_ns() - last_complete_ns >=
            static_cast<std::uint64_t>(impl_->options.stalled_timeout_ms) * 1000000ULL) {
          impl_->log_nv12_pending("synchronization timeout");
          throw std::runtime_error("no complete NV12 frame set before timeout");
        }
        for (unsigned camera = 0; camera < kCameraCount; ++camera) {
          if (!impl_->selected(camera) || (!impl_->options.nv12 && impl_->cameras[camera].leased) ||
              impl_->stopping(signal_stop)) {
            continue;
          }
          if (impl_->options.nv12) impl_->drain_nv12(impl_->cameras[camera]);
          else (void)impl_->acquire(impl_->cameras[camera]);
        }
        if (impl_->stopping(signal_stop)) break;

        bool complete = true;
        for (unsigned camera = 0; camera < kCameraCount; ++camera) {
          if (impl_->selected(camera) && (impl_->options.nv12 ? impl_->cameras[camera].pending_frames.empty() : !impl_->cameras[camera].leased)) {
            complete = false;
          }
        }
        if (!complete) {
          if (steady_now_ns() - last_complete_ns >=
              static_cast<std::uint64_t>(
                  impl_->options.stalled_timeout_ms) *
                  1000000ULL) {
            if (impl_->options.nv12) {
              impl_->log_nv12_pending("acquisition timeout");
              throw std::runtime_error("no complete NV12 frame set before timeout");
            }
            throw std::runtime_error(
                "no complete RAW frame set before timeout");
          }
          continue;
        }

        std::uint64_t skew = 0;
        while (complete) {
          unsigned oldest = 0;
          std::uint64_t minimum = std::numeric_limits<std::uint64_t>::max();
          std::uint64_t maximum = 0;
          for (unsigned camera = 0; camera < kCameraCount; ++camera) {
            if (!impl_->selected(camera)) continue;
            const std::uint64_t timestamp = impl_->options.nv12 ?
                impl_->cameras[camera].pending_frames.front().sensor_timestamp_ns :
                impl_->cameras[camera].image.info.timestamps;
            if (timestamp < minimum) {
              minimum = timestamp;
              oldest = camera;
            }
            maximum = std::max(maximum, timestamp);
          }
          skew = maximum - minimum;
          impl_->statistics.maximum_observed_skew_ns =
              std::max(impl_->statistics.maximum_observed_skew_ns, skew);
          if (selected_count(impl_->options.camera_mask) > 1 &&
              skew > impl_->options.maximum_skew_ns) {
            ++impl_->statistics.skew_rejected_opportunities;
            ++impl_->next_group_id;
            if (impl_->options.nv12) {
              if (impl_->statistics.skew_rejected_opportunities <= 3)
                impl_->log_nv12_pending("rejecting original timestamp skew");
              auto& pending = impl_->cameras[oldest].pending_frames;
              pending.pop_front();
              // Re-evaluate available owned fronts without waiting for another
              // round of arrivals, until a valid set or an empty queue is found.
              if (pending.empty()) complete = false;
              continue;
            }
            if (impl_->release(impl_->cameras[oldest]) != 0)
              throw std::runtime_error("failed to release skewed RAW frame");
            complete = false;
          }
          break;
        }
        if (!complete) continue;
        impl_->statistics.maximum_accepted_skew_ns =
            std::max(impl_->statistics.maximum_accepted_skew_ns, skew);

        RawFrameGroup set;
        set.group_id = impl_->next_group_id++;
        set.camera_mask = impl_->options.camera_mask;
        set.max_skew_ns = skew;
        try {
          for (unsigned camera = 0; camera < kCameraCount; ++camera) {
            if (impl_->selected(camera)) {
              if (impl_->options.nv12) {
                auto& pending = impl_->cameras[camera].pending_frames;
                set.frames[camera] = std::move(pending.front()); pending.pop_front();
              } else set.frames[camera] = impl_->copy_frame(impl_->cameras[camera]);
            }
          }
          callback_requested_stop = !callback(std::move(set));
        } catch (...) {
          impl_->release_selected();
          throw;
        }
        if (!impl_->release_selected()) {
          throw std::runtime_error("one or more RAW frame releases failed");
        }
        ++impl_->statistics.accepted_groups;
        last_complete_ns = steady_now_ns();
        if (callback_requested_stop) break;
      }
    }
  } catch (const std::exception& error) {
    std::fprintf(stderr, "X5CameraGroup: %s\n", error.what());
    result = 1;
  } catch (...) {
    std::fprintf(stderr, "X5CameraGroup: unknown failure\n");
    result = 1;
  }

  if (stopping_callback) {
    try {
      stopping_callback();
    } catch (const std::exception& error) {
      std::fprintf(stderr, "X5CameraGroup stopping callback: %s\n",
                   error.what());
      result = 1;
    } catch (...) {
      std::fprintf(stderr,
                   "X5CameraGroup stopping callback: unknown failure\n");
      result = 1;
    }
  }
  if (!impl_->cleanup()) result = 1;
  if (result == 0 && signal_stop && *signal_stop != 0 &&
      !callback_requested_stop) {
    result = 130;
  }
  return result;
}

}  // namespace orbvi::usb::board
