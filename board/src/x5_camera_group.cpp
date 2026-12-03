#include "orbvi_usb/board/x5_camera_group.hpp"

#include "hb_camera_interface.h"
#include "hb_mem_mgr.h"
#include "hbn_api.h"
#include "vin_cfg.h"
#include "isp_cfg.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>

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

}  // namespace

struct X5CameraGroup::Impl {
  struct Camera {
    unsigned port = 0;
    camera_handle_t sensor{};
    hbn_vnode_handle_t vin{};
    hbn_vnode_handle_t isp{};
    hbn_vflow_handle_t flow{};
    bool sensor_open = false;
    bool vin_open = false;
    bool isp_open = false;
    bool vin_in_flow = false;
    bool isp_in_flow = false;
    bool flow_open = false;
    bool started = false;
    bool leased = false;
    std::uint32_t lines_per_second = 0;
    mipi_config_t mipi{};
    camera_config_t config{};
    hbn_vnode_image_t image{};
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
      require_status(hbn_vflow_bind_vnode(camera.flow, camera.vin, 0, camera.isp, 0),
                     "hbn_vflow_bind_vnode VIN -> ISP", camera.port);
    }
    require_status(hbn_camera_attach_to_vin(camera.sensor, camera.vin),
                   "hbn_camera_attach_to_vin", camera.port);
  }

  void start(Camera& camera) {
    require_status(hbn_vflow_start(camera.flow), "hbn_vflow_start",
                   camera.port);
    camera.started = true;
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
    const int status = hbn_vnode_getframe(options.nv12 ? camera.isp : camera.vin, 0,
                                          options.acquire_slice_ms,
                                          &camera.image);
    if (status == 0) {
      camera.leased = true;
      ++statistics.acquired_frames;
      ++statistics.acquired_per_camera[camera.port];
    }
    return status;
  }

  int release(Camera& camera) noexcept {
    if (!camera.leased) return 0;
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
    return status;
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
    if (result != 0 && camera.leased) {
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

  OwnedRawFrame copy_frame(const Camera& camera) {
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
      // BSP provides separate plane addresses, including any vertical padding.
      // Never infer UV from Y + width*height or transmit uninitialized padding.
      if (buffer.format != MEM_PIX_FMT_NV12 || buffer.plane_cnt != 2 ||
          !buffer.virt_addr[0] || !buffer.virt_addr[1] ||
          buffer.width != static_cast<int32_t>(kWidth) ||
          buffer.height != static_cast<int32_t>(kHeight) ||
          buffer.stride < static_cast<int32_t>(kWidth) ||
          output.sensor_timestamp_ns == 0) {
        throw std::runtime_error("invalid ISP NV12 geometry, format or timestamp");
      }
      const auto stride = static_cast<std::size_t>(buffer.stride);
      for (unsigned plane = 0; plane < 2; ++plane) {
        const std::size_t rows = plane == 0 ? kHeight : kHeight / 2;
        const std::uint64_t required = static_cast<std::uint64_t>(stride) * rows;
        if (required > buffer.size[plane]) {
          throw std::runtime_error("truncated ISP NV12 plane");
        }
        require_status(hb_mem_invalidate_buf_with_vaddr(
                           reinterpret_cast<std::uint64_t>(buffer.virt_addr[plane]),
                           required),
                       "invalidate ISP NV12 plane", camera.port);
      }
      output.width = kWidth;
      output.height = kHeight;
      output.stride = kWidth;
      output.pixel_format = RawPixelFormat::nv12;
      output.color_filter = RawColorFilter::unknown;  // already demosaiced
      const std::size_t y_bytes = static_cast<std::size_t>(kWidth) * kHeight;
      output.pixels.resize(y_bytes * 3 / 2);
      for (unsigned plane = 0; plane < 2; ++plane) {
        const std::size_t rows = plane == 0 ? kHeight : kHeight / 2;
        auto* dest = output.pixels.data() + (plane == 0 ? 0 : y_bytes);
        for (std::size_t row = 0; row < rows; ++row)
          std::memcpy(dest + row * kWidth, buffer.virt_addr[plane] + row * stride,
                      kWidth);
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
        for (unsigned camera = 0; camera < kCameraCount; ++camera) {
          if (!impl_->selected(camera) || impl_->cameras[camera].leased ||
              impl_->stopping(signal_stop)) {
            continue;
          }
          (void)impl_->acquire(impl_->cameras[camera]);
        }
        if (impl_->stopping(signal_stop)) break;

        bool complete = true;
        for (unsigned camera = 0; camera < kCameraCount; ++camera) {
          if (impl_->selected(camera) && !impl_->cameras[camera].leased) {
            complete = false;
          }
        }
        if (!complete) {
          if (steady_now_ns() - last_complete_ns >=
              static_cast<std::uint64_t>(
                  impl_->options.stalled_timeout_ms) *
                  1000000ULL) {
            throw std::runtime_error(
                "no complete RAW frame set before timeout");
          }
          continue;
        }

        unsigned oldest = 0;
        std::uint64_t minimum = std::numeric_limits<std::uint64_t>::max();
        std::uint64_t maximum = 0;
        for (unsigned camera = 0; camera < kCameraCount; ++camera) {
          if (!impl_->selected(camera)) continue;
          const std::uint64_t timestamp =
              impl_->cameras[camera].image.info.timestamps;
          if (timestamp < minimum) {
            minimum = timestamp;
            oldest = camera;
          }
          maximum = std::max(maximum, timestamp);
        }
        const std::uint64_t skew = maximum - minimum;
        impl_->statistics.maximum_observed_skew_ns =
            std::max(impl_->statistics.maximum_observed_skew_ns, skew);
        if (selected_count(impl_->options.camera_mask) > 1 &&
            skew > impl_->options.maximum_skew_ns) {
          ++impl_->statistics.skew_rejected_opportunities;
          ++impl_->next_group_id;
          if (impl_->release(impl_->cameras[oldest]) != 0) {
            throw std::runtime_error("failed to release skewed RAW frame");
          }
          continue;
        }
        impl_->statistics.maximum_accepted_skew_ns =
            std::max(impl_->statistics.maximum_accepted_skew_ns, skew);

        RawFrameGroup set;
        set.group_id = impl_->next_group_id++;
        set.camera_mask = impl_->options.camera_mask;
        set.max_skew_ns = skew;
        try {
          for (unsigned camera = 0; camera < kCameraCount; ++camera) {
            if (impl_->selected(camera)) {
              set.frames[camera] = impl_->copy_frame(impl_->cameras[camera]);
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
