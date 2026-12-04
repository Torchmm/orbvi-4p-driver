#include "orbvi_usb/board/x5_camera_group.hpp"

#include "hb_camera_interface.h"
#include "hb_mem_mgr.h"
#include "hbn_api.h"
#include "isp_cfg.h"
#include "hbn_isp_api.h"
#include "vse_cfg.h"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace board = orbvi::usb::board;

namespace {

constexpr std::uint32_t kWidth = 1088;
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kStride = kWidth * 2U + 8U;

struct StubState {
  int release_failures_remaining = 0;
  int release_calls = 0;
  int release_after_close = 0;
  int vnode_closes = 0;
  int memory_opens = 0;
  int memory_closes = 0;
  int flow_start_calls = 0;
  int flow_start_failure_call = 0;
  int flow_stop_calls = 0;
  int flow_stops_before_sources_quiesced = 0;
  int getframe_calls = 0;
  int register_read_calls = 0;
  int isp_opens = 0;
  int isp_closes = 0;
  int isp_bind_calls = 0;
  unsigned flows_created = 0;
  bool destroying_flow = false;
  std::array<std::vector<hbn_vnode_handle_t>, 4> flow_nodes;
  bool nv12 = false;
  bool short_uv = false;
  bool fail_isp_attr = false;
  unsigned fail_isp_context = 0;
  std::vector<std::uint8_t> uv;
  bool vnode_closed = false;
  bool require_sources_quiesced = false;
  bool sources_quiesced = false;
  std::array<std::uint32_t, 4> timestamp_enabled{};
  std::array<std::uint32_t, 4> timestamp_modes{};
  std::vector<std::uint8_t> pixels;
  bool fail_exposure_set = false;
  int exposure_sets = 0;
  std::array<hbn_isp_exposure_attr_t, 4> exposure_attributes{};
  struct Scaler {
    unsigned width = 0, height = 0;
    bool started = false;
    std::vector<std::uint8_t> rotated_y, rotated_uv, y, uv;
  };
  std::array<Scaler, 4> scalers{};
  unsigned vse_opens = 0, vse_closes = 0, graph_allocations = 0, graph_frees = 0;
  bool fail_vse = false, short_vse_uv = false;
  // Flow starts are staggered by three 10 Hz trigger periods. A full/held
  // output on one ISP context prevents the shared scheduler advancing another.
  bool starving_isp = false;
  std::array<unsigned, 4> produced{};
  std::array<bool, 4> isp_leased{};
  unsigned scheduler_stalls = 0;
} stub;

void run_nv12_staggered_start_case() {
  stub = StubState{};
  stub.nv12 = true; stub.starving_isp = true;
  const std::size_t stride = kWidth + 16;
  stub.pixels.assign(stride * kHeight, 73);
  stub.uv.assign(stride * kHeight / 2, 129);
  board::X5CameraGroupOptions options;
  options.nv12 = true;
  options.isp_calibration_path = "/test/sc132gs_tuning.json";
  options.maximum_skew_ns = 500;
  options.maximum_groups = 2;
  options.stalled_timeout_ms = 2000;
  unsigned callbacks = 0;
  board::X5CameraGroup camera(options);
  const int result = camera.run([&](board::RawFrameGroup&& group) {
    ++callbacks;
    assert(group.max_skew_ns == 300);
    for (unsigned port = 0; port < 4; ++port) {
      const auto& frame = group.frames[port];
      // Never substitute a common/fabricated capture timestamp or frame ID.
      assert(frame.frame_id >= 109);
      const auto tick = frame.frame_id - 100;
      assert(frame.sensor_timestamp_ns == 1000000000ULL + tick * 100000000ULL + port * 100);
      assert(frame.system_timestamp_ns == frame.sensor_timestamp_ns + 12345);
      assert(frame.pixels.front() == static_cast<std::uint8_t>(40 + tick));
      assert(frame.pixels.back() == 129);
      // Vendor buffers are poisoned on release. A callback must receive owned
      // pixels and no ISP leases, even while synchronization needed catch-up.
      assert(!stub.isp_leased[port]);
    }
    return true;
  });
  assert(result == 0 && callbacks == 2);
  const auto metrics = camera.metrics();
  assert(metrics.accepted_groups == 2);
  assert(metrics.maximum_observed_skew_ns == 900000300ULL);
  assert(metrics.maximum_accepted_skew_ns == 300);
  assert(metrics.acquired_frames == metrics.released_frames);
  assert(metrics.owned_queue_dropped_frames == 2);
  assert(metrics.owned_queue_dropped_per_camera[3] == 2);
  assert(stub.scheduler_stalls == 0);
  assert(stub.release_after_close == 0);
  assert(stub.memory_opens == stub.memory_closes);
}

void run_nv12_case(bool short_uv = false, bool fail_attr = false,
                   bool configure_exposure = false, bool fail_exposure = false) {
  stub = StubState{};
  stub.nv12 = true;
  stub.short_uv = short_uv;
  stub.fail_isp_attr = fail_attr;
  stub.fail_exposure_set = fail_exposure;
  const std::size_t stride = kWidth + 16;
  stub.pixels.assign(stride * (kHeight + 8), 0xee);
  stub.uv.assign(stride * (kHeight / 2 + 4), 0xdd);
  for (std::size_t row = 0; row < kHeight; ++row)
    std::fill_n(stub.pixels.data() + row * stride, kWidth, 73);
  for (std::size_t row = 0; row < kHeight / 2; ++row)
    std::fill_n(stub.uv.data() + row * stride, kWidth, 129);
  board::X5CameraGroupOptions options;
  options.nv12 = true;
  options.isp_calibration_path = "/test/sc132gs_tuning.json";
  options.camera_mask = 1;
  options.external_trigger = false;
  options.maximum_groups = 1;
  if (configure_exposure) {
    options.exposure_settings[0].exposure_mode = orbvi::usb::ExposureMode::manual;
    options.exposure_settings[0].exposure_us = 12345;
    options.exposure_settings[0].analog_gain_milli = 2000;
  }
  unsigned callbacks = 0;
  {
    board::X5CameraGroup camera(options);
    const int result = camera.run([&](board::RawFrameGroup&& group) {
      ++callbacks;
      const auto& frame = group.frames[0];
      assert(static_cast<unsigned>(frame.pixel_format) == 5);
      assert(frame.width == kHeight && frame.height == kWidth);
      assert(frame.stride == kHeight);
      assert(static_cast<unsigned>(frame.orientation) == 1);
      const auto y_bytes = static_cast<std::size_t>(kWidth) * kHeight;
      assert(frame.pixels.size() == y_bytes * 3 / 2);
      assert(std::all_of(frame.pixels.begin(), frame.pixels.begin() + y_bytes,
                         [](auto value) { return value == 73; }));
      assert(std::all_of(frame.pixels.begin() + y_bytes, frame.pixels.end(),
                         [](auto value) { return value == 129; }));
      assert(frame.frame_id == 17 && frame.sensor_timestamp_ns == 1000000);
      return true;
    });
    assert(result == ((short_uv || fail_attr || fail_exposure) ? 1 : 0));
  }
  assert(callbacks == ((short_uv || fail_attr || fail_exposure) ? 0U : 1U));
  assert(stub.exposure_sets == (configure_exposure ? 1 : 0));
  if (configure_exposure && !fail_exposure) {
    assert(stub.exposure_attributes[0].mode == HBN_ISP_MODE_MANUAL);
    assert(stub.exposure_attributes[0].manual_attr.again == 2.0F);
    assert(stub.exposure_attributes[0].manual_attr.ispgain == 1.0F);
  }
  assert(stub.isp_opens == 1 && stub.isp_closes == 1);
  assert(stub.isp_bind_calls == (fail_attr ? 0 : 1));
  assert(stub.release_after_close == 0);
  assert(stub.memory_opens == 1 && stub.memory_closes == 1);
}

void run_nv12_group_case(bool fail_second_context = false, unsigned profile = 0,
                          bool fail_vse = false, bool short_vse_uv = false) {
  stub = StubState{};
  stub.nv12 = true;
  stub.fail_isp_context = fail_second_context ? 2 : 0;
  stub.fail_vse = fail_vse; stub.short_vse_uv = short_vse_uv;
  const std::size_t stride = kWidth + 16;
  stub.pixels.assign(stride * kHeight, 73);
  stub.uv.assign(stride * kHeight / 2, 129);
  board::X5CameraGroupOptions options;
  options.nv12 = true;
  options.resolution_profile = profile;
  options.isp_calibration_path = "/test/sc132gs_tuning.json";
  options.maximum_skew_ns = 500;
  options.maximum_groups = 1;
  unsigned callbacks = 0;
  {
    board::X5CameraGroup camera(options);
    const auto result = camera.run([&](board::RawFrameGroup&& group) {
      ++callbacks;
      assert(group.camera_mask == 15 && group.max_skew_ns == 300);
      for (unsigned camera = 0; camera < 4; ++camera) {
        assert(group.frames[camera].camera_id == camera);
        assert(group.frames[camera].sensor_timestamp_ns == 1000000 + 100 * camera);
        assert(static_cast<unsigned>(group.frames[camera].pixel_format) == 5);
        const auto resolution = orbvi::usb::kImageResolutions[profile];
        const auto& frame = group.frames[camera];
        assert(frame.width == resolution.width && frame.height == resolution.height);
        assert(frame.stride == resolution.width && frame.frame_id == 17);
        assert(static_cast<unsigned>(frame.orientation) == 1);
        const auto y_bytes = static_cast<std::size_t>(resolution.width) * resolution.height;
        assert(frame.pixels.size() == y_bytes * 3 / 2);
        assert(std::all_of(frame.pixels.begin(), frame.pixels.begin() + y_bytes, [](auto v) { return v == 73; }));
        assert(std::all_of(frame.pixels.begin() + y_bytes, frame.pixels.end(), [](auto v) { return v == 129; }));
      }
      return true;
    });
    assert(result == ((fail_second_context || fail_vse || short_vse_uv) ? 1 : 0));
  }
  assert(callbacks == ((fail_second_context || fail_vse || short_vse_uv) ? 0U : 1U));
  assert(stub.isp_opens == (fail_second_context ? 2 : fail_vse ? 1 : 4));
  assert(stub.isp_closes == stub.isp_opens);
  // An invalid first VSE output releases that VSE/ISP pair immediately;
  // acquisition has not borrowed the other cameras' outputs yet.
  assert(stub.release_calls == ((fail_second_context || fail_vse) ? 0 : short_vse_uv ? 2 : profile ? 8 : 4));
  assert(stub.vse_opens == stub.vse_closes);
  assert(stub.graph_allocations == stub.graph_frees);
  assert(stub.memory_opens == stub.memory_closes);
}

void reset_stub(int release_failures, int flow_start_failure_call = 0) {
  stub = StubState{};
  stub.release_failures_remaining = release_failures;
  stub.flow_start_failure_call = flow_start_failure_call;
  stub.pixels.assign(static_cast<std::size_t>(kStride) * kHeight, 0xff);
  for (std::size_t row = 0; row < kHeight; ++row) {
    for (std::size_t column = 0; column < kWidth; ++column) {
      const std::size_t offset = row * kStride + column * 2U;
      stub.pixels[offset] = 1;
      stub.pixels[offset + 1] = 0;
    }
  }
}

void verify_owned_padding(const board::RawFrameGroup& group) {
  const auto& frame = group.frames[0];
  assert(group.camera_mask == 1);
  assert(frame.width == kWidth);
  assert(frame.height == kHeight);
  assert(frame.stride == kStride);
  assert(frame.pixels.size() == static_cast<std::size_t>(kStride) * kHeight);
  for (std::size_t row = 0; row < kHeight; ++row) {
    const auto* bytes = frame.pixels.data() + row * kStride;
    assert(bytes[0] == 1 && bytes[1] == 0);
    for (std::size_t padding = kWidth * 2U; padding < kStride; ++padding) {
      assert(bytes[padding] == 0);
    }
  }
}

void run_release_case(int failures, int expected_release_calls,
                      std::uint64_t expected_released_frames) {
  reset_stub(failures);
  {
    board::X5CameraGroupOptions options;
    options.camera_mask = 1;
    options.external_trigger = false;
    options.maximum_groups = 1;
    board::X5CameraGroup camera(options);
    unsigned callbacks = 0;
    const int result = camera.run([&](board::RawFrameGroup&& group) {
      ++callbacks;
      verify_owned_padding(group);
      return true;
    });
    assert(result == 1);  // The initial release failure remains observable.
    assert(callbacks == 1);
    const auto metrics = camera.metrics();
    assert(metrics.acquired_frames == 1);
    assert(metrics.released_frames == expected_released_frames);
    assert(metrics.maximum_observed_skew_ns == 0);
    assert(metrics.maximum_accepted_skew_ns == 0);
  }
  assert(stub.release_calls == expected_release_calls);
  assert(stub.release_after_close == 0);
  assert(stub.vnode_closes == 1);
  assert(stub.memory_opens == 1);
  assert(stub.memory_closes == 1);
  assert(stub.timestamp_enabled[0] == 0);
  assert(stub.timestamp_modes[0] == 0);
}

void run_exposure_case() {
  reset_stub(0);
  board::X5CameraGroupOptions options;
  options.camera_mask = 1;
  options.external_trigger = false;
  options.maximum_groups = 1;
  options.read_exposure = true;
  board::X5CameraGroup camera(options);
  const int result = camera.run([&](board::RawFrameGroup&& group) {
    const auto& frame = group.frames[0];
    assert(frame.exposure_duration_valid);
    assert(frame.exposure_lines == 450);
    assert(frame.exposure_duration_us == 5000);
    return true;
  });
  assert(result == 0);
  const auto metrics = camera.metrics();
  assert(metrics.exposure_register_snapshots == 1);
  assert(metrics.exposure_register_errors == 0);
  assert(stub.register_read_calls == 7);  // VTS(2) + stable exposure(5)
}

void run_four_camera_skew_case() {
  reset_stub(0);
  {
    board::X5CameraGroupOptions options;
    options.camera_mask = 0x0f;
    options.external_trigger = true;
    options.maximum_skew_ns = 500;
    options.maximum_groups = 1;
    options.enable_sif_vsync_timestamp = true;
    options.copy_pixels = false;
    board::X5CameraGroup camera(options);
    unsigned callbacks = 0;
    unsigned prepared_callbacks = 0;
    unsigned ready_callbacks = 0;
    unsigned stopping_callbacks = 0;
    stub.require_sources_quiesced = true;
    const int result = camera.run(
        [&](board::RawFrameGroup&& group) {
          ++callbacks;
          assert(group.max_skew_ns == 300);
          for (unsigned camera = 0; camera < 4; ++camera) {
            const auto& frame = group.frames[camera];
            assert(frame.pixels.empty());
            assert(frame.sif_vsync_timestamp_valid);
            assert(frame.sif_vsync_seconds == 12);
            assert(frame.sif_vsync_microseconds ==
                   static_cast<std::int64_t>(3400 + camera));
            assert(frame.sif_vsync_timestamp_ns ==
                   12003400000ULL + camera * 1000ULL);
          }
          return true;
        },
        nullptr, [&] {
          ++ready_callbacks;
          // Readiness cannot precede the last flow or first getframe call.
          assert(stub.flow_start_calls == 4);
          assert(stub.flow_stop_calls == 0);
          assert(stub.getframe_calls == 0);
        }, [&] {
          ++prepared_callbacks;
          // The external trigger may be armed here before the BSP blocks in
          // its MIPI-HS reception check.
          assert(stub.flow_start_calls == 0);
          assert(stub.getframe_calls == 0);
        }, [&] {
          ++stopping_callbacks;
          assert(stub.flow_start_calls == 4);
          assert(stub.flow_stop_calls == 0);
          stub.sources_quiesced = true;
        });
    assert(result == 0);
    assert(callbacks == 1);
    assert(prepared_callbacks == 1);
    assert(ready_callbacks == 1);
    assert(stopping_callbacks == 1);
    const auto metrics = camera.metrics();
    assert(metrics.accepted_groups == 1);
    assert(metrics.maximum_observed_skew_ns == 300);
    assert(metrics.maximum_accepted_skew_ns == 300);
  }
  assert(stub.release_calls == 4);
  assert(stub.release_after_close == 0);
  assert(stub.vnode_closes == 4);
  assert(stub.flow_stops_before_sources_quiesced == 0);
  for (unsigned camera = 0; camera < 4; ++camera) {
    assert(stub.timestamp_enabled[camera] == 1);
    assert(stub.timestamp_modes[camera] == TS_IPI_VSYNC);
  }
}

void run_prestart_stop_case() {
  reset_stub(0);
  board::X5CameraGroupOptions options;
  options.camera_mask = 1;
  options.external_trigger = false;
  options.maximum_groups = 1;
  board::X5CameraGroup camera(options);
  camera.request_stop();
  unsigned ready_callbacks = 0;
  unsigned frame_callbacks = 0;
  unsigned stopping_callbacks = 0;
  const int result = camera.run(
      [&](board::RawFrameGroup&&) {
        ++frame_callbacks;
        return true;
      },
      nullptr, [&] { ++ready_callbacks; }, {},
      [&] { ++stopping_callbacks; });
  assert(result == 0);
  assert(ready_callbacks == 0);
  assert(frame_callbacks == 0);
  assert(stopping_callbacks == 1);
  assert(stub.memory_opens == 0);
  assert(stub.flow_start_calls == 0);
}

void run_start_failure_case() {
  // All four external-trigger sensors are prepared first. The second selected
  // flow then fails, so readiness must remain unobservable and the first flow
  // must still be stopped during rollback.
  reset_stub(0, 2);
  board::X5CameraGroupOptions options;
  options.camera_mask = 0x0f;
  options.external_trigger = true;
  options.maximum_skew_ns = 500;
  options.maximum_groups = 1;
  board::X5CameraGroup camera(options);
  unsigned prepared_callbacks = 0;
  unsigned ready_callbacks = 0;
  unsigned stopping_callbacks = 0;
  stub.require_sources_quiesced = true;
  const int result = camera.run(
      [](board::RawFrameGroup&&) { return true; }, nullptr,
      [&] { ++ready_callbacks; }, [&] { ++prepared_callbacks; }, [&] {
        ++stopping_callbacks;
        assert(stub.flow_stop_calls == 0);
        stub.sources_quiesced = true;
      });
  assert(result == 1);
  assert(prepared_callbacks == 1);
  assert(ready_callbacks == 0);
  assert(stopping_callbacks == 1);
  assert(stub.flow_start_calls == 2);
  assert(stub.flow_stop_calls == 1);
  assert(stub.flow_stops_before_sources_quiesced == 0);
  assert(stub.vnode_closes == 4);
  assert(stub.memory_opens == 1);
  assert(stub.memory_closes == 1);
}

void run_prepared_exception_case() {
  reset_stub(0);
  board::X5CameraGroupOptions options;
  options.camera_mask = 1;
  options.external_trigger = true;
  options.maximum_groups = 1;
  board::X5CameraGroup camera(options);
  unsigned prepared_callbacks = 0;
  unsigned ready_callbacks = 0;
  unsigned stopping_callbacks = 0;
  const int result = camera.run(
      [](board::RawFrameGroup&&) { return true; }, nullptr,
      [&] { ++ready_callbacks; }, [&] {
        ++prepared_callbacks;
        assert(stub.flow_start_calls == 0);
        throw std::runtime_error("injected prepared callback failure");
      }, [&] { ++stopping_callbacks; });
  assert(result == 1);
  assert(prepared_callbacks == 1);
  assert(ready_callbacks == 0);
  assert(stopping_callbacks == 1);
  assert(stub.flow_start_calls == 0);
  assert(stub.vnode_closes == 4);
  assert(stub.memory_closes == 1);
}

void run_ready_exception_case() {
  reset_stub(0);
  board::X5CameraGroupOptions options;
  options.camera_mask = 1;
  options.external_trigger = false;
  options.maximum_groups = 1;
  board::X5CameraGroup camera(options);
  unsigned ready_callbacks = 0;
  unsigned frame_callbacks = 0;
  unsigned stopping_callbacks = 0;
  stub.require_sources_quiesced = true;
  const int result = camera.run(
      [&](board::RawFrameGroup&&) {
        ++frame_callbacks;
        return true;
      },
      nullptr, [&] {
        ++ready_callbacks;
        assert(stub.flow_start_calls == 1);
        throw std::runtime_error("injected ready callback failure");
      }, {}, [&] {
        ++stopping_callbacks;
        assert(stub.flow_stop_calls == 0);
        stub.sources_quiesced = true;
      });
  assert(result == 1);
  assert(ready_callbacks == 1);
  assert(frame_callbacks == 0);
  assert(stopping_callbacks == 1);
  assert(stub.flow_stop_calls == 1);
  assert(stub.flow_stops_before_sources_quiesced == 0);
  assert(stub.vnode_closes == 1);
  assert(stub.memory_closes == 1);
}

void run_stopping_exception_case() {
  reset_stub(0);
  board::X5CameraGroupOptions options;
  options.camera_mask = 1;
  options.external_trigger = false;
  options.maximum_groups = 1;
  board::X5CameraGroup camera(options);
  unsigned stopping_callbacks = 0;
  const int result = camera.run(
      [](board::RawFrameGroup&&) { return true; }, nullptr, {}, {}, [&] {
        ++stopping_callbacks;
        assert(stub.flow_stop_calls == 0);
        throw std::runtime_error("injected stopping callback failure");
      });
  assert(result == 1);
  assert(stopping_callbacks == 1);
  assert(stub.flow_stop_calls == 1);
  assert(stub.vnode_closes == 1);
  assert(stub.memory_closes == 1);
}

}  // namespace

extern "C" {

int32_t hb_mem_module_open(void) {
  ++stub.memory_opens;
  return 0;
}

int32_t hb_mem_module_close(void) {
  ++stub.memory_closes;
  return 0;
}

int32_t hb_mem_invalidate_buf_with_vaddr(uint64_t, uint64_t) { return 0; }
int32_t hb_mem_flush_buf_with_vaddr(uint64_t, uint64_t) { return 0; }
int32_t hb_mem_alloc_graph_buf(int32_t width, int32_t height, int32_t format, int64_t,
                               int32_t, int32_t, hb_mem_graphic_buf_t* out) {
  const auto index = stub.graph_allocations++;
  assert(index < 4 && width == 1280 && height == 1088 && format == MEM_PIX_FMT_NV12);
  auto& s = stub.scalers[index];
  const auto stride = width + 64;
  s.rotated_y.assign(stride * (height + 4), 0xee);
  s.rotated_uv.assign(stride * (height / 2 + 2), 0xdd);
  *out = {};
  out->fd[0] = 800 + static_cast<int>(index);
  out->width = width; out->height = height; out->stride = stride; out->vstride = height + 4;
  out->plane_cnt = 2; out->format = format;
  out->virt_addr[0] = s.rotated_y.data(); out->virt_addr[1] = s.rotated_uv.data();
  out->size[0] = s.rotated_y.size(); out->size[1] = s.rotated_uv.size();
  return 0;
}
int32_t hb_mem_free_buf(int32_t fd) {
  assert(fd >= 800 && fd < 804 && !stub.scalers[fd - 800].started);
  ++stub.graph_frees;
  return 0;
}

int32_t hbn_camera_create(camera_config_t* config, camera_handle_t* camera) {
  if (stub.nv12) assert(std::string(config->calib_lname) == "/test/sc132gs_tuning.json");
  *camera = 200;
  return 0;
}

int32_t hbn_camera_destroy(camera_handle_t) { return 0; }

int32_t hbn_camera_attach_to_vin(camera_handle_t, vpf_handle_t) { return 0; }

int32_t hbn_camera_read_register(camera_handle_t, camera_reg_type_t,
                                 uint32_t address) {
  ++stub.register_read_calls;
  switch (address) {
    case 0x320e:
      return 0x05;  // VTS=1500
    case 0x320f:
      return 0xdc;
    case 0x3e00:
      return 0x00;
    case 0x3e01:
      return 0x1c;
    case 0x3e02:
      return 0x20;  // exposure lines=0x1c2=450
    default:
      return -1;
  }
}

hobot_status hbn_vnode_open(hb_vnode_type type, uint32_t hardware_id, int32_t,
                            hbn_vnode_handle_t* node) {
  if (type == HB_VSE) {
    assert(hardware_id == 0);
    *node = 500 + stub.vse_opens++;
    return 0;
  }
  if (type == HB_ISP) {
    assert(hardware_id == 0);
    ++stub.isp_opens;
    *node = 399 + stub.isp_opens;
    return 0;
  }
  *node = static_cast<hbn_vnode_handle_t>(100 + hardware_id);
  return 0;
}

void hbn_vnode_close(hbn_vnode_handle_t node) {
  if (node >= 500 && node < 504) { ++stub.vse_closes; return; }
  for (const auto& nodes : stub.flow_nodes) {
    if (std::find(nodes.begin(), nodes.end(), node) != nodes.end())
      assert(stub.destroying_flow && "flow owns added nodes");
  }
  if (node >= 400) { ++stub.isp_closes; return; }
  stub.vnode_closed = true;
  ++stub.vnode_closes;
}

hobot_status hbn_vnode_set_attr(hbn_vnode_handle_t node, void* raw) {
  if (node >= 500 && node < 504) return stub.fail_vse ? -1 : 0;
  if (node >= 400) {
    const auto* attr = static_cast<const isp_attr_t*>(raw);
    assert(attr->input_mode == DDR_MODE);
    return (stub.fail_isp_attr || stub.fail_isp_context == node - 399) ? -1 : 0;
  }
  const auto camera = static_cast<std::size_t>(node - 100);
  const auto* attr = static_cast<const vin_node_attr_t*>(raw);
  stub.timestamp_enabled[camera] = attr->cim_attr.func.time_stamp_en;
  stub.timestamp_modes[camera] = attr->cim_attr.func.time_stamp_mode;
  return 0;
}
hobot_status hbn_vnode_set_attr_ex(hbn_vnode_handle_t, void*) { return 0; }
hobot_status hbn_vnode_set_ochn_attr(hbn_vnode_handle_t node, uint32_t channel, void* raw) {
  if (node >= 500 && node < 504) {
    const auto& attr = *static_cast<vse_ochn_attr_t*>(raw);
    assert(channel == 0 && attr.chn_en && attr.fmt == FRM_FMT_NV12);
    assert(attr.target_w % 16 == 0 && attr.target_h % 2 == 0);
    assert(attr.roi.x == 0 && attr.roi.y == 0 && attr.roi.w == 0 && attr.roi.h == 0);
    auto& s = stub.scalers[node - 500];
    s.width = attr.target_w; s.height = attr.target_h;
    s.y.assign((s.width + 16) * (s.height + 8), 0xee);
    s.uv.assign((s.width + 16) * (s.height / 2 + 4), 0xdd);
    for (unsigned row = 0; row < s.height; ++row)
      std::fill_n(s.y.data() + row * (s.width + 16), s.width, 73);
    for (unsigned row = 0; row < s.height / 2; ++row)
      std::fill_n(s.uv.data() + row * (s.width + 16), s.width, 129);
  }
  return 0;
}
hobot_status hbn_vnode_set_ichn_attr(hbn_vnode_handle_t node, uint32_t, void* raw) {
  if (node >= 500 && node < 504) {
    const auto& attr = *static_cast<vse_ichn_attr_t*>(raw);
    assert(attr.width == 1280 && attr.height == 1088 && attr.fmt == FRM_FMT_NV12);
  }
  return 0;
}
hobot_status hbn_vnode_set_ochn_buf_attr(hbn_vnode_handle_t, uint32_t,
                                         hbn_buf_alloc_attr_t*) {
  return 0;
}

hobot_status hbn_vnode_getframe(hbn_vnode_handle_t node, uint32_t, uint32_t,
                                hbn_vnode_image_t* image) {
  if (node >= 500 && node < 504) {
    const auto& s = stub.scalers[node - 500];
    *image = {};
    image->info.frame_id = 999; image->info.timestamps = 999; // must retain original ISP identity instead
    auto& b = image->buffer;
    b.width = s.width; b.height = s.height; b.stride = s.width + 16; b.vstride = s.height + 8;
    b.format = MEM_PIX_FMT_NV12; b.plane_cnt = 2;
    b.virt_addr[0] = const_cast<uint8_t*>(s.y.data()); b.virt_addr[1] = const_cast<uint8_t*>(s.uv.data());
    b.size[0] = s.y.size(); b.size[1] = stub.short_vse_uv ? 1 : s.uv.size();
    return 0;
  }
  ++stub.getframe_calls;
  if (stub.nv12) assert(node >= 400 && node < 404);
  if (stub.starving_isp && node == 400 && stub.produced[0] >= 3 &&
      (stub.isp_leased[1] || stub.isp_leased[2] || stub.isp_leased[3])) {
    ++stub.scheduler_stalls;
    return -110;
  }
  *image = hbn_vnode_image_t{};
  image->info.frame_id = 17;
  const auto port = static_cast<std::uint64_t>(stub.nv12 ? node - 400 : node - 100);
  image->info.timestamps = 1000000 + port * 100;
  image->info.sys_timestamps = 1000100 + port * 100;
  image->info.tv.tv_sec = 12;
  image->info.tv.tv_usec = static_cast<suseconds_t>(3400 + port);
  image->info.bufferindex = static_cast<int32_t>(port + 3);
  if (stub.starving_isp) {
    assert(!stub.isp_leased[port]);
    const auto tick = stub.produced[port]++ + static_cast<unsigned>(port) * 3;
    stub.isp_leased[port] = true;
    image->info.frame_id = 100 + tick;
    image->info.timestamps = 1000000000ULL + tick * 100000000ULL + port * 100;
    image->info.sys_timestamps = image->info.timestamps + 12345;
    std::fill(stub.pixels.begin(), stub.pixels.end(), static_cast<std::uint8_t>(40 + tick));
    std::fill(stub.uv.begin(), stub.uv.end(), std::uint8_t{129});
  }
  image->buffer.plane_cnt = 1;
  image->buffer.width = static_cast<int32_t>(kWidth);
  image->buffer.height = static_cast<int32_t>(kHeight);
  image->buffer.stride = static_cast<int32_t>(kStride);
  image->buffer.vstride = static_cast<int32_t>(kHeight);
  image->buffer.size[0] = stub.pixels.size();
  image->buffer.virt_addr[0] = stub.pixels.data();
  if (stub.nv12) {
    image->buffer.plane_cnt = 2;
    image->buffer.format = MEM_PIX_FMT_NV12;
    image->buffer.stride = kWidth + 16;
    image->buffer.vstride = kHeight + 8;
    image->buffer.virt_addr[1] = stub.uv.data();
    image->buffer.size[1] = stub.short_uv ? 1 : stub.uv.size();
  }
  return 0;
}

hobot_status hbn_vnode_start(hbn_vnode_handle_t node) {
  assert(node >= 500 && node < 504); stub.scalers[node - 500].started = true; return 0;
}
hobot_status hbn_vnode_stop(hbn_vnode_handle_t node) {
  assert(node >= 500 && node < 504); stub.scalers[node - 500].started = false; return 0;
}
hobot_status hbn_vnode_sendframe(hbn_vnode_handle_t node, uint32_t, hbn_vnode_image_t* image) {
  assert(node >= 500 && node < 504 && stub.scalers[node - 500].started);
  const auto& b = image->buffer;
  assert(b.width == 1280 && b.height == 1088 && image->info.frame_id == 17);
  assert(image->info.bufferindex == 0);
  // The VSE input is already rotated; alignment bytes must not be mistaken for pixels.
  for (int row = 0; row < b.height; ++row)
    assert(std::all_of(b.virt_addr[0] + row * b.stride, b.virt_addr[0] + row * b.stride + b.width,
                      [](auto v) { return v == 73; }));
  return 0;
}

hobot_status hbn_vnode_releaseframe(hbn_vnode_handle_t node, uint32_t,
                                    hbn_vnode_image_t*) {
  ++stub.release_calls;
  if (stub.vnode_closed) ++stub.release_after_close;
  if (stub.release_failures_remaining > 0) {
    --stub.release_failures_remaining;
    return -5;
  }
  if (stub.starving_isp && node >= 400 && node < 404) {
    assert(stub.isp_leased[node - 400]);
    stub.isp_leased[node - 400] = false;
    std::fill(stub.pixels.begin(), stub.pixels.end(), std::uint8_t{0xee});
    std::fill(stub.uv.begin(), stub.uv.end(), std::uint8_t{0xdd});
  }
  return 0;
}

hobot_status hbn_vflow_create(hbn_vflow_handle_t* flow) {
  *flow = 300 + stub.flows_created++;
  return 0;
}

void hbn_vflow_destroy(hbn_vflow_handle_t flow) {
  stub.destroying_flow = true;
  for (auto node : stub.flow_nodes[flow - 300]) hbn_vnode_close(node);
  stub.flow_nodes[flow - 300].clear();
  stub.destroying_flow = false;
}
hobot_status hbn_vflow_add_vnode(hbn_vflow_handle_t flow, hbn_vnode_handle_t node) {
  stub.flow_nodes[flow - 300].push_back(node);
  return 0;
}
hobot_status hbn_vflow_bind_vnode(hbn_vflow_handle_t, hbn_vnode_handle_t source,
                                 uint32_t out, hbn_vnode_handle_t dest, uint32_t in) {
  assert(source >= 100 && source < 104 && dest == source + 300 && out == 0 && in == 0);
  ++stub.isp_bind_calls;
  return 0;
}
hobot_status hbn_vflow_start(hbn_vflow_handle_t) {
  ++stub.flow_start_calls;
  if (stub.flow_start_calls == stub.flow_start_failure_call) return -7;
  return 0;
}
hobot_status hbn_vflow_stop(hbn_vflow_handle_t) {
  if (stub.require_sources_quiesced && !stub.sources_quiesced) {
    ++stub.flow_stops_before_sources_quiesced;
  }
  ++stub.flow_stop_calls;
  return 0;
}

}  // extern "C"

extern "C" int32_t hbn_isp_set_exposure_attr(hbn_vnode_handle_t handle, hbn_isp_exposure_attr_t* attr) {
  ++stub.exposure_sets;
  if (stub.fail_exposure_set) return -9;
  stub.exposure_attributes[handle - 400] = *attr;
  return 0;
}
extern "C" int32_t hbn_isp_get_exposure_attr(hbn_vnode_handle_t handle, hbn_isp_exposure_attr_t* attr) {
  *attr = stub.exposure_attributes[handle - 400];
  return 0;
}

int main() {
  run_nv12_staggered_start_case();
  run_nv12_case(false, false, true);
  run_nv12_case(false, false, true, true);
  run_nv12_case();
  run_nv12_case(true);
  run_nv12_case(false, true);
  run_nv12_group_case();
  run_nv12_group_case(true);
  for (unsigned profile = 1; profile < 9; ++profile) run_nv12_group_case(false, profile);
  run_nv12_group_case(false, 4, true);
  run_nv12_group_case(false, 4, false, true);
  // Initial release fails, close-stage retry succeeds and is counted.
  run_release_case(1, 2, 1);
  // Initial release and both bounded close attempts fail. The VIN is closed,
  // leased bookkeeping is cleared, and the destructor must not release again.
  run_release_case(99, 3, 0);
  run_exposure_case();
  run_four_camera_skew_case();
  run_prestart_stop_case();
  run_start_failure_case();
  run_prepared_exception_case();
  run_ready_exception_case();
  run_stopping_exception_case();
  std::cout << "PASS: X5 readiness, rollback, release retry, padding and skew\n";
  return 0;
}
