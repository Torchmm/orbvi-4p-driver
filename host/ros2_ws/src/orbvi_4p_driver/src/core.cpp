#include "orbvi_4p_driver/core.hpp"

#include "orbvi_usb/raw10.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace orbvi::usb::ros2 {
namespace {

enum class MosaicColor : std::uint8_t { red, green, blue };

std::array<MosaicColor, 4> mosaic(ColorFilter filter) {
  using C = MosaicColor;
  switch (filter) {
    case ColorFilter::rggb:
      return {C::red, C::green, C::green, C::blue};
    case ColorFilter::grbg:
      return {C::green, C::red, C::blue, C::green};
    case ColorFilter::gbrg:
      return {C::green, C::blue, C::red, C::green};
    case ColorFilter::bggr:
      return {C::blue, C::green, C::green, C::red};
    default:
      return {C::green, C::green, C::green, C::green};
  }
}

ColorFilter filter_from_mosaic(const std::array<MosaicColor, 4>& value) {
  for (const auto filter : {ColorFilter::rggb, ColorFilter::grbg,
                            ColorFilter::gbrg, ColorFilter::bggr}) {
    if (mosaic(filter) == value) return filter;
  }
  return ColorFilter::unknown;
}

ColorFilter rotate_filter(ColorFilter filter, Rotation rotation,
                          std::uint32_t width, std::uint32_t height) {
  if (filter == ColorFilter::mono || rotation == Rotation::deg0) return filter;
  if (filter == ColorFilter::unknown) return filter;
  const auto source = mosaic(filter);
  std::array<MosaicColor, 4> destination{};
  for (std::uint32_t dy = 0; dy < 2; ++dy) {
    for (std::uint32_t dx = 0; dx < 2; ++dx) {
      std::uint32_t sx = 0;
      std::uint32_t sy = 0;
      switch (rotation) {
        case Rotation::deg0:
          sx = dx;
          sy = dy;
          break;
        case Rotation::deg90_cw:
          sx = dy;
          sy = height - 1U - dx;
          break;
        case Rotation::deg180:
          sx = width - 1U - dx;
          sy = height - 1U - dy;
          break;
        case Rotation::deg270_cw:
          sx = width - 1U - dy;
          sy = dx;
          break;
      }
      destination[dy * 2U + dx] = source[(sy & 1U) * 2U + (sx & 1U)];
    }
  }
  return filter_from_mosaic(destination);
}

std::string image_encoding(ColorFilter filter, unsigned bits) {
  const char* suffix = bits == 8 ? "8" : "16";
  switch (filter) {
    case ColorFilter::mono:
      return bits == 8 ? "mono8" : "mono16";
    case ColorFilter::rggb:
      return std::string("bayer_rggb") + suffix;
    case ColorFilter::grbg:
      return std::string("bayer_grbg") + suffix;
    case ColorFilter::gbrg:
      return std::string("bayer_gbrg") + suffix;
    case ColorFilter::bggr:
      return std::string("bayer_bggr") + suffix;
    default:
      return {};
  }
}

void transform_dimensions(std::uint32_t width, std::uint32_t height,
                          Rotation rotation, std::uint32_t& output_width,
                          std::uint32_t& output_height) noexcept {
  if (rotation == Rotation::deg90_cw || rotation == Rotation::deg270_cw) {
    output_width = height;
    output_height = width;
  } else {
    output_width = width;
    output_height = height;
  }
}

bool add_checked(std::int64_t left, std::int64_t right,
                 std::int64_t& output) noexcept {
  if ((right > 0 && left > std::numeric_limits<std::int64_t>::max() - right) ||
      (right < 0 && left < std::numeric_limits<std::int64_t>::min() - right)) return false;
  output = left + right;
  return true;
}

bool difference_exceeds(std::int64_t left, std::int64_t right,
                        std::int64_t limit) noexcept {
  const auto distance = left >= right
      ? std::uint64_t(left) - std::uint64_t(right)
      : std::uint64_t(right) - std::uint64_t(left);
  return distance > static_cast<std::uint64_t>(limit);
}

void copy_rotated_pixel(const std::uint8_t* source, std::uint8_t* destination,
                        unsigned bytes_per_pixel) noexcept {
  destination[0] = source[0];
  if (bytes_per_pixel == 2U) destination[1] = source[1];
}

// Fuse packed RAW10 decoding and rotation; tiles keep transposed writes local.
void unpack_and_rotate_mipi_raw10(const ImageDescriptor& descriptor,
                                 const std::uint8_t* pixels, Rotation rotation,
                                 PreparedImage& output) noexcept {
  constexpr std::uint32_t tile = 32;
  for (std::uint32_t top = 0; top < descriptor.height; top += tile) {
    for (std::uint32_t left = 0; left < descriptor.width; left += tile) {
      const auto bottom = std::min(top + tile, descriptor.height);
      const auto right = std::min(left + tile, descriptor.width);
      for (std::uint32_t y = top; y < bottom; ++y) {
        const auto* row = pixels + std::size_t(y) * descriptor.stride;
        for (std::uint32_t x = left; x < right; x += 4) {
          const auto* packed = row + std::size_t(x / 4) * 5;
          for (unsigned index = 0; index < 4; ++index) {
            const auto sx = x + index;
            const auto sample = static_cast<std::uint16_t>(
                (std::uint16_t(packed[index]) << 2U) |
                ((packed[4] >> (index * 2U)) & 3U));
            auto dx = sx, dy = y;
            switch (rotation) {
              case Rotation::deg0: break;
              case Rotation::deg90_cw: dx = descriptor.height - 1U - y; dy = sx; break;
              case Rotation::deg180: dx = descriptor.width - 1U - sx; dy = descriptor.height - 1U - y; break;
              case Rotation::deg270_cw: dx = y; dy = descriptor.width - 1U - sx; break;
            }
            auto* dest = output.data.data() + std::size_t(dy) * output.step + std::size_t(dx) * 2;
            dest[0] = static_cast<std::uint8_t>(sample & 0xffU);
            dest[1] = static_cast<std::uint8_t>(sample >> 8U);
          }
        }
      }
    }
  }
}

}  // namespace

bool parse_rotation(std::int64_t degrees, Rotation& output,
                    std::string& error) noexcept {
  switch (degrees) {
    case 0:
      output = Rotation::deg0;
      break;
    case 90:
      output = Rotation::deg90_cw;
      break;
    case 180:
      output = Rotation::deg180;
      break;
    case 270:
      output = Rotation::deg270_cw;
      break;
    default:
      error = "rotation must be one of 0, 90, 180 or 270 degrees clockwise";
      return false;
  }
  error.clear();
  return true;
}

bool prepare_image(const ImageDescriptor& descriptor,
                   const std::uint8_t* pixels, std::size_t pixel_bytes,
                   Rotation additional_rotation, PreparedImage& output,
                   std::string& error) {
  output = PreparedImage{};
  if (descriptor.pixel_format == PixelFormat::nv12) {
    const auto w = descriptor.width, h = descriptor.height, stride = descriptor.stride;
    const std::uint64_t expected = static_cast<std::uint64_t>(stride) * (static_cast<std::uint64_t>(h) + h / 2U);
    if (!pixels || !w || !h || (w & 1U) || (h & 1U) || (stride & 1U) ||
        stride < w || pixel_bytes != descriptor.data_size || pixel_bytes != expected ||
        descriptor.color_filter != ColorFilter::unknown ||
        (additional_rotation != Rotation::deg0 && additional_rotation != Rotation::deg90_cw && additional_rotation != Rotation::deg180 && additional_rotation != Rotation::deg270_cw)) {
      error = "invalid NV12 storage geometry or rotation";
      return false;
    }
    output.pixel_format = PixelFormat::nv12;
    output.color_filter = ColorFilter::unknown;
    output.ros_encoding = "nv12";
    transform_dimensions(w, h, additional_rotation, output.width, output.height);
    if (additional_rotation == Rotation::deg0) {
      output.step = stride;
      output.data.assign(pixels, pixels + pixel_bytes);
    } else {
      output.step = output.width;
      output.data.resize(static_cast<std::size_t>(output.step) * (output.height + output.height / 2U));
      // Rotate UV as indivisible two-byte chroma cells, independently of Y.
      for (unsigned plane = 0; plane < 2; ++plane) {
        const auto sw = plane ? w / 2U : w;
        const auto sh = plane ? h / 2U : h;
        const unsigned cell = plane ? 2U : 1U;
        const auto* source = pixels + (plane ? static_cast<std::size_t>(stride) * h : 0U);
        auto* dest = output.data.data() + (plane ? static_cast<std::size_t>(output.step) * output.height : 0U);
        for (std::uint32_t y = 0; y < sh; ++y) {
          for (std::uint32_t x = 0; x < sw; ++x) {
            std::uint32_t dx = 0, dy = 0;
            switch (additional_rotation) {
              case Rotation::deg90_cw: dx = sh - 1U - y; dy = x; break;
              case Rotation::deg180: dx = sw - 1U - x; dy = sh - 1U - y; break;
              case Rotation::deg270_cw: dx = y; dy = sw - 1U - x; break;
              default: break;
            }
            std::memcpy(dest + static_cast<std::size_t>(dy) * output.step + dx * cell,
                        source + static_cast<std::size_t>(y) * stride + x * cell, cell);
          }
        }
      }
    }
    error.clear();
    return true;
  }
  if (!pixels || descriptor.width == 0 || descriptor.height == 0 ||
      descriptor.stride == 0 || pixel_bytes != descriptor.data_size ||
      static_cast<std::uint64_t>(descriptor.stride) * descriptor.height !=
          pixel_bytes) {
    error = "invalid image storage geometry";
    return false;
  }

  unsigned bytes_per_pixel = 0;
  unsigned bits = 0;
  bool packed_raw10 = false;
  switch (descriptor.pixel_format) {
    case PixelFormat::raw10_le16:
    case PixelFormat::raw10_le16_msb:
      bytes_per_pixel = 2;
      bits = 16;
      break;
    case PixelFormat::raw8:
      bytes_per_pixel = 1;
      bits = 8;
      break;
    case PixelFormat::raw10_mipi_packed:
      bytes_per_pixel = 2;
      bits = 16;
      packed_raw10 = true;
      break;
    default:
      error = "unknown image pixel format";
      return false;
  }

  if (descriptor.color_filter != ColorFilter::mono &&
      (descriptor.width < 2 || descriptor.height < 2)) {
    error = "Bayer image dimensions must cover a complete 2x2 mosaic";
    return false;
  }

  std::size_t source_active_row_bytes = 0;
  if (packed_raw10) {
    if (!raw10_active_row_bytes(descriptor.width, descriptor.pixel_format,
                                source_active_row_bytes, error)) {
      error = "invalid packed RAW10 geometry: " + error;
      return false;
    }
  } else {
    source_active_row_bytes =
        static_cast<std::size_t>(descriptor.width) * bytes_per_pixel;
  }
  if (source_active_row_bytes > descriptor.stride) {
    error = "image stride is shorter than the active row";
    return false;
  }
  const ColorFilter output_filter = rotate_filter(
      descriptor.color_filter, additional_rotation, descriptor.width,
      descriptor.height);
  const std::string encoding = image_encoding(output_filter, bits);
  if (encoding.empty()) {
    error = "image color-filter order is unknown";
    return false;
  }

  output.pixel_format = packed_raw10 ? PixelFormat::raw10_le16
                                     : descriptor.pixel_format;
  output.color_filter = output_filter;
  output.ros_encoding = encoding;
  transform_dimensions(descriptor.width, descriptor.height,
                       additional_rotation, output.width, output.height);
  if (additional_rotation == Rotation::deg0 && !packed_raw10) {
    output.step = descriptor.stride;
    output.data.assign(pixels, pixels + pixel_bytes);
    error.clear();
    return true;
  }

  const std::uint64_t output_step =
      static_cast<std::uint64_t>(output.width) * bytes_per_pixel;
  const std::uint64_t output_size = output_step * output.height;
  if (output_step > std::numeric_limits<std::uint32_t>::max() ||
      output_size > std::numeric_limits<std::size_t>::max()) {
    error = "rotated image size overflows host address space";
    return false;
  }
  output.step = static_cast<std::uint32_t>(output_step);
  output.data.resize(static_cast<std::size_t>(output_size));

  if (packed_raw10) {
    unpack_and_rotate_mipi_raw10(descriptor, pixels, additional_rotation,
                                 output);
    error.clear();
    return true;
  }

  for (std::uint32_t sy = 0; sy < descriptor.height; ++sy) {
    for (std::uint32_t sx = 0; sx < descriptor.width; ++sx) {
      std::uint32_t dx = 0;
      std::uint32_t dy = 0;
      switch (additional_rotation) {
        case Rotation::deg0:
          break;
        case Rotation::deg90_cw:
          dx = descriptor.height - 1U - sy;
          dy = sx;
          break;
        case Rotation::deg180:
          dx = descriptor.width - 1U - sx;
          dy = descriptor.height - 1U - sy;
          break;
        case Rotation::deg270_cw:
          dx = sy;
          dy = descriptor.width - 1U - sx;
          break;
      }
      const auto* source = pixels +
                           static_cast<std::size_t>(sy) * descriptor.stride +
                           static_cast<std::size_t>(sx) * bytes_per_pixel;
      auto* destination = output.data.data() +
                          static_cast<std::size_t>(dy) * output.step +
                          static_cast<std::size_t>(dx) * bytes_per_pixel;
      copy_rotated_pixel(source, destination, bytes_per_pixel);
    }
  }
  error.clear();
  return true;
}

ImagePreparationPool::ImagePreparationPool(std::size_t worker_count) {
  if (worker_count == 0 || worker_count > 4) {
    throw std::invalid_argument(
        "image preparation worker count must be in [1, 4]");
  }
  workers_.reserve(worker_count);
  try {
    for (std::size_t index = 0; index < worker_count; ++index) {
      workers_.emplace_back(&ImagePreparationPool::worker_loop, this);
    }
  } catch (...) {
    stop_and_join();
    throw;
  }
}

ImagePreparationPool::~ImagePreparationPool() { stop_and_join(); }

bool ImagePreparationPool::prepare(
    const std::array<ImagePreparationRequest, 4>& requests,
    std::array<ImagePreparationResult, 4>& results, std::string& error) {
  std::lock_guard<std::mutex> submit_lock(submit_mutex_);
  std::unique_lock<std::mutex> state_lock(state_mutex_);
  if (stopping_) {
    error = "image preparation pool is stopping";
    return false;
  }
  for (auto& result : results) result = ImagePreparationResult{};
  requests_ = &requests;
  results_ = &results;
  next_job_ = 0;
  completed_jobs_ = 0;
  ++generation_;
  work_condition_.notify_all();
  done_condition_.wait(state_lock,
                       [this] { return stopping_ || completed_jobs_ == 4; });
  if (stopping_) {
    error = "image preparation pool stopped before completing the group";
    return false;
  }
  requests_ = nullptr;
  results_ = nullptr;
  error.clear();
  return true;
}

void ImagePreparationPool::worker_loop() {
  std::uint64_t observed_generation = 0;
  for (;;) {
    ImagePreparationRequest request;
    std::size_t job = 0;
    {
      std::unique_lock<std::mutex> lock(state_mutex_);
      work_condition_.wait(lock, [&] {
        return stopping_ || generation_ != observed_generation;
      });
      if (stopping_) return;
      observed_generation = generation_;
      if (next_job_ >= 4 || requests_ == nullptr || results_ == nullptr) {
        continue;
      }
      job = next_job_++;
      request = (*requests_)[job];
    }

    for (;;) {
      ImagePreparationResult result;
      result.present = request.present;
      if (!request.present) {
        result.success = true;
      } else if (request.pixels == nullptr || request.pixel_bytes == 0) {
        result.error = "invalid image preparation request storage";
      } else {
        if (request.verify_data_crc) {
          const auto crc_start = std::chrono::steady_clock::now();
          const auto actual_crc =
              crc32_iso_hdlc(request.pixels, request.pixel_bytes);
          result.crc_wall_ns = static_cast<std::uint64_t>(
              std::chrono::duration_cast<std::chrono::nanoseconds>(
                  std::chrono::steady_clock::now() - crc_start)
                  .count());
          if (actual_crc != request.expected_data_crc32) {
            result.crc_mismatch = true;
            result.error = "image data CRC mismatch";
          }
        }
        if (!result.crc_mismatch) {
          const auto transform_start = std::chrono::steady_clock::now();
          try {
            result.success = prepare_image(
                request.descriptor, request.pixels, request.pixel_bytes,
                request.rotation, result.image, result.error);
          } catch (const std::exception& exception) {
            result.error = std::string("image preparation exception: ") +
                           exception.what();
          } catch (...) {
            result.error = "unknown image preparation exception";
          }
          result.transform_wall_ns = static_cast<std::uint64_t>(
              std::chrono::duration_cast<std::chrono::nanoseconds>(
                  std::chrono::steady_clock::now() - transform_start)
                  .count());
        }
      }

      {
        std::unique_lock<std::mutex> lock(state_mutex_);
        (*results_)[job] = std::move(result);
        ++completed_jobs_;
        if (completed_jobs_ == 4) done_condition_.notify_one();
        if (next_job_ >= 4) break;
        job = next_job_++;
        request = (*requests_)[job];
      }
    }
  }
}

void ImagePreparationPool::stop_and_join() noexcept {
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    stopping_ = true;
  }
  work_condition_.notify_all();
  done_condition_.notify_all();
  for (auto& worker : workers_) {
    if (worker.joinable()) worker.join();
  }
  workers_.clear();
}

MonotonicTimeMapper::MonotonicTimeMapper(TimeMapperConfig config)
    : config_(config) {
  if (config_.calibration_samples == 0 ||
      config_.maximum_ros_steady_jump_ns < 0 ||
      config_.maximum_delivery_residual_ns < 0) {
    throw std::invalid_argument("invalid monotonic time mapper configuration");
  }
}

void MonotonicTimeMapper::reset(
    std::uint64_t producer_start_monotonic_ns) noexcept {
  producer_start_monotonic_ns_ = producer_start_monotonic_ns;
  accepted_observations_ = 0;
  rejected_observations_ = 0;
  minimum_candidate_offset_ns_ = 0;
  frozen_board_to_steady_offset_ns_ = 0;
  ros_to_steady_offset_ns_ = 0;
  latest_residual_ns_ = 0;
  maximum_residual_ns_ = 0;
  have_candidate_ = false;
  have_ros_offset_ = false;
  ready_ = false;
  valid_ = producer_start_monotonic_ns != 0 &&
           producer_start_monotonic_ns <=
               static_cast<std::uint64_t>(
                   std::numeric_limits<std::int64_t>::max());
  error_ = valid_ ? std::string{} : "invalid producer CLOCK_MONOTONIC epoch";
}

bool MonotonicTimeMapper::fail_observation(const char* message) noexcept {
  ++rejected_observations_;
  error_ = message;
  return false;
}

bool MonotonicTimeMapper::observe(
    std::uint64_t producer_monotonic_ns,
    std::uint64_t host_receive_steady_ns,
    std::int64_t host_receive_ros_ns) noexcept {
  if (!valid_) return fail_observation("time mapper is not valid");
  if (producer_monotonic_ns < producer_start_monotonic_ns_) {
    return fail_observation("sensor timestamp precedes producer session start");
  }
  const auto signed_limit = static_cast<std::uint64_t>(
      std::numeric_limits<std::int64_t>::max());
  if (producer_monotonic_ns > signed_limit ||
      host_receive_steady_ns > signed_limit || host_receive_ros_ns <= 0) {
    return fail_observation("timestamp cannot be represented as signed nanoseconds");
  }
  const auto board = static_cast<std::int64_t>(producer_monotonic_ns);
  const auto steady = static_cast<std::int64_t>(host_receive_steady_ns);
  const std::int64_t candidate_offset = steady - board;
  const std::int64_t ros_offset = host_receive_ros_ns - steady;
  if (have_ros_offset_ &&
      difference_exceeds(ros_offset, ros_to_steady_offset_ns_,
                         config_.maximum_ros_steady_jump_ns)) {
    ++rejected_observations_;
    valid_ = false;
    ready_ = false;
    error_ = "ROS clock jumped relative to host steady clock";
    return false;
  }
  ros_to_steady_offset_ns_ = ros_offset;
  have_ros_offset_ = true;

  if (!have_candidate_ || candidate_offset < minimum_candidate_offset_ns_) {
    minimum_candidate_offset_ns_ = candidate_offset;
    have_candidate_ = true;
  }
  ++accepted_observations_;
  if (!ready_ && accepted_observations_ >= config_.calibration_samples) {
    frozen_board_to_steady_offset_ns_ = minimum_candidate_offset_ns_;
    ready_ = true;
  }
  const std::int64_t reference =
      ready_ ? frozen_board_to_steady_offset_ns_ : minimum_candidate_offset_ns_;
  latest_residual_ns_ = candidate_offset - reference;
  if (latest_residual_ns_ > maximum_residual_ns_) {
    maximum_residual_ns_ = latest_residual_ns_;
  }
  error_.clear();
  return true;
}

std::optional<std::int64_t> MonotonicTimeMapper::to_ros_time(
    std::uint64_t producer_monotonic_ns) const noexcept {
  if (!valid_ || !ready_ || !have_ros_offset_ ||
      producer_monotonic_ns < producer_start_monotonic_ns_ ||
      producer_monotonic_ns > static_cast<std::uint64_t>(
                                  std::numeric_limits<std::int64_t>::max())) {
    return std::nullopt;
  }
  std::int64_t host_steady = 0;
  if (!add_checked(static_cast<std::int64_t>(producer_monotonic_ns),
                   frozen_board_to_steady_offset_ns_, host_steady)) {
    return std::nullopt;
  }
  std::int64_t ros_time = 0;
  if (!add_checked(host_steady, ros_to_steady_offset_ns_, ros_time) ||
      ros_time <= 0) {
    return std::nullopt;
  }
  return ros_time;
}

TimeMapperStatus MonotonicTimeMapper::status() const {
  TimeMapperStatus result;
  result.valid = valid_;
  result.ready = ready_;
  result.residual_within_limit =
      ready_ && !difference_exceeds(latest_residual_ns_, 0,
                                    config_.maximum_delivery_residual_ns);
  result.producer_start_monotonic_ns = producer_start_monotonic_ns_;
  result.accepted_observations = accepted_observations_;
  result.rejected_observations = rejected_observations_;
  result.board_to_host_steady_offset_ns =
      ready_ ? frozen_board_to_steady_offset_ns_
             : minimum_candidate_offset_ns_;
  result.ros_to_host_steady_offset_ns = ros_to_steady_offset_ns_;
  result.latest_delivery_residual_ns = latest_residual_ns_;
  result.maximum_delivery_residual_ns = maximum_residual_ns_;
  result.delivery_residual_limit_ns =
      config_.maximum_delivery_residual_ns;
  result.error = error_;
  return result;
}

BoardToHostTimeMapper::BoardToHostTimeMapper(BoardToHostTimeMapperConfig config)
    : config_(config) {
  if (config_.calibration_samples == 0 || config_.maximum_host_clock_jump_ns < 0)
    throw std::invalid_argument("invalid board-to-host clock mapping configuration");
  state_.error = "waiting for valid board acquisition time";
}

bool BoardToHostTimeMapper::eligible(const TimeSyncMetadata& metadata) const noexcept {
  return valid_time_sync_metadata(metadata) &&
      metadata.state == TimeSyncState::board_clock &&
      metadata.source == TimeSource::system_clock &&
      metadata.sensor_time_mapping_valid() &&
      metadata.sync_age_ms <= config_.maximum_sync_age_ms &&
      (config_.maximum_estimated_error_ns == 0 ||
       metadata.estimated_error_ns <= config_.maximum_estimated_error_ns) &&
      metadata.synchronized_timestamp_ns <=
          static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
}

void BoardToHostTimeMapper::reset() noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  have_epoch_ = false;
  have_observation_ = false;
  state_.ready = false;
  state_.sync_generation = 0;
  state_.observations = 0;
  state_.calibration_span_ns = 0;
  ++state_.model_revision;
  ++state_.resets;
  state_.error = "waiting for valid board acquisition time";
}

void BoardToHostTimeMapper::begin_epoch(const TimeSyncMetadata& metadata) noexcept {
  session_id_ = metadata.session_id;
  have_epoch_ = true;
  have_observation_ = false;
  state_.ready = false;
  state_.sync_generation = metadata.sync_generation;
  state_.observations = 0;
  state_.calibration_span_ns = 0;
  state_.board_to_host_offset_ns = 0;
  state_.latest_delivery_residual_ns = 0;
  state_.minimum_delivery_residual_ns = 0;
  state_.maximum_delivery_residual_ns = 0;
  ++state_.model_revision;
  ++state_.resets;
  state_.error = "calibrating the shared board-to-host clock offset";
}

bool BoardToHostTimeMapper::observe(const TimeSyncMetadata& metadata,
    std::uint64_t host_receive_steady_ns,
    std::int64_t host_receive_system_ns) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!eligible(metadata) || host_receive_system_ns <= 0 ||
      host_receive_steady_ns >
          static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
    ++state_.invalid_observations;
    return false;
  }
  if (have_epoch_ && metadata.session_id == session_id_ &&
      metadata.sync_generation < state_.sync_generation) {
    ++state_.obsolete_observations;
    return false;
  }
  if (!have_epoch_ || metadata.session_id != session_id_ ||
      metadata.sync_generation != state_.sync_generation) begin_epoch(metadata);
  const auto host_epoch_offset = host_receive_system_ns -
      static_cast<std::int64_t>(host_receive_steady_ns);
  if (have_observation_ && difference_exceeds(host_epoch_offset,
          last_system_minus_steady_ns_, config_.maximum_host_clock_jump_ns)) {
    ++state_.host_clock_jumps;
    begin_epoch(metadata);
  }
  const auto candidate = host_receive_system_ns -
      static_cast<std::int64_t>(metadata.synchronized_timestamp_ns);
  if (!have_observation_) {
    first_receive_steady_ns_ = last_receive_steady_ns_ = host_receive_steady_ns;
    minimum_candidate_offset_ns_ = candidate;
  } else {
    first_receive_steady_ns_ = std::min(first_receive_steady_ns_, host_receive_steady_ns);
    last_receive_steady_ns_ = std::max(last_receive_steady_ns_, host_receive_steady_ns);
    minimum_candidate_offset_ns_ = std::min(minimum_candidate_offset_ns_, candidate);
  }
  last_system_minus_steady_ns_ = host_epoch_offset;
  have_observation_ = true;
  ++state_.observations;
  state_.calibration_span_ns = last_receive_steady_ns_ - first_receive_steady_ns_;
  if (!state_.ready && state_.observations >= config_.calibration_samples &&
      state_.calibration_span_ns >= config_.minimum_calibration_span_ns) {
    state_.board_to_host_offset_ns = minimum_candidate_offset_ns_;
    state_.ready = true;
    state_.error.clear();
  }
  const auto reference = state_.ready ? state_.board_to_host_offset_ns
                                    : minimum_candidate_offset_ns_;
  std::int64_t residual = 0;
  if (!add_checked(candidate, -reference, residual)) {
    ++state_.invalid_observations;
    return false;
  }
  state_.latest_delivery_residual_ns = residual;
  state_.minimum_delivery_residual_ns = std::min(state_.minimum_delivery_residual_ns, residual);
  state_.maximum_delivery_residual_ns = std::max(state_.maximum_delivery_residual_ns, residual);
  return true;
}

std::optional<std::int64_t> BoardToHostTimeMapper::to_host_time(
    const TimeSyncMetadata& metadata) const noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!state_.ready || !eligible(metadata) || metadata.session_id != session_id_ ||
      metadata.sync_generation != state_.sync_generation) return std::nullopt;
  std::int64_t mapped = 0;
  if (!add_checked(static_cast<std::int64_t>(metadata.synchronized_timestamp_ns),
                   state_.board_to_host_offset_ns, mapped) || mapped <= 0)
    return std::nullopt;
  return mapped;
}

BoardToHostTimeMapperStatus BoardToHostTimeMapper::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

TimestampSelector::TimestampSelector(TimestampSelectionConfig config)
    : config_(config) {
  if (config_.maximum_timeline_jump_ns < 0) {
    throw std::invalid_argument("negative timestamp jump limit");
  }
}

void TimestampSelector::reset() noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  have_previous_ = false;
  previous_source_ = SelectedTimeSource::host_fallback;
  previous_generation_ = 0;
  previous_device_source_ = TimeSource::unknown;
  previous_session_id_ = {};
  previous_timestamp_ns_ = 0;
  previous_host_receive_ros_ns_ = 0;
}

TimestampSelection TimestampSelector::select(
    const TimeSyncMetadata& metadata, std::int64_t host_receive_ros_ns,
    bool use_sim_time) noexcept {
  std::lock_guard<std::mutex> lock(mutex_);
  TimestampSelection result;
  result.metadata_valid = valid_time_sync_metadata(metadata);
  result.metadata_expired =
      metadata.sync_age_ms > config_.maximum_sync_age_ms;
  const bool error_acceptable =
      config_.maximum_estimated_error_ns == 0 ||
      metadata.estimated_error_ns <= config_.maximum_estimated_error_ns;
  const bool trusted_device_time =
      !use_sim_time && result.metadata_valid && !result.metadata_expired &&
      error_acceptable && metadata.state == TimeSyncState::utc_locked &&
      (metadata.flags & kTimeAbsoluteValid) != 0 &&
      (metadata.flags & kTimeSensorMappingValid) != 0 &&
      metadata.synchronized_timestamp_ns > 0 &&
      metadata.synchronized_timestamp_ns <=
          static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());

  const bool local_board_time = config_.allow_board_clock && !use_sim_time &&
      result.metadata_valid && !result.metadata_expired && error_acceptable &&
      metadata.state == TimeSyncState::board_clock &&
      metadata.source == TimeSource::system_clock &&
      metadata.sensor_time_mapping_valid() &&
      metadata.synchronized_timestamp_ns <=
          static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max());
  const bool device_time = trusted_device_time || local_board_time;
  if (config_.require_device_sync && !device_time) return result;

  result.source = trusted_device_time ? SelectedTimeSource::device_sync
                                      : local_board_time ? SelectedTimeSource::board_clock
                                                         : SelectedTimeSource::host_fallback;
  result.timestamp_ns = device_time
                            ? static_cast<std::int64_t>(
                                  metadata.synchronized_timestamp_ns)
                            : host_receive_ros_ns;
  if (result.timestamp_ns <= 0) return result;

  if (have_previous_) {
    result.source_changed = result.source != previous_source_;
    result.generation_changed =
        device_time &&
        previous_source_ != SelectedTimeSource::host_fallback &&
        metadata.sync_generation != previous_generation_;
    // Host and externally synchronised clocks may have different epochs.
    // Accept an explicit source/device timeline transition without treating it
    // as an in-stream regression; retain the source/generation diagnostics.
    const bool new_device_timeline = result.source_changed ||
        (device_time && (result.generation_changed ||
                        metadata.source != previous_device_source_ ||
                        metadata.session_id != previous_session_id_));
    // Multiple records may share the same host receive timestamp. Preserve
    // that timestamp instead of dropping samples or inventing nanoseconds.
    result.timestamp_regressed = !new_device_timeline &&
        (result.timestamp_ns < previous_timestamp_ns_ ||
         (device_time && result.timestamp_ns == previous_timestamp_ns_));
    if (!config_.require_device_sync && previous_host_receive_ros_ns_ > 0) {
      const auto stamp_delta = result.timestamp_ns - previous_timestamp_ns_;
      const auto receive_delta =
          host_receive_ros_ns - previous_host_receive_ros_ns_;
      result.timeline_jumped =
          difference_exceeds(stamp_delta, receive_delta,
                             config_.maximum_timeline_jump_ns);
    }
  }

  // Regressions within one source/timeline are rejected. In particular, a
  // malformed externally synchronised sequence is not relabelled as host time.
  if (result.timestamp_regressed) return result;

  result.valid = true;
  have_previous_ = true;
  previous_source_ = result.source;
  previous_generation_ = device_time ? metadata.sync_generation : 0;
  previous_device_source_ = metadata.source;
  previous_session_id_ = metadata.session_id;
  previous_timestamp_ns_ = result.timestamp_ns;
  previous_host_receive_ros_ns_ = host_receive_ros_ns;
  return result;
}

}  // namespace orbvi::usb::ros2
