#include "orbvi_usb/raw8_uvc.hpp"

#include <algorithm>
#include <array>
#include <condition_variable>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace orbvi::usb {
namespace {

constexpr std::array<unsigned, 4> kTransportOrder{{0, 1, 3, 2}};
constexpr std::uint16_t kMetadataMagic0 = 0x5855;
constexpr std::uint16_t kMetadataMagic1 = 0x5643;
constexpr std::uint16_t kLayoutC1C2C4C3Rotated = 1;
constexpr std::uint16_t kLayoutC1C2C4C3NativeLinear = 2;
constexpr std::uint16_t kHeaderWords = 32;
constexpr std::size_t kCrcByteOffset = 96U * 2U;
constexpr std::size_t kTimeExtensionOffset = 98U * 2U;
constexpr std::size_t kTimeExtensionBytes = 104U;
constexpr std::uint32_t kTimeExtensionMagic = 0x334d5354U;  // "TSM3"
constexpr std::size_t kTimeExtensionCrcOffset = 44U;
constexpr std::uint16_t kSocketVersion = 1;
constexpr std::size_t kSocketHeaderCrcOffset = 12;

enum class MosaicColor : std::uint8_t { red, green, blue };

std::uint16_t load_le16(const std::uint8_t* data) noexcept {
  return static_cast<std::uint16_t>(data[0]) |
         static_cast<std::uint16_t>(
             static_cast<std::uint16_t>(data[1]) << 8U);
}

std::uint32_t load_le32(const std::uint8_t* data) noexcept {
  return static_cast<std::uint32_t>(data[0]) |
         (static_cast<std::uint32_t>(data[1]) << 8U) |
         (static_cast<std::uint32_t>(data[2]) << 16U) |
         (static_cast<std::uint32_t>(data[3]) << 24U);
}

std::uint64_t load_le64(const std::uint8_t* data) noexcept {
  return static_cast<std::uint64_t>(load_le32(data)) |
         (static_cast<std::uint64_t>(load_le32(data + 4U)) << 32U);
}

void store_le16(std::uint8_t* data, std::uint16_t value) noexcept {
  data[0] = static_cast<std::uint8_t>(value);
  data[1] = static_cast<std::uint8_t>(value >> 8U);
}

void store_le32(std::uint8_t* data, std::uint32_t value) noexcept {
  data[0] = static_cast<std::uint8_t>(value);
  data[1] = static_cast<std::uint8_t>(value >> 8U);
  data[2] = static_cast<std::uint8_t>(value >> 16U);
  data[3] = static_cast<std::uint8_t>(value >> 24U);
}

void store_le64(std::uint8_t* data, std::uint64_t value) noexcept {
  store_le32(data, static_cast<std::uint32_t>(value));
  store_le32(data + 4U, static_cast<std::uint32_t>(value >> 32U));
}

TimeSyncMetadata normalized_time_metadata(
    const Raw8UvcEncodeOptions& options) noexcept {
  auto value = options.time_sync;
  if (value.raw_timestamp_ns == 0) {
    value.raw_timestamp_ns = options.image_time_ns;
  }
  if (value.clock_domain == TimestampClockDomain::unknown) {
    if (options.time_domain == Raw8UvcTimeDomain::board_monotonic) {
      value.clock_domain = TimestampClockDomain::board_monotonic;
    } else if (options.time_domain ==
               Raw8UvcTimeDomain::board_monotonic_raw) {
      value.clock_domain = TimestampClockDomain::board_monotonic_raw;
    } else {
      value.clock_domain = TimestampClockDomain::sensor_hardware;
    }
  }
  return value;
}

bool valid_camera_time_metadata(const Raw8UvcEncodeOptions& options,
                                const TimeSyncMetadata& value) noexcept {
  if (!valid_time_sync_metadata(value) ||
      value.raw_timestamp_ns != options.image_time_ns) {
    return false;
  }
  const bool mapping_valid = value.sensor_time_mapping_valid();
  for (const auto timestamp : options.camera_synchronized_timestamp_ns) {
    if ((timestamp != 0) != mapping_valid) return false;
  }
  return true;
}

void store_time_metadata(std::uint8_t* row,
                         const Raw8UvcEncodeOptions& options) noexcept {
  const auto value = normalized_time_metadata(options);
  const auto base = kTimeExtensionOffset;
  store_le32(row + base + 0U, kTimeExtensionMagic);
  store_le16(row + base + 4U, value.version);
  store_le16(row + base + 6U, kTimeExtensionBytes);
  row[base + 8U] = static_cast<std::uint8_t>(value.state);
  row[base + 9U] = static_cast<std::uint8_t>(value.clock_domain);
  row[base + 10U] = static_cast<std::uint8_t>(value.source);
  std::uint8_t camera_mask = 0;
  for (std::size_t camera = 0;
       camera < options.camera_synchronized_timestamp_ns.size(); ++camera) {
    if (options.camera_synchronized_timestamp_ns[camera] != 0) {
      camera_mask |= static_cast<std::uint8_t>(1U << camera);
    }
  }
  row[base + 11U] = camera_mask;
  store_le32(row + base + 12U, value.flags);
  store_le64(row + base + 16U, value.raw_timestamp_ns);
  store_le64(row + base + 24U, value.synchronized_timestamp_ns);
  store_le64(row + base + 32U, value.sync_generation);
  store_le32(row + base + 40U, value.sync_age_ms);
  store_le32(row + base + kTimeExtensionCrcOffset, 0);
  store_le64(row + base + 48U, value.estimated_error_ns);
  std::copy(value.session_id.begin(), value.session_id.end(), row + base + 56U);
  for (std::size_t camera = 0;
       camera < options.camera_synchronized_timestamp_ns.size(); ++camera) {
    store_le64(row + base + 72U + camera * 8U,
               options.camera_synchronized_timestamp_ns[camera]);
  }
  store_le32(row + base + kTimeExtensionCrcOffset,
             crc32c_castagnoli(row + base, kTimeExtensionBytes));
}

bool load_time_metadata(const std::uint8_t* row, Raw8UvcMetadata& output,
                        std::string& error) noexcept {
  const auto base = kTimeExtensionOffset;
  if (load_le32(row + base) != kTimeExtensionMagic ||
      load_le16(row + base + 6U) != kTimeExtensionBytes) {
    error = "invalid RAW8 UVC time metadata extension";
    return false;
  }
  const auto stored_extension_crc =
      load_le32(row + base + kTimeExtensionCrcOffset);
  std::array<std::uint8_t, kTimeExtensionBytes> extension{};
  std::copy_n(row + base, extension.size(), extension.begin());
  store_le32(extension.data() + kTimeExtensionCrcOffset, 0);
  if (stored_extension_crc !=
      crc32c_castagnoli(extension.data(), extension.size())) {
    error = "RAW8 UVC time metadata extension CRC32C mismatch";
    return false;
  }
  auto& value = output.time_sync;
  value.version = load_le16(row + base + 4U);
  value.state = static_cast<TimeSyncState>(row[base + 8U]);
  value.clock_domain =
      static_cast<TimestampClockDomain>(row[base + 9U]);
  value.source = static_cast<TimeSource>(row[base + 10U]);
  output.camera_mapping_valid_mask = row[base + 11U];
  value.flags = load_le32(row + base + 12U);
  value.raw_timestamp_ns = load_le64(row + base + 16U);
  value.synchronized_timestamp_ns = load_le64(row + base + 24U);
  value.sync_generation = load_le64(row + base + 32U);
  value.sync_age_ms = load_le32(row + base + 40U);
  value.estimated_error_ns = load_le64(row + base + 48U);
  std::copy_n(row + base + 56U, value.session_id.size(),
              value.session_id.begin());
  for (std::size_t camera = 0;
       camera < output.camera_synchronized_timestamp_ns.size(); ++camera) {
    output.camera_synchronized_timestamp_ns[camera] =
        load_le64(row + base + 72U + camera * 8U);
  }
  if (!valid_time_sync_metadata(value) ||
      value.raw_timestamp_ns != output.image_time_ns ||
      (output.camera_mapping_valid_mask & ~0x0fU) != 0) {
    error = "invalid RAW8 UVC time metadata semantics";
    return false;
  }
  const bool mapping_valid = value.sensor_time_mapping_valid();
  if ((mapping_valid && output.camera_mapping_valid_mask != 0x0fU) ||
      (!mapping_valid && output.camera_mapping_valid_mask != 0)) {
    error = "inconsistent RAW8 UVC camera time mapping mask";
    return false;
  }
  for (std::size_t camera = 0;
       camera < output.camera_synchronized_timestamp_ns.size(); ++camera) {
    const bool present = output.camera_synchronized_timestamp_ns[camera] != 0;
    if (present != ((output.camera_mapping_valid_mask & (1U << camera)) != 0)) {
      error = "inconsistent RAW8 UVC per-camera synchronized timestamp";
      return false;
    }
  }
  return true;
}

std::array<MosaicColor, 4> mosaic(Raw8UvcColorFilter filter) noexcept {
  using C = MosaicColor;
  switch (filter) {
    case Raw8UvcColorFilter::rggb:
      return {C::red, C::green, C::green, C::blue};
    case Raw8UvcColorFilter::grbg:
      return {C::green, C::red, C::blue, C::green};
    case Raw8UvcColorFilter::gbrg:
      return {C::green, C::blue, C::red, C::green};
    case Raw8UvcColorFilter::bggr:
      return {C::blue, C::green, C::green, C::red};
    default:
      return {C::green, C::green, C::green, C::green};
  }
}

Raw8UvcColorFilter filter_from_mosaic(
    const std::array<MosaicColor, 4>& value) noexcept {
  for (const auto filter : {Raw8UvcColorFilter::rggb,
                            Raw8UvcColorFilter::grbg,
                            Raw8UvcColorFilter::gbrg,
                            Raw8UvcColorFilter::bggr}) {
    if (mosaic(filter) == value) return filter;
  }
  return Raw8UvcColorFilter::unknown;
}

bool valid_filter(Raw8UvcColorFilter filter) noexcept {
  return filter == Raw8UvcColorFilter::mono ||
         filter == Raw8UvcColorFilter::rggb ||
         filter == Raw8UvcColorFilter::grbg ||
         filter == Raw8UvcColorFilter::gbrg ||
         filter == Raw8UvcColorFilter::bggr;
}

std::uint16_t pixel_format_code(Raw8UvcColorFilter filter) noexcept {
  // High byte is the stored bit depth, low byte matches the public CFA enum.
  return static_cast<std::uint16_t>(
      0x0800U | static_cast<std::uint16_t>(filter));
}

bool validate_source(const Raw8UvcSourceFrameView& frame, unsigned index,
                     std::string& error) {
  if (!frame.data || frame.width != kRaw8NativeWidth ||
      frame.height != kRaw8NativeHeight ||
      frame.stride < kRaw8NativeWidth * 2U ||
      static_cast<std::uint64_t>(frame.stride) * frame.height != frame.size) {
    error = "camera" + std::to_string(index) +
            ": expected a complete 1088x1280 RAW10 container";
    return false;
  }
  if (frame.camera_id != index) {
    error = "camera" + std::to_string(index) +
            ": physical camera identity mismatch";
    return false;
  }
  if (!valid_filter(frame.color_filter)) {
    error = "camera" + std::to_string(index) + ": unknown Bayer phase";
    return false;
  }
  if (frame.alignment != Raw8UvcAlignment::low_10_bits &&
      frame.alignment != Raw8UvcAlignment::high_10_bits) {
    error = "camera" + std::to_string(index) +
            ": unsupported RAW10 container alignment";
    return false;
  }
  const std::uint16_t carrier = load_le16(frame.data);
  if (carrier != static_cast<std::uint16_t>(frame.frame_id)) {
    error = "camera" + std::to_string(index) +
            ": X5 frame-ID carrier mismatch";
    return false;
  }
  return true;
}

std::uint8_t quantize_word(std::uint16_t word,
                           Raw8UvcAlignment alignment) noexcept {
  if (alignment == Raw8UvcAlignment::low_10_bits) {
    return static_cast<std::uint8_t>((word & 0x03ffU) >> 2U);
  }
  return static_cast<std::uint8_t>(word >> 8U);
}

bool canonical_word(std::uint16_t word,
                    Raw8UvcAlignment alignment) noexcept {
  if (alignment == Raw8UvcAlignment::low_10_bits) {
    return (word & 0xfc00U) == 0;
  }
  return (word & 0x003fU) == 0;
}

void store_camera_metadata(std::uint8_t* row, unsigned slot,
                           const Raw8UvcSourceFrameView& frame,
                           bool carrier_normalized) noexcept {
  const std::size_t base = (32U + slot * 16U) * 2U;
  const auto output_filter = rotate_raw8_color_filter_90_cw(
      frame.color_filter, frame.width, frame.height);
  store_le16(row + base + 0U, frame.camera_id);
  store_le16(row + base + 2U, pixel_format_code(output_filter));
  store_le64(row + base + 4U, frame.sensor_timestamp_ns);
  store_le32(row + base + 12U, frame.exposure_us);
  store_le32(row + base + 16U, frame.gain_q16);
  store_le64(row + base + 20U, frame.capture_mid_ns);
  std::uint32_t status = kRaw8CameraValid | kRaw8CameraSynchronized |
                         kRaw8CameraTimestampValid |
                         kRaw8CameraFrameCarrierVerified;
  if (frame.exposure_start_semantics_verified) {
    status |= kRaw8CameraExposureStartValid;
  }
  if (frame.capture_mid_valid) status |= kRaw8CameraCaptureMidValid;
  if (frame.exposure_duration_valid) {
    status |= kRaw8CameraExposureDurationValid;
  }
  if (carrier_normalized) status |= kRaw8CameraFrameCarrierNormalized;
  store_le32(row + base + 28U, status);
}

void encode_metadata(const std::array<Raw8UvcSourceFrameView, 4>& source,
                     const Raw8UvcEncodeOptions& options,
                     const std::array<bool, 4>& carrier_normalized,
                     std::uint8_t* row) noexcept {
  std::fill_n(row, kRaw8UvcRowBytes, 0);
  store_le16(row + 0U, kMetadataMagic0);
  store_le16(row + 2U, kMetadataMagic1);
  store_le16(row + 4U, kRaw8UvcProtocolVersion);
  store_le16(row + 6U, kHeaderWords);
  store_le16(row + 8U, options.hardware_version);
  store_le16(row + 10U, options.firmware_version);
  store_le16(row + 12U, kLayoutC1C2C4C3NativeLinear);
  store_le16(row + 14U, 0);
  store_le16(row + 16U, static_cast<std::uint16_t>(options.time_domain));
  store_le16(row + 18U, kRaw8CameraWidth);
  store_le16(row + 20U, kRaw8CameraHeight);
  store_le16(row + 22U, 4);
  store_le64(row + 24U, options.group_sequence);
  store_le64(row + 32U, options.image_time_ns);
  store_le64(row + 40U, options.device_send_time_ns);
  store_le64(row + 48U, options.boot_id);
  std::uint32_t status = kRaw8GroupComplete | kRaw8PerCameraTimestamps |
                         kRaw8LossyTenToEightConversion;
  if (options.hardware_synchronized) status |= kRaw8HardwareSynchronized;
  const bool exposure_verified = std::all_of(
      source.begin(), source.end(), [](const auto& frame) {
        return frame.exposure_start_semantics_verified;
      });
  if (exposure_verified) status |= kRaw8ExposureSemanticsVerified;
  store_le32(row + 56U, status);
  store_le16(row + 60U, kRaw8UvcMetadataValidWords);
  for (unsigned slot = 0; slot < kTransportOrder.size(); ++slot) {
    const unsigned camera = kTransportOrder[slot];
    store_camera_metadata(row, slot, source[camera],
                          carrier_normalized[camera]);
  }
  store_time_metadata(row, options);
  store_le32(row + kCrcByteOffset, 0);
  store_le32(row + kCrcByteOffset,
             crc32c_castagnoli(row, kRaw8UvcRowBytes));
}

bool encode_native_rows(
    const std::array<Raw8UvcSourceFrameView, 4>& source,
    std::uint32_t begin_sy, std::uint32_t end_sy,
    std::uint8_t* destination_frame, std::string& error) {
  // The wire lanes traverse the native sensor buffers in row-major order.
  // This keeps all board reads and writes sequential; the stronger host moves
  // each lane into the documented clockwise-rotated 1280x1088 coordinates.
  for (std::uint32_t sy = begin_sy; sy < end_sy; ++sy) {
    std::uint8_t* destination =
        destination_frame + static_cast<std::size_t>(sy) *
                                kRaw8NativeWidth * 4U;
    std::array<const std::uint8_t*, 4> rows{};
    for (unsigned slot = 0; slot < kTransportOrder.size(); ++slot) {
      const auto& frame = source[kTransportOrder[slot]];
      rows[slot] = frame.data + static_cast<std::size_t>(sy) * frame.stride;
    }
    for (std::uint32_t sx = 0; sx < kRaw8NativeWidth; ++sx) {
      for (unsigned slot = 0; slot < kTransportOrder.size(); ++slot) {
        const unsigned camera = kTransportOrder[slot];
        const auto& frame = source[camera];
        const std::uint16_t word = load_le16(rows[slot] + sx * 2U);
        const bool carrier = sx == 0 && sy == 0;
        if (!carrier && !canonical_word(word, frame.alignment)) {
          error = "camera" + std::to_string(camera) +
                  ": non-canonical RAW10 word at row=" +
                  std::to_string(sy) + " column=" + std::to_string(sx);
          return false;
        }
        destination[slot] = quantize_word(word, frame.alignment);
      }
      destination += 4U;
    }
  }
  error.clear();
  return true;
}

}  // namespace

class Raw8UvcEncoder::Impl {
 public:
  explicit Impl(Raw8UvcWorkerInitializer worker_initializer)
      : worker_initializer_(std::move(worker_initializer)) {
    try {
      for (unsigned worker_index = 0; worker_index < workers_.size();
           ++worker_index) {
        workers_[worker_index] =
            std::thread([this, worker_index] { worker(worker_index); });
      }
      {
        std::unique_lock<std::mutex> lock(state_mutex_);
        initialized_condition_.wait(
            lock, [this] { return initialized_workers_ == workers_.size(); });
        for (unsigned worker_index = 0; worker_index < workers_.size();
             ++worker_index) {
          if (!initialized_success_[worker_index]) {
            stopping_ = true;
            const std::string detail = errors_[worker_index].empty()
                                           ? "RAW8 UVC worker initialization failed"
                                           : errors_[worker_index];
            lock.unlock();
            changed_.notify_all();
            for (auto& worker : workers_) {
              if (worker.joinable()) worker.join();
            }
            throw std::runtime_error(detail);
          }
        }
      }
    } catch (...) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        stopping_ = true;
      }
      changed_.notify_all();
      for (auto& thread : workers_) {
        if (thread.joinable()) thread.join();
      }
      throw;
    }
  }

  ~Impl() {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      stopping_ = true;
    }
    changed_.notify_all();
    for (auto& thread : workers_) {
      if (thread.joinable()) thread.join();
    }
  }

  bool encode(const std::array<Raw8UvcSourceFrameView, 4>& source,
              const Raw8UvcEncodeOptions& options,
              std::vector<std::uint8_t>& output, std::string& error) {
    std::lock_guard<std::mutex> encode_lock(encode_mutex_);
    for (unsigned camera = 0; camera < source.size(); ++camera) {
      if (!validate_source(source[camera], camera, error)) return false;
    }
    const auto time_sync = normalized_time_metadata(options);
    if (options.boot_id == 0 || options.image_time_ns == 0 ||
        options.device_send_time_ns == 0 ||
        options.time_domain == Raw8UvcTimeDomain::unknown ||
        !valid_camera_time_metadata(options, time_sync)) {
      error = "RAW8 UVC metadata requires nonzero boot/time identity";
      return false;
    }

    std::vector<std::uint8_t> candidate(kRaw8UvcFrameBytes, 0);
    std::array<bool, 4> carrier_normalized{};
    for (unsigned camera = 0; camera < source.size(); ++camera) {
      const std::uint16_t word = load_le16(source[camera].data);
      carrier_normalized[camera] =
          !canonical_word(word, source[camera].alignment);
    }

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      source_ = &source;
      destination_ = candidate.data();
      success_.fill(false);
      for (auto& worker_error : errors_) worker_error.clear();
      completed_ = 0;
      ++generation_;
    }
    changed_.notify_all();
    {
      std::unique_lock<std::mutex> lock(state_mutex_);
      completed_condition_.wait(lock,
                                [this] { return completed_ == 4; });
    }
    for (unsigned camera = 0; camera < success_.size(); ++camera) {
      if (!success_[camera]) {
        error = errors_[camera].empty()
                    ? "RAW8 UVC camera worker failed"
                    : errors_[camera];
        return false;
      }
    }
    encode_metadata(source, options, carrier_normalized,
                    candidate.data() + kRaw8UvcImageBytes);
    output = std::move(candidate);
    error.clear();
    return true;
  }

 private:
  void worker(unsigned worker_index) noexcept {
    std::string initialization_error;
    bool initialized = true;
    try {
      if (worker_initializer_) {
        initialized =
            worker_initializer_(worker_index, initialization_error);
      }
    } catch (const std::exception& exception) {
      initialized = false;
      initialization_error = exception.what();
    } catch (...) {
      initialized = false;
      initialization_error = "RAW8 UVC worker initializer threw";
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      initialized_success_[worker_index] = initialized;
      if (!initialized) errors_[worker_index] = initialization_error;
      ++initialized_workers_;
    }
    initialized_condition_.notify_one();
    if (!initialized) return;

    std::uint64_t observed_generation = 0;
    for (;;) {
      const std::array<Raw8UvcSourceFrameView, 4>* source = nullptr;
      std::uint8_t* destination = nullptr;
      std::uint64_t generation = 0;
      {
        std::unique_lock<std::mutex> lock(state_mutex_);
        changed_.wait(lock, [this, observed_generation] {
          return stopping_ || generation_ != observed_generation;
        });
        if (stopping_) return;
        source = source_;
        destination = destination_;
        generation = generation_;
      }
      std::string worker_error;
      const std::uint32_t begin_y =
          kRaw8NativeHeight * worker_index / workers_.size();
      const std::uint32_t end_y =
          kRaw8NativeHeight * (worker_index + 1U) / workers_.size();
      const bool success =
          source && destination &&
          encode_native_rows(*source, begin_y, end_y, destination,
                             worker_error);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        // encode() is serialized and waits for all workers, so this also
        // guards against a future accidental stale completion.
        if (generation == generation_) {
          success_[worker_index] = success;
          errors_[worker_index] = std::move(worker_error);
          ++completed_;
          observed_generation = generation;
        }
      }
      completed_condition_.notify_one();
    }
  }

  std::array<std::thread, 4> workers_;
  Raw8UvcWorkerInitializer worker_initializer_;
  std::mutex encode_mutex_;
  std::mutex state_mutex_;
  std::condition_variable changed_;
  std::condition_variable completed_condition_;
  std::condition_variable initialized_condition_;
  const std::array<Raw8UvcSourceFrameView, 4>* source_ = nullptr;
  std::uint8_t* destination_ = nullptr;
  std::array<bool, 4> success_{};
  std::array<bool, 4> initialized_success_{};
  std::array<std::string, 4> errors_;
  std::size_t initialized_workers_ = 0;
  std::uint64_t generation_ = 0;
  unsigned completed_ = 0;
  bool stopping_ = false;
};

Raw8UvcEncoder::Raw8UvcEncoder(
    Raw8UvcWorkerInitializer worker_initializer)
    : impl_(std::make_unique<Impl>(std::move(worker_initializer))) {}

Raw8UvcEncoder::~Raw8UvcEncoder() = default;

bool Raw8UvcEncoder::encode(
    const std::array<Raw8UvcSourceFrameView, 4>& source,
    const Raw8UvcEncodeOptions& options, std::vector<std::uint8_t>& output,
    std::string& error) {
  return impl_->encode(source, options, output, error);
}

std::uint32_t crc32c_castagnoli(const std::uint8_t* data,
                                std::size_t size) noexcept {
  if (!data && size != 0) return 0;
  std::uint32_t crc = 0xffffffffU;
  for (std::size_t index = 0; index < size; ++index) {
    crc ^= data[index];
    for (unsigned bit = 0; bit < 8; ++bit) {
      const std::uint32_t mask = 0U - (crc & 1U);
      crc = (crc >> 1U) ^ (0x82f63b78U & mask);
    }
  }
  return crc ^ 0xffffffffU;
}

Raw8UvcColorFilter rotate_raw8_color_filter_90_cw(
    Raw8UvcColorFilter input, std::uint32_t source_width,
    std::uint32_t source_height) noexcept {
  if (input == Raw8UvcColorFilter::mono ||
      input == Raw8UvcColorFilter::unknown) {
    return input;
  }
  const auto source = mosaic(input);
  std::array<MosaicColor, 4> destination{};
  for (std::uint32_t dy = 0; dy < 2; ++dy) {
    for (std::uint32_t dx = 0; dx < 2; ++dx) {
      const std::uint32_t sx = dy;
      const std::uint32_t sy = source_height - 1U - dx;
      destination[dy * 2U + dx] =
          source[(sy & 1U) * 2U + (sx & 1U)];
    }
  }
  (void)source_width;
  return filter_from_mosaic(destination);
}

bool encode_raw8_uvc_frame(
    const std::array<Raw8UvcSourceFrameView, 4>& source,
    const Raw8UvcEncodeOptions& options, std::vector<std::uint8_t>& output,
    std::string& error) {
  for (unsigned camera = 0; camera < source.size(); ++camera) {
    if (!validate_source(source[camera], camera, error)) return false;
  }
  const auto time_sync = normalized_time_metadata(options);
  if (options.boot_id == 0 || options.image_time_ns == 0 ||
      options.device_send_time_ns == 0 ||
      options.time_domain == Raw8UvcTimeDomain::unknown ||
      !valid_camera_time_metadata(options, time_sync)) {
    error = "RAW8 UVC metadata requires nonzero boot/time identity";
    return false;
  }

  std::vector<std::uint8_t> candidate(kRaw8UvcFrameBytes, 0);
  std::array<bool, 4> carrier_normalized{};
  for (unsigned camera = 0; camera < source.size(); ++camera) {
    const std::uint16_t word = load_le16(source[camera].data);
    carrier_normalized[camera] =
        !canonical_word(word, source[camera].alignment);
  }

  if (!encode_native_rows(source, 0, kRaw8NativeHeight, candidate.data(),
                          error)) {
    return false;
  }

  encode_metadata(source, options, carrier_normalized,
                  candidate.data() + kRaw8UvcImageBytes);
  output = std::move(candidate);
  error.clear();
  return true;
}

bool decode_raw8_uvc_metadata(const std::uint8_t* row, std::size_t size,
                              Raw8UvcMetadata& output,
                              std::string& error) noexcept {
  output = Raw8UvcMetadata{};
  if (!row || size != kRaw8UvcRowBytes) {
    error = "RAW8 UVC metadata row must be exactly 5120 bytes";
    return false;
  }
  if (load_le16(row) != kMetadataMagic0 ||
      load_le16(row + 2U) != kMetadataMagic1) {
    error = "RAW8 UVC metadata magic mismatch";
    return false;
  }
  const auto version = load_le16(row + 4U);
  const auto metadata_words = load_le16(row + 60U);
  if ((version != kRaw8UvcProtocolVersionV2 &&
       version != kRaw8UvcProtocolVersionV3) ||
      load_le16(row + 6U) != kHeaderWords ||
      (load_le16(row + 12U) != kLayoutC1C2C4C3Rotated &&
       load_le16(row + 12U) != kLayoutC1C2C4C3NativeLinear) ||
      load_le16(row + 18U) != kRaw8CameraWidth ||
      load_le16(row + 20U) != kRaw8CameraHeight ||
      load_le16(row + 22U) != 4 ||
      (version == kRaw8UvcProtocolVersionV2 &&
       metadata_words != kRaw8UvcMetadataV2ValidWords) ||
      (version == kRaw8UvcProtocolVersionV3 &&
       metadata_words != kRaw8UvcMetadataV3ValidWords)) {
    error = "unsupported RAW8 UVC metadata profile";
    return false;
  }
  const std::uint32_t stored_crc = load_le32(row + kCrcByteOffset);
  std::array<std::uint8_t, kRaw8UvcRowBytes> copy{};
  std::copy_n(row, copy.size(), copy.begin());
  store_le32(copy.data() + kCrcByteOffset, 0);
  if (crc32c_castagnoli(copy.data(), copy.size()) != stored_crc) {
    error = "RAW8 UVC metadata CRC32C mismatch";
    return false;
  }

  Raw8UvcMetadata candidate;
  candidate.version = load_le16(row + 4U);
  candidate.header_words = load_le16(row + 6U);
  candidate.hardware_version = load_le16(row + 8U);
  candidate.firmware_version = load_le16(row + 10U);
  candidate.layout = load_le16(row + 12U);
  candidate.flags = load_le16(row + 14U);
  candidate.time_domain =
      static_cast<Raw8UvcTimeDomain>(load_le16(row + 16U));
  candidate.width = load_le16(row + 18U);
  candidate.height = load_le16(row + 20U);
  candidate.cameras = load_le16(row + 22U);
  candidate.group_sequence = load_le64(row + 24U);
  candidate.image_time_ns = load_le64(row + 32U);
  candidate.device_send_time_ns = load_le64(row + 40U);
  candidate.boot_id = load_le64(row + 48U);
  candidate.status = load_le32(row + 56U);
  candidate.metadata_words = load_le16(row + 60U);
  for (unsigned slot = 0; slot < candidate.camera.size(); ++slot) {
    const std::size_t base = (32U + slot * 16U) * 2U;
    auto& camera = candidate.camera[slot];
    camera.camera_id = load_le16(row + base + 0U);
    camera.pixel_format = load_le16(row + base + 2U);
    camera.exposure_start_ns = load_le64(row + base + 4U);
    camera.exposure_us = load_le32(row + base + 12U);
    camera.gain_q16 = load_le32(row + base + 16U);
    camera.capture_mid_ns = load_le64(row + base + 20U);
    camera.status = load_le32(row + base + 28U);
    if (camera.camera_id != kTransportOrder[slot]) {
      error = "RAW8 UVC metadata camera order mismatch";
      return false;
    }
  }
  const bool has_time_extension =
      load_le32(row + kTimeExtensionOffset) == kTimeExtensionMagic;
  if (candidate.version == kRaw8UvcProtocolVersionV3 || has_time_extension) {
    if (!load_time_metadata(row, candidate, error)) return false;
  } else {
    candidate.time_sync.version = 0;
    candidate.time_sync.state = TimeSyncState::unsynced;
    candidate.time_sync.clock_domain = TimestampClockDomain::unknown;
    candidate.time_sync.raw_timestamp_ns = candidate.image_time_ns;
  }
  candidate.metadata_crc32c = stored_crc;
  output = candidate;
  error.clear();
  return true;
}

bool deinterleave_raw8_uvc_frame(
    const std::uint8_t* frame, std::size_t size,
    std::array<std::vector<std::uint8_t>, 4>& planes,
    std::string& error) {
  if (!frame || size != kRaw8UvcFrameBytes) {
    error = "RAW8 UVC frame must be exactly 5575680 bytes";
    return false;
  }
  std::array<std::vector<std::uint8_t>, 4> candidate;
  for (auto& plane : candidate) {
    plane.resize(static_cast<std::size_t>(kRaw8CameraWidth) *
                 kRaw8CameraHeight);
  }
  const std::size_t pixels =
      static_cast<std::size_t>(kRaw8CameraWidth) * kRaw8CameraHeight;
  const std::uint16_t layout =
      load_le16(frame + kRaw8UvcImageBytes + 12U);
  if (layout == kLayoutC1C2C4C3Rotated) {
    for (std::size_t pixel = 0; pixel < pixels; ++pixel) {
      const std::uint8_t* source = frame + pixel * 4U;
      candidate[0][pixel] = source[0];
      candidate[1][pixel] = source[1];
      candidate[3][pixel] = source[2];
      candidate[2][pixel] = source[3];
    }
  } else if (layout == kLayoutC1C2C4C3NativeLinear) {
    for (std::uint32_t sy = 0; sy < kRaw8NativeHeight; ++sy) {
      for (std::uint32_t sx = 0; sx < kRaw8NativeWidth; ++sx) {
        const std::size_t native_pixel =
            static_cast<std::size_t>(sy) * kRaw8NativeWidth + sx;
        const std::size_t rotated_pixel =
            static_cast<std::size_t>(sx) * kRaw8CameraWidth +
            (kRaw8NativeHeight - 1U - sy);
        const std::uint8_t* source = frame + native_pixel * 4U;
        candidate[0][rotated_pixel] = source[0];
        candidate[1][rotated_pixel] = source[1];
        candidate[3][rotated_pixel] = source[2];
        candidate[2][rotated_pixel] = source[3];
      }
    }
  } else {
    error = "unsupported RAW8 UVC lane layout";
    return false;
  }
  planes = std::move(candidate);
  error.clear();
  return true;
}

std::array<std::uint8_t, kRaw8UvcSocketHeaderBytes>
encode_raw8_uvc_socket_header(std::uint64_t group_sequence,
                              std::uint64_t boot_id) noexcept {
  std::array<std::uint8_t, kRaw8UvcSocketHeaderBytes> header{};
  std::copy_n("R8UV", 4, header.begin());
  store_le16(header.data() + 4U, kSocketVersion);
  store_le16(header.data() + 6U,
             static_cast<std::uint16_t>(kRaw8UvcSocketHeaderBytes));
  store_le32(header.data() + 8U,
             static_cast<std::uint32_t>(kRaw8UvcFrameBytes));
  store_le64(header.data() + 16U, group_sequence);
  store_le64(header.data() + 24U, boot_id);
  store_le32(header.data() + kSocketHeaderCrcOffset, 0);
  store_le32(header.data() + kSocketHeaderCrcOffset,
             crc32c_castagnoli(header.data(), header.size()));
  return header;
}

bool decode_raw8_uvc_socket_header(const std::uint8_t* data,
                                   std::size_t size,
                                   Raw8UvcSocketHeader& output,
                                   std::string& error) noexcept {
  output = Raw8UvcSocketHeader{};
  if (!data || size != kRaw8UvcSocketHeaderBytes) {
    error = "RAW8 UVC socket header must be exactly 32 bytes";
    return false;
  }
  if (!std::equal(data, data + 4U,
                  reinterpret_cast<const std::uint8_t*>("R8UV"))) {
    error = "RAW8 UVC socket header magic mismatch";
    return false;
  }
  const std::uint16_t version = load_le16(data + 4U);
  const std::uint16_t header_bytes = load_le16(data + 6U);
  const std::uint32_t payload_bytes = load_le32(data + 8U);
  if (version != kSocketVersion ||
      header_bytes != kRaw8UvcSocketHeaderBytes ||
      payload_bytes != kRaw8UvcFrameBytes) {
    error = "unsupported RAW8 UVC socket framing";
    return false;
  }
  const std::uint32_t stored_crc = load_le32(data + kSocketHeaderCrcOffset);
  std::array<std::uint8_t, kRaw8UvcSocketHeaderBytes> copy{};
  std::copy_n(data, copy.size(), copy.begin());
  store_le32(copy.data() + kSocketHeaderCrcOffset, 0);
  if (crc32c_castagnoli(copy.data(), copy.size()) != stored_crc) {
    error = "RAW8 UVC socket header CRC32C mismatch";
    return false;
  }
  output.version = version;
  output.header_bytes = header_bytes;
  output.payload_bytes = payload_bytes;
  output.group_sequence = load_le64(data + 16U);
  output.boot_id = load_le64(data + 24U);
  error.clear();
  return true;
}

}  // namespace orbvi::usb
