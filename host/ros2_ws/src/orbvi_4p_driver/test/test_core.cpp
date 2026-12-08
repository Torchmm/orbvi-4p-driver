#include "orbvi_4p_driver/core.hpp"

#include "orbvi_usb/raw10.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using orbvi::usb::ColorFilter;
using orbvi::usb::ImageDescriptor;
using orbvi::usb::PixelFormat;
using orbvi::usb::ros2::ConnectionTransitionTracker;
using orbvi::usb::ros2::ImagePreparationPool;
using orbvi::usb::ros2::ImagePreparationRequest;
using orbvi::usb::ros2::ImagePreparationResult;
using orbvi::usb::ros2::MonotonicTimeMapper;
using orbvi::usb::ros2::PreparedImage;
using orbvi::usb::ros2::Rotation;
using orbvi::usb::ros2::TimeMapperConfig;
using orbvi::usb::ros2::SelectedTimeSource;
using orbvi::usb::ros2::TimestampSelectionConfig;
using orbvi::usb::ros2::TimestampSelector;

TEST(CoreConnectionTransitionTracker, IgnoresInitialAndDuplicateFailures) {
  ConnectionTransitionTracker tracker;
  EXPECT_FALSE(tracker.connected());
  EXPECT_FALSE(tracker.update(false));
  EXPECT_FALSE(tracker.update(false));
  EXPECT_FALSE(tracker.connected());

  EXPECT_TRUE(tracker.update(true));
  EXPECT_TRUE(tracker.connected());
  EXPECT_FALSE(tracker.update(true));

  EXPECT_TRUE(tracker.update(false));
  EXPECT_FALSE(tracker.connected());
  EXPECT_FALSE(tracker.update(false));
  EXPECT_TRUE(tracker.update(true));
}

void store_word(std::vector<std::uint8_t>& bytes, std::size_t offset,
                std::uint16_t value) {
  bytes.at(offset) = static_cast<std::uint8_t>(value);
  bytes.at(offset + 1U) = static_cast<std::uint8_t>(value >> 8U);
}

std::uint16_t load_word(const std::vector<std::uint8_t>& bytes,
                        std::size_t offset) {
  return static_cast<std::uint16_t>(bytes.at(offset)) |
         static_cast<std::uint16_t>(bytes.at(offset + 1U) << 8U);
}

TEST(CoreRotation, RejectsUnknownAngles) {
  Rotation rotation = Rotation::deg0;
  std::string error;
  EXPECT_TRUE(orbvi::usb::ros2::parse_rotation(270, rotation, error));
  EXPECT_EQ(rotation, Rotation::deg270_cw);
  EXPECT_FALSE(orbvi::usb::ros2::parse_rotation(-90, rotation, error));
  EXPECT_FALSE(error.empty());
}

TEST(CoreImage, RotatesPaddedRaw10WithoutChangingSamples) {
  ImageDescriptor descriptor;
  descriptor.width = 2;
  descriptor.height = 4;
  descriptor.stride = 6;
  descriptor.data_size = descriptor.stride * descriptor.height;
  descriptor.pixel_format = PixelFormat::raw10_le16;
  descriptor.color_filter = ColorFilter::rggb;
  std::vector<std::uint8_t> pixels(descriptor.data_size, 0xee);
  for (std::uint32_t y = 0; y < descriptor.height; ++y) {
    for (std::uint32_t x = 0; x < descriptor.width; ++x) {
      store_word(pixels, y * descriptor.stride + x * 2U,
                 static_cast<std::uint16_t>(y * 10U + x));
    }
  }

  PreparedImage output;
  std::string error;
  ASSERT_TRUE(orbvi::usb::ros2::prepare_image(
      descriptor, pixels.data(), pixels.size(), Rotation::deg90_cw, output,
      error)) << error;
  EXPECT_EQ(output.width, 4U);
  EXPECT_EQ(output.height, 2U);
  EXPECT_EQ(output.step, 8U);
  EXPECT_EQ(output.ros_encoding, "bayer_grbg16");
  EXPECT_EQ(output.color_filter, ColorFilter::grbg);
  const std::array<std::uint16_t, 8> expected{{30, 20, 10, 0,
                                               31, 21, 11, 1}};
  ASSERT_EQ(output.data.size(), expected.size() * 2U);
  for (std::size_t index = 0; index < expected.size(); ++index) {
    EXPECT_EQ(load_word(output.data, index * 2U), expected[index]);
  }
}

TEST(CoreImage, NativeCopyPreservesDeclaredStrideAndAlignment) {
  ImageDescriptor descriptor;
  descriptor.width = 2;
  descriptor.height = 2;
  descriptor.stride = 6;
  descriptor.data_size = 12;
  descriptor.pixel_format = PixelFormat::raw10_le16_msb;
  descriptor.color_filter = ColorFilter::bggr;
  std::vector<std::uint8_t> pixels(descriptor.data_size, 0x5a);
  PreparedImage output;
  std::string error;
  ASSERT_TRUE(orbvi::usb::ros2::prepare_image(
      descriptor, pixels.data(), pixels.size(), Rotation::deg0, output, error))
      << error;
  EXPECT_EQ(output.step, descriptor.stride);
  EXPECT_EQ(output.data, pixels);
  EXPECT_EQ(output.ros_encoding, "bayer_bggr16");
  EXPECT_EQ(output.pixel_format, PixelFormat::raw10_le16_msb);
}

TEST(CoreImage, PackedRaw10IsLosslesslyUnpackedBeforeRotation) {
  const std::vector<std::uint16_t> samples{
      0, 1, 2, 3, 1023, 512, 255, 700};
  orbvi::usb::Raw10Image packed;
  std::string error;
  ASSERT_TRUE(orbvi::usb::encode_raw10_samples(
      samples, 4, 2, PixelFormat::raw10_mipi_packed, 7,
      ColorFilter::rggb, orbvi::usb::ImageOrientation::native, packed, error))
      << error;

  ImageDescriptor descriptor;
  descriptor.width = packed.width;
  descriptor.height = packed.height;
  descriptor.stride = packed.stride;
  descriptor.data_size = static_cast<std::uint32_t>(packed.data.size());
  descriptor.pixel_format = packed.pixel_format;
  descriptor.color_filter = packed.color_filter;
  PreparedImage output;
  ASSERT_TRUE(orbvi::usb::ros2::prepare_image(
      descriptor, packed.data.data(), packed.data.size(), Rotation::deg90_cw,
      output, error)) << error;
  EXPECT_EQ(output.width, 2U);
  EXPECT_EQ(output.height, 4U);
  EXPECT_EQ(output.step, 4U);
  EXPECT_EQ(output.pixel_format, PixelFormat::raw10_le16);
  EXPECT_EQ(output.ros_encoding, "bayer_grbg16");
  const std::array<std::uint16_t, 8> expected{
      1023, 0, 512, 1, 255, 2, 700, 3};
  ASSERT_EQ(output.data.size(), expected.size() * 2U);
  for (std::size_t index = 0; index < expected.size(); ++index) {
    EXPECT_EQ(load_word(output.data, index * 2U), expected[index]);
  }
}

TEST(CoreImage, FusedPackedRotationMatchesEverySampleAcrossTileBoundaries) {
  constexpr std::uint32_t width = 36;
  constexpr std::uint32_t height = 35;
  std::vector<std::uint16_t> samples(width * height);
  for (std::uint32_t y = 0; y < height; ++y) {
    for (std::uint32_t x = 0; x < width; ++x) {
      samples[static_cast<std::size_t>(y) * width + x] =
          static_cast<std::uint16_t>((y * 97U + x * 13U) & 0x03ffU);
    }
  }
  orbvi::usb::Raw10Image packed;
  std::string error;
  ASSERT_TRUE(orbvi::usb::encode_raw10_samples(
      samples, width, height, PixelFormat::raw10_mipi_packed,
      width / 4U * 5U + 7U, ColorFilter::rggb,
      orbvi::usb::ImageOrientation::native, packed, error))
      << error;
  ImageDescriptor descriptor;
  descriptor.width = width;
  descriptor.height = height;
  descriptor.stride = packed.stride;
  descriptor.data_size = static_cast<std::uint32_t>(packed.data.size());
  descriptor.pixel_format = packed.pixel_format;
  descriptor.color_filter = packed.color_filter;

  for (const auto rotation : {Rotation::deg0, Rotation::deg90_cw,
                              Rotation::deg180, Rotation::deg270_cw}) {
    PreparedImage output;
    ASSERT_TRUE(orbvi::usb::ros2::prepare_image(
        descriptor, packed.data.data(), packed.data.size(), rotation, output,
        error))
        << error;
    const bool transpose = rotation == Rotation::deg90_cw ||
                           rotation == Rotation::deg270_cw;
    EXPECT_EQ(output.width, transpose ? height : width);
    EXPECT_EQ(output.height, transpose ? width : height);
    EXPECT_EQ(output.step, output.width * 2U);
    ASSERT_EQ(output.data.size(), samples.size() * 2U);
    for (std::uint32_t sy = 0; sy < height; ++sy) {
      for (std::uint32_t sx = 0; sx < width; ++sx) {
        std::uint32_t dx = sx;
        std::uint32_t dy = sy;
        if (rotation == Rotation::deg90_cw) {
          dx = height - 1U - sy;
          dy = sx;
        } else if (rotation == Rotation::deg180) {
          dx = width - 1U - sx;
          dy = height - 1U - sy;
        } else if (rotation == Rotation::deg270_cw) {
          dx = sy;
          dy = width - 1U - sx;
        }
        EXPECT_EQ(load_word(output.data,
                            (static_cast<std::size_t>(dy) * output.width + dx) *
                                2U),
                  samples[static_cast<std::size_t>(sy) * width + sx]);
      }
    }
  }
}

TEST(CoreImagePreparationPool, RunsFourLosslessTransformsAndChecksDataCrc) {
  const std::vector<std::uint16_t> samples{
      0, 1, 2, 3, 1023, 512, 255, 700};
  orbvi::usb::Raw10Image packed;
  std::string error;
  ASSERT_TRUE(orbvi::usb::encode_raw10_samples(
      samples, 4, 2, PixelFormat::raw10_mipi_packed, 7,
      ColorFilter::rggb, orbvi::usb::ImageOrientation::native, packed, error))
      << error;
  ImageDescriptor descriptor;
  descriptor.width = packed.width;
  descriptor.height = packed.height;
  descriptor.stride = packed.stride;
  descriptor.data_size = static_cast<std::uint32_t>(packed.data.size());
  descriptor.pixel_format = packed.pixel_format;
  descriptor.color_filter = packed.color_filter;
  descriptor.data_crc32 = orbvi::usb::crc32_iso_hdlc(
      packed.data.data(), packed.data.size());

  std::array<ImagePreparationRequest, 4> requests;
  for (auto& request : requests) {
    request.present = true;
    request.descriptor = descriptor;
    request.pixels = packed.data.data();
    request.pixel_bytes = packed.data.size();
    request.rotation = Rotation::deg90_cw;
    request.verify_data_crc = true;
    request.expected_data_crc32 = descriptor.data_crc32;
  }
  ImagePreparationPool pool(4);
  std::array<ImagePreparationResult, 4> results;
  ASSERT_TRUE(pool.prepare(requests, results, error)) << error;
  for (const auto& result : results) {
    EXPECT_TRUE(result.present);
    EXPECT_TRUE(result.success) << result.error;
    EXPECT_FALSE(result.crc_mismatch);
    EXPECT_EQ(result.image.width, 2U);
    EXPECT_EQ(result.image.height, 4U);
    EXPECT_FALSE(result.image.data.empty());
  }

  requests[2].expected_data_crc32 ^= 1U;
  ASSERT_TRUE(pool.prepare(requests, results, error)) << error;
  EXPECT_TRUE(results[0].success);
  EXPECT_TRUE(results[1].success);
  EXPECT_TRUE(results[2].crc_mismatch);
  EXPECT_FALSE(results[2].success);
  EXPECT_TRUE(results[3].success);
}

TEST(CoreImagePreparationPool, RejectsInvalidWorkerCount) {
  EXPECT_THROW((void)ImagePreparationPool(0), std::invalid_argument);
  EXPECT_THROW((void)ImagePreparationPool(5), std::invalid_argument);
}

TEST(CoreTimeMapper, CalibratesLowerEnvelopeAndReportsResidual) {
  TimeMapperConfig config;
  config.calibration_samples = 3;
  config.maximum_ros_steady_jump_ns = 1000;
  config.maximum_delivery_residual_ns = 100;
  MonotonicTimeMapper mapper(config);
  mapper.reset(1000);

  EXPECT_TRUE(mapper.observe(1100, 6130, 1000006130));
  EXPECT_FALSE(mapper.to_ros_time(1100).has_value());
  EXPECT_TRUE(mapper.observe(1200, 6210, 1000006210));
  EXPECT_TRUE(mapper.observe(1300, 6320, 1000006320));
  ASSERT_TRUE(mapper.to_ros_time(1400).has_value());
  EXPECT_EQ(*mapper.to_ros_time(1400), 1000006410);

  EXPECT_TRUE(mapper.observe(1500, 6570, 1000006570));
  const auto status = mapper.status();
  EXPECT_TRUE(status.valid);
  EXPECT_TRUE(status.ready);
  EXPECT_EQ(status.board_to_host_steady_offset_ns, 5010);
  EXPECT_EQ(status.latest_delivery_residual_ns, 60);
  EXPECT_EQ(status.delivery_residual_limit_ns, 100);
  EXPECT_TRUE(status.residual_within_limit);
}

TEST(CoreTimeMapper, RejectsWrongDomainAndInvalidatesOnRosClockJump) {
  TimeMapperConfig config;
  config.calibration_samples = 1;
  config.maximum_ros_steady_jump_ns = 10;
  MonotonicTimeMapper mapper(config);
  mapper.reset(1000);
  EXPECT_FALSE(mapper.observe(999, 2000, 3000));
  EXPECT_TRUE(mapper.observe(1000, 2000, 3000));
  ASSERT_TRUE(mapper.to_ros_time(1001).has_value());
  EXPECT_FALSE(mapper.observe(1001, 2001, 4000));
  EXPECT_FALSE(mapper.status().valid);
  EXPECT_FALSE(mapper.to_ros_time(1002).has_value());
}

orbvi::usb::TimeSyncMetadata trusted_time(std::uint64_t synchronized_ns,
                                          std::uint32_t generation = 1) {
  orbvi::usb::TimeSyncMetadata metadata;
  metadata.state = orbvi::usb::TimeSyncState::utc_locked;
  metadata.clock_domain =
      orbvi::usb::TimestampClockDomain::board_monotonic_raw;
  metadata.source = orbvi::usb::TimeSource::gnss;
  metadata.flags = orbvi::usb::kTimeAbsoluteValid |
                   orbvi::usb::kTimeSensorMappingValid;
  metadata.raw_timestamp_ns = 100;
  metadata.synchronized_timestamp_ns = synchronized_ns;
  metadata.sync_generation = generation;
  metadata.sync_age_ms = 10;
  metadata.estimated_error_ns = 1000;
  metadata.session_id[0] = 1;
  return metadata;
}

TEST(CoreTimestampSelector, UsesOnlyFreshTrustedUtc) {
  TimestampSelectionConfig config;
  config.maximum_sync_age_ms = 100;
  config.maximum_estimated_error_ns = 2000;
  TimestampSelector selector(config);

  auto selected = selector.select(trusted_time(1000000), 900000, false);
  ASSERT_TRUE(selected.valid);
  EXPECT_EQ(selected.source, SelectedTimeSource::device_sync);
  EXPECT_EQ(selected.timestamp_ns, 1000000);

  selector.reset();
  auto simulated = trusted_time(1000000);
  simulated.state = orbvi::usb::TimeSyncState::pps_locked_simulated;
  simulated.source = orbvi::usb::TimeSource::mcu;
  simulated.flags &= ~orbvi::usb::kTimeAbsoluteValid;
  selected = selector.select(simulated, 900000, false);
  ASSERT_TRUE(selected.valid);
  EXPECT_EQ(selected.source, SelectedTimeSource::host_fallback);
  EXPECT_EQ(selected.timestamp_ns, 900000);

  selector.reset();
  auto stale = trusted_time(1000000);
  stale.sync_age_ms = 101;
  selected = selector.select(stale, 900000, false);
  EXPECT_TRUE(selected.valid);
  EXPECT_TRUE(selected.metadata_expired);
  EXPECT_EQ(selected.source, SelectedTimeSource::host_fallback);
}

TEST(CoreTimestampSelector, NeverMixesUnixDeviceTimeWithSimulationClock) {
  TimestampSelector selector;
  const auto selected =
      selector.select(trusted_time(1700000000000000000ULL), 5000000, true);
  ASSERT_TRUE(selected.valid);
  EXPECT_EQ(selected.source, SelectedTimeSource::host_fallback);
  EXPECT_EQ(selected.timestamp_ns, 5000000);
}

TEST(CoreTimestampSelector, ReportsTransitionsAndRejectsRegression) {
  TimestampSelector selector;
  auto first = selector.select(trusted_time(1000000, 1), 990000, false);
  ASSERT_TRUE(first.valid);
  auto fallback = trusted_time(1100000, 1);
  fallback.state = orbvi::usb::TimeSyncState::holdover;
  fallback.flags &= ~orbvi::usb::kTimeAbsoluteValid;
  fallback.synchronized_timestamp_ns = 0;
  fallback.flags &= ~orbvi::usb::kTimeSensorMappingValid;
  const auto second = selector.select(fallback, 1090000, false);
  ASSERT_TRUE(second.valid);
  EXPECT_TRUE(second.source_changed);
  EXPECT_EQ(second.source, SelectedTimeSource::host_fallback);

  const auto regressed = selector.select(fallback, 1080000, false);
  EXPECT_FALSE(regressed.valid);
  EXPECT_TRUE(regressed.timestamp_regressed);
}

}  // namespace
