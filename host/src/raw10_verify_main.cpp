#include "orbvi_usb/protocol.hpp"
#include "orbvi_usb/raw10.hpp"
#include "orbvi_usb/stream_parser.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

class ValidationError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

struct Options {
  enum class InputMode { none, raw, payload, stream };
  InputMode input_mode = InputMode::none;
  std::string input_path;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t stride = 0;
  orbvi::usb::PixelFormat format = orbvi::usb::PixelFormat::unknown;
  bool auto_le16 = false;
  bool have_width = false;
  bool have_height = false;
  bool have_stride = false;
  bool have_format = false;
  orbvi::usb::ColorFilter color_filter = orbvi::usb::ColorFilter::unknown;
  orbvi::usb::ImageOrientation orientation =
      orbvi::usb::ImageOrientation::native;
  bool have_color_filter = false;
  bool have_orientation = false;
  bool allow_nonzero_padding = false;
  bool expect_vin_frame_id_carrier = false;
  std::optional<std::uint32_t> expected_crc;
  std::string output_path;
  std::optional<orbvi::usb::PixelFormat> output_format;
  std::uint32_t output_stride = 0;
  std::optional<orbvi::usb::Raw10Rotation> rotation;
  std::optional<std::uint32_t> camera_id;
  std::uint64_t image_index = 0;
  bool have_image_index = false;
};

void usage(std::ostream& output, const char* program) {
  output
      << "Validate or losslessly transform a saved ORBVI RAW10 sample.\n"
      << "Usage:\n"
      << "  " << program << " --payload FILE [options]\n"
      << "  " << program << " --stream FILE [options]\n"
      << "  " << program
      << " --raw FILE --width N --height N --stride N --format FORMAT [options]\n\n"
      << "Input formats: le16-lsb, le16-msb, mipi-packed, auto-le16.\n"
      << "RAW8 is deliberately unsupported. --payload reads a 64-byte X5US\n"
      << "image descriptor followed by its exact pixel data.\n\n"
      << "Options:\n"
      << "  --cfa unknown|mono|rggb|grbg|gbrg|bggr\n"
      << "  --orientation native|cw90|rotate180|ccw90\n"
      << "  --expect-crc N             expected full pixel-buffer CRC32\n"
      << "  --camera N                 stream camera 0..3 (default: any)\n"
      << "  --image-index N            zero-based matching stream image\n"
      << "  --allow-nonzero-padding    report but do not reject dirty padding\n"
      << "  --expect-vin-frame-id-carrier\n"
      << "                             require pixel (0,0) == frame_id mod 1024\n"
      << "  --output FILE              write transformed raw pixel bytes\n"
      << "  --output-format FORMAT     le16-lsb, le16-msb, or mipi-packed\n"
      << "  --output-stride N          0/tight by default\n"
      << "  --rotate cw|ccw            rotate active pixels by 90 degrees\n"
      << "  --help\n";
}

std::uint32_t parse_u32(const std::string& text, const char* name) {
  if (text.empty() || text.front() == '-' || text.front() == '+') {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  char* end = nullptr;
  errno = 0;
  const unsigned long long value = std::strtoull(text.c_str(), &end, 0);
  if (errno != 0 || !end || *end != '\0' ||
      value > std::numeric_limits<std::uint32_t>::max()) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return static_cast<std::uint32_t>(value);
}

orbvi::usb::PixelFormat parse_format(const std::string& text,
                                     bool allow_auto, bool& auto_le16) {
  auto_le16 = false;
  if (text == "le16-lsb") return orbvi::usb::PixelFormat::raw10_le16;
  if (text == "le16-msb") return orbvi::usb::PixelFormat::raw10_le16_msb;
  if (text == "mipi-packed") {
    return orbvi::usb::PixelFormat::raw10_mipi_packed;
  }
  if (text == "auto-le16" && allow_auto) {
    auto_le16 = true;
    return orbvi::usb::PixelFormat::unknown;
  }
  if (text == "raw8") {
    throw std::runtime_error("RAW8 is lossy and is not accepted");
  }
  throw std::runtime_error("invalid RAW10 format: " + text);
}

orbvi::usb::ColorFilter parse_color_filter(const std::string& text) {
  if (text == "unknown") return orbvi::usb::ColorFilter::unknown;
  if (text == "mono") return orbvi::usb::ColorFilter::mono;
  if (text == "rggb") return orbvi::usb::ColorFilter::rggb;
  if (text == "grbg") return orbvi::usb::ColorFilter::grbg;
  if (text == "gbrg") return orbvi::usb::ColorFilter::gbrg;
  if (text == "bggr") return orbvi::usb::ColorFilter::bggr;
  throw std::runtime_error("invalid CFA: " + text);
}

orbvi::usb::ImageOrientation parse_orientation(const std::string& text) {
  if (text == "native") return orbvi::usb::ImageOrientation::native;
  if (text == "cw90") return orbvi::usb::ImageOrientation::rotate_90_cw;
  if (text == "rotate180") return orbvi::usb::ImageOrientation::rotate_180;
  if (text == "ccw90") return orbvi::usb::ImageOrientation::rotate_270_cw;
  throw std::runtime_error("invalid orientation: " + text);
}

Options parse_options(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help" || argument == "-h") {
      usage(std::cout, argv[0]);
      std::exit(0);
    }
    if (argument == "--allow-nonzero-padding") {
      options.allow_nonzero_padding = true;
      continue;
    }
    if (argument == "--expect-vin-frame-id-carrier") {
      options.expect_vin_frame_id_carrier = true;
      continue;
    }
    if (argument == "--payload" || argument == "--raw" ||
        argument == "--stream") {
      if (++index >= argc) throw std::runtime_error("missing input file");
      if (options.input_mode != Options::InputMode::none) {
        throw std::runtime_error(
            "choose exactly one of --payload, --raw and --stream");
      }
      options.input_mode =
          argument == "--payload"
              ? Options::InputMode::payload
              : (argument == "--stream" ? Options::InputMode::stream
                                         : Options::InputMode::raw);
      options.input_path = argv[index];
      continue;
    }
    if (++index >= argc) {
      throw std::runtime_error("missing value for " + argument);
    }
    const std::string value = argv[index];
    if (argument == "--width") {
      options.width = parse_u32(value, "width");
      options.have_width = true;
    } else if (argument == "--height") {
      options.height = parse_u32(value, "height");
      options.have_height = true;
    } else if (argument == "--stride") {
      options.stride = parse_u32(value, "stride");
      options.have_stride = true;
    } else if (argument == "--format") {
      options.format = parse_format(value, true, options.auto_le16);
      options.have_format = true;
    } else if (argument == "--cfa") {
      options.color_filter = parse_color_filter(value);
      options.have_color_filter = true;
    } else if (argument == "--orientation") {
      options.orientation = parse_orientation(value);
      options.have_orientation = true;
    } else if (argument == "--expect-crc") {
      options.expected_crc = parse_u32(value, "CRC");
    } else if (argument == "--camera") {
      const std::uint32_t camera = parse_u32(value, "camera");
      if (camera >= 4) throw std::runtime_error("camera must be 0..3");
      options.camera_id = camera;
    } else if (argument == "--image-index") {
      options.image_index = parse_u32(value, "image index");
      options.have_image_index = true;
    } else if (argument == "--output") {
      options.output_path = value;
    } else if (argument == "--output-format") {
      bool unused_auto = false;
      options.output_format = parse_format(value, false, unused_auto);
    } else if (argument == "--output-stride") {
      options.output_stride = parse_u32(value, "output stride");
    } else if (argument == "--rotate") {
      if (value == "cw") {
        options.rotation = orbvi::usb::Raw10Rotation::clockwise_90;
      } else if (value == "ccw") {
        options.rotation = orbvi::usb::Raw10Rotation::counterclockwise_90;
      } else {
        throw std::runtime_error("invalid rotation: " + value);
      }
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  if (options.input_mode == Options::InputMode::none) {
    throw std::runtime_error(
        "one of --payload, --raw or --stream is required");
  }
  if (options.input_mode == Options::InputMode::raw &&
      (!options.have_width || !options.have_height || !options.have_stride ||
       !options.have_format)) {
    throw std::runtime_error(
        "raw input requires --width, --height, --stride and --format");
  }
  if ((options.input_mode == Options::InputMode::payload ||
       options.input_mode == Options::InputMode::stream) &&
      (options.have_width || options.have_height || options.have_stride ||
       options.have_format || options.have_color_filter ||
       options.have_orientation)) {
    throw std::runtime_error(
        "payload/stream geometry, format, CFA and orientation come from the "
        "X5US descriptor");
  }
  if (options.input_mode != Options::InputMode::stream &&
      (options.camera_id.has_value() || options.have_image_index)) {
    throw std::runtime_error("--camera and --image-index require --stream");
  }
  if (options.input_mode == Options::InputMode::raw &&
      options.expect_vin_frame_id_carrier) {
    throw std::runtime_error(
        "--expect-vin-frame-id-carrier requires --payload or --stream");
  }
  if (options.output_path.empty() &&
      (options.output_format.has_value() || options.output_stride != 0 ||
       options.rotation.has_value())) {
    throw std::runtime_error(
        "--output-format, --output-stride and --rotate require --output");
  }
  return options;
}

struct StreamExtraction {
  orbvi::usb::ImageDescriptor descriptor;
  std::vector<std::uint8_t> pixels;
  std::uint64_t sessions = 0;
  std::uint64_t messages = 0;
  std::uint64_t images = 0;
  std::uint64_t imu_samples = 0;
  std::uint64_t vio_results = 0;
  std::uint64_t malformed = 0;
  std::uint64_t checksum_errors = 0;
  std::uint64_t discarded_bytes = 0;
  std::uint64_t inactive_records = 0;
  std::uint64_t sequence_errors = 0;
  std::uint64_t sequence_gaps = 0;
};

StreamExtraction extract_stream_image(const std::vector<std::uint8_t>& bytes,
                                      const Options& options) {
  StreamExtraction result;
  std::string semantic_error;
  std::uint64_t matching_images = 0;
  orbvi::usb::StreamParser parser(
      [&](orbvi::usb::Message&& message) {
        ++result.messages;
        if (message.header.type == orbvi::usb::MessageType::image) {
          ++result.images;
          orbvi::usb::ImageDescriptor descriptor;
          std::string error;
          if (!orbvi::usb::decode_image_descriptor(
                  message.payload.data(), message.payload.size(), descriptor,
                  error)) {
            if (semantic_error.empty()) semantic_error = error;
            return;
          }
          const std::uint8_t* pixels =
              message.payload.data() + orbvi::usb::image_descriptor_size(descriptor.payload_version);
          if (orbvi::usb::crc32_iso_hdlc(pixels, descriptor.data_size) !=
              descriptor.data_crc32) {
            if (semantic_error.empty()) {
              semantic_error = "stream image data CRC mismatch";
            }
            return;
          }
          const orbvi::usb::Raw10ImageView view{
              pixels, descriptor.data_size, descriptor.width,
              descriptor.height, descriptor.stride, descriptor.pixel_format,
              descriptor.color_filter, descriptor.orientation};
          orbvi::usb::Raw10ValidationOptions validation;
          validation.require_zero_padding = !options.allow_nonzero_padding;
          orbvi::usb::Raw10ValidationReport report;
          if (!orbvi::usb::validate_raw10_image(view, validation, report,
                                                error)) {
            if (semantic_error.empty()) semantic_error = error;
            return;
          }
          if (!options.camera_id.has_value() ||
              descriptor.camera_id == *options.camera_id) {
            if (matching_images == options.image_index) {
              result.descriptor = descriptor;
              result.pixels.assign(pixels, pixels + descriptor.data_size);
            }
            ++matching_images;
          }
          return;
        }
        if (message.header.type == orbvi::usb::MessageType::imu) {
          ++result.imu_samples;
          orbvi::usb::ImuSample sample;
          std::string error;
          if (!orbvi::usb::decode_imu_payload(message.payload.data(),
                                              message.payload.size(), sample,
                                              error) &&
              semantic_error.empty()) {
            semantic_error = error;
          }
          return;
        }
        if (message.header.type == orbvi::usb::MessageType::vio) {
          ++result.vio_results;
          if ((message.payload.size() != 72 ||
               orbvi::usb::load_le32(message.payload.data()) != 1) &&
              semantic_error.empty()) {
            semantic_error = "invalid stream VIO payload";
          }
          return;
        }
        if (semantic_error.empty()) {
          semantic_error = "unsupported data record in X5US stream";
        }
      },
      orbvi::usb::ProtocolMode::v2,
      [&](const orbvi::usb::SessionEvent&) { ++result.sessions; });
  constexpr std::size_t chunk_size = 64U * 1024U;
  for (std::size_t offset = 0; offset < bytes.size(); offset += chunk_size) {
    parser.feed(bytes.data() + offset,
                std::min(chunk_size, bytes.size() - offset));
  }
  result.malformed = parser.malformed_headers();
  result.checksum_errors = parser.checksum_errors();
  result.discarded_bytes = parser.discarded_bytes();
  result.inactive_records = parser.inactive_session_records();
  result.sequence_errors = parser.sequence_errors();
  result.sequence_gaps = parser.sequence_gaps();
  if (parser.buffered_bytes() != 0) {
    throw ValidationError("truncated X5US record at end of stream");
  }
  if (result.sessions == 0) {
    throw ValidationError("X5US stream contains no valid SESSION record");
  }
  if (result.malformed != 0 || result.checksum_errors != 0 ||
      result.discarded_bytes != 0 || result.inactive_records != 0 ||
      result.sequence_errors != 0 || result.sequence_gaps != 0) {
    throw ValidationError("X5US stream framing/session validation failed");
  }
  if (!semantic_error.empty()) throw ValidationError(semantic_error);
  if (result.pixels.empty()) {
    throw ValidationError("requested image was not found in X5US stream");
  }
  return result;
}

std::vector<std::uint8_t> read_file(const std::string& path,
                                    std::size_t maximum_size) {
  std::ifstream input(path, std::ios::binary | std::ios::ate);
  if (!input) throw std::runtime_error("cannot open input file: " + path);
  const std::streampos end = input.tellg();
  if (end <= 0 || static_cast<std::uint64_t>(end) > maximum_size) {
    throw std::runtime_error("input file is empty or too large: " + path);
  }
  std::vector<std::uint8_t> bytes(static_cast<std::size_t>(end));
  input.seekg(0);
  input.read(reinterpret_cast<char*>(bytes.data()),
             static_cast<std::streamsize>(bytes.size()));
  if (!input) throw std::runtime_error("cannot read input file: " + path);
  return bytes;
}

void write_file(const std::string& path,
                const std::vector<std::uint8_t>& bytes) {
  std::ofstream output(path, std::ios::binary | std::ios::trunc);
  if (!output) throw std::runtime_error("cannot open output file: " + path);
  output.write(reinterpret_cast<const char*>(bytes.data()),
               static_cast<std::streamsize>(bytes.size()));
  output.close();
  if (!output) throw std::runtime_error("cannot write output file: " + path);
}

const char* color_filter_name(orbvi::usb::ColorFilter filter) noexcept {
  switch (filter) {
    case orbvi::usb::ColorFilter::unknown: return "unknown";
    case orbvi::usb::ColorFilter::mono: return "mono";
    case orbvi::usb::ColorFilter::rggb: return "rggb";
    case orbvi::usb::ColorFilter::grbg: return "grbg";
    case orbvi::usb::ColorFilter::gbrg: return "gbrg";
    case orbvi::usb::ColorFilter::bggr: return "bggr";
  }
  return "invalid";
}

const char* orientation_name(
    orbvi::usb::ImageOrientation orientation) noexcept {
  switch (orientation) {
    case orbvi::usb::ImageOrientation::native: return "native";
    case orbvi::usb::ImageOrientation::rotate_90_cw: return "cw90";
    case orbvi::usb::ImageOrientation::rotate_180: return "rotate180";
    case orbvi::usb::ImageOrientation::rotate_270_cw: return "ccw90";
  }
  return "invalid";
}

void print_report(const orbvi::usb::Raw10ImageView& image,
                  const orbvi::usb::Raw10ValidationReport& report,
                  const char* prefix) {
  std::cout << prefix << "_width=" << image.width << '\n'
            << prefix << "_height=" << image.height << '\n'
            << prefix << "_stride=" << image.stride << '\n'
            << prefix << "_format=" << orbvi::usb::to_string(image.pixel_format)
            << '\n'
            << prefix << "_cfa=" << color_filter_name(image.color_filter) << '\n'
            << prefix << "_orientation=" << orientation_name(image.orientation)
            << '\n'
            << prefix << "_active_row_bytes=" << report.active_row_bytes << '\n'
            << prefix << "_padding_bytes=" << report.padding_bytes << '\n'
            << prefix << "_nonzero_padding_bytes="
            << report.nonzero_padding_bytes << '\n'
            << prefix << "_alignment="
            << orbvi::usb::to_string(report.detected_alignment) << '\n'
            << prefix << "_sample_min=" << report.minimum_sample << '\n'
            << prefix << "_sample_max=" << report.maximum_sample << '\n'
            << prefix << "_crc32=0x" << std::hex << std::setw(8)
            << std::setfill('0') << report.data_crc32 << std::dec
            << std::setfill(' ') << '\n';
}

std::uint16_t first_raw10_sample(const orbvi::usb::Raw10ImageView& image) {
  if (!image.data || image.size < 2) {
    throw ValidationError("RAW10 image has no pixel (0,0)");
  }
  if (image.pixel_format == orbvi::usb::PixelFormat::raw10_mipi_packed) {
    if (image.size < 5) {
      throw ValidationError("packed RAW10 image has no complete first group");
    }
    return static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(image.data[0]) << 2U) |
        (image.data[4] & 0x03U));
  }
  const std::uint16_t word =
      static_cast<std::uint16_t>(image.data[0]) |
      static_cast<std::uint16_t>(
          static_cast<std::uint16_t>(image.data[1]) << 8U);
  if (image.pixel_format == orbvi::usb::PixelFormat::raw10_le16) {
    return static_cast<std::uint16_t>(word & 0x03ffU);
  }
  if (image.pixel_format == orbvi::usb::PixelFormat::raw10_le16_msb) {
    return static_cast<std::uint16_t>(word >> 6U);
  }
  throw ValidationError("VIN frame-ID carrier requires a RAW10 input format");
}

int run(const Options& options) {
  const std::size_t maximum_file_size =
      options.input_mode == Options::InputMode::stream
          ? 512U * 1024U * 1024U
          : static_cast<std::size_t>(orbvi::usb::kMaxImageDataSize) +
                orbvi::usb::kImageDescriptorV2Size;
  std::vector<std::uint8_t> file =
      read_file(options.input_path, maximum_file_size);
  orbvi::usb::Raw10ImageView image;
  orbvi::usb::ImageDescriptor descriptor;
  if (options.input_mode == Options::InputMode::stream) {
    StreamExtraction stream = extract_stream_image(file, options);
    std::cout << "stream_sessions=" << stream.sessions << '\n'
              << "stream_messages=" << stream.messages << '\n'
              << "stream_images=" << stream.images << '\n'
              << "stream_imu_samples=" << stream.imu_samples << '\n'
              << "stream_vio_results=" << stream.vio_results << '\n'
              << "stream_malformed=" << stream.malformed << '\n'
              << "stream_checksum_errors=" << stream.checksum_errors << '\n'
              << "stream_discarded_bytes=" << stream.discarded_bytes << '\n'
              << "stream_inactive_records=" << stream.inactive_records << '\n'
              << "stream_sequence_errors=" << stream.sequence_errors << '\n'
              << "stream_sequence_gaps=" << stream.sequence_gaps << '\n'
              << "selected_camera=" << stream.descriptor.camera_id << '\n'
              << "selected_frame_id=" << stream.descriptor.frame_id << '\n'
              << "selected_group_id=" << stream.descriptor.sync_group_id
              << '\n';
    descriptor = stream.descriptor;
    file = std::move(stream.pixels);
    image = orbvi::usb::Raw10ImageView{
        file.data(), file.size(), descriptor.width, descriptor.height,
        descriptor.stride, descriptor.pixel_format, descriptor.color_filter,
        descriptor.orientation};
  } else if (options.input_mode == Options::InputMode::payload) {
    std::string error;
    if (!orbvi::usb::decode_image_descriptor(file.data(), file.size(),
                                              descriptor, error)) {
      throw ValidationError("invalid X5US image payload: " + error);
    }
    const std::uint8_t* pixels =
        file.data() + orbvi::usb::image_descriptor_size(descriptor.payload_version);
    const std::uint32_t data_crc =
        orbvi::usb::crc32_iso_hdlc(pixels, descriptor.data_size);
    if (data_crc != descriptor.data_crc32) {
      throw ValidationError("X5US image data CRC mismatch");
    }
    image = orbvi::usb::Raw10ImageView{
        pixels, descriptor.data_size, descriptor.width, descriptor.height,
        descriptor.stride, descriptor.pixel_format, descriptor.color_filter,
        descriptor.orientation};
  } else {
    image = orbvi::usb::Raw10ImageView{
        file.data(), file.size(), options.width, options.height, options.stride,
        options.format, options.color_filter, options.orientation};
    if (options.auto_le16) {
      orbvi::usb::Raw10ValidationReport alignment_report;
      std::string error;
      if (!orbvi::usb::detect_raw10_le16_alignment(
              image.data, image.size, image.width, image.height, image.stride,
              !options.allow_nonzero_padding, alignment_report, error)) {
        throw ValidationError(error);
      }
      image.pixel_format =
          alignment_report.detected_alignment ==
                  orbvi::usb::Raw10Alignment::low_10_bits
              ? orbvi::usb::PixelFormat::raw10_le16
              : (alignment_report.detected_alignment ==
                         orbvi::usb::Raw10Alignment::high_10_bits
                     ? orbvi::usb::PixelFormat::raw10_le16_msb
                     : orbvi::usb::PixelFormat::unknown);
      if (image.pixel_format == orbvi::usb::PixelFormat::unknown) {
        print_report(image, alignment_report, "input");
        throw ValidationError(
            std::string("auto-le16 alignment is ") +
            orbvi::usb::to_string(alignment_report.detected_alignment));
      }
    }
  }

  orbvi::usb::Raw10ValidationOptions validation_options;
  validation_options.require_zero_padding = !options.allow_nonzero_padding;
  orbvi::usb::Raw10ValidationReport report;
  std::string error;
  const bool valid = orbvi::usb::validate_raw10_image(
      image, validation_options, report, error);
  print_report(image, report, "input");
  if (!valid) throw ValidationError(error);
  if (options.expect_vin_frame_id_carrier) {
    const std::uint16_t actual = first_raw10_sample(image);
    const std::uint16_t expected =
        static_cast<std::uint16_t>(descriptor.frame_id & 0x03ffU);
    const bool matches = actual == expected;
    std::cout << "vin_frame_id_carrier_expected=" << expected << '\n'
              << "vin_frame_id_carrier_actual=" << actual << '\n'
              << "vin_frame_id_carrier_match=" << (matches ? "true" : "false")
              << '\n';
    if (!matches) {
      throw ValidationError(
          "VIN frame-ID carrier does not match descriptor frame_id modulo 1024");
    }
  }
  if (options.expected_crc.has_value() &&
      *options.expected_crc != report.data_crc32) {
    throw ValidationError("input CRC does not match --expect-crc");
  }

  if (!options.output_path.empty()) {
    const orbvi::usb::PixelFormat target =
        options.output_format.value_or(image.pixel_format);
    orbvi::usb::Raw10Image output;
    const bool transformed = options.rotation.has_value()
                                 ? orbvi::usb::rotate_raw10_90(
                                       image, *options.rotation, target,
                                       options.output_stride, output, error)
                                 : orbvi::usb::convert_raw10(
                                       image, target, options.output_stride,
                                       output, error);
    if (!transformed) throw ValidationError(error);
    orbvi::usb::Raw10ValidationReport output_report;
    if (!orbvi::usb::validate_raw10_image(output.view(), {}, output_report,
                                          error)) {
      throw ValidationError("internal output validation failed: " + error);
    }
    write_file(options.output_path, output.data);
    print_report(output.view(), output_report, "output");
    std::cout << "output_file=" << options.output_path << '\n';
  }
  std::cout << "valid=true\n";
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return run(parse_options(argc, argv));
  } catch (const ValidationError& error) {
    std::cerr << "invalid: " << error.what() << '\n';
    return 1;
  } catch (const std::exception& error) {
    std::cerr << "orbvi_raw10_verify: " << error.what() << '\n';
    usage(std::cerr, argv[0]);
    return 2;
  }
}
