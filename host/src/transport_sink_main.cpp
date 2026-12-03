#include "orbvi_usb/transport_benchmark.hpp"

#include <libusb.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using orbvi::usb::transport_benchmark::StreamVerifier;
using orbvi::usb::transport_benchmark::VerifierMetrics;
using orbvi::usb::transport_benchmark::VerifyMode;

volatile std::sig_atomic_t g_interrupted = 0;
void interrupt_handler(int) { g_interrupted = 1; }

struct Options {
  std::uint16_t vid = 0x3652;
  std::vector<std::uint16_t> pids{0x1056, 0x1055};
  unsigned transfers = 32;
  unsigned transfer_size = 256U * 1024U;
  unsigned duration_seconds = 10;
  unsigned wait_data_seconds = 15;
  unsigned idle_stop_ms = 500;
  unsigned stats_interval_ms = 1000;
  std::size_t block_size = 1024U * 1024U;
  std::uint64_t maximum_blocks = 0;
  VerifyMode verify_mode = VerifyMode::full;
  double minimum_active_seconds = 1.0;
  double minimum_mbps = 0.0;
};

unsigned long parse_unsigned(const char* text, unsigned long minimum,
                             unsigned long maximum, const char* name) {
  if (!text || !*text || *text == '-' || *text == '+') {
    throw std::runtime_error(std::string("invalid ") + name);
  }
  char* end = nullptr;
  errno = 0;
  const unsigned long value = std::strtoul(text, &end, 0);
  if (errno || !end || *end || value < minimum || value > maximum) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return value;
}

double parse_double(const char* text, double minimum, double maximum,
                    const char* name) {
  if (!text || !*text) throw std::runtime_error(std::string("invalid ") + name);
  char* end = nullptr;
  errno = 0;
  const double value = std::strtod(text, &end);
  if (errno || !end || *end || !std::isfinite(value) || value < minimum ||
      value > maximum) {
    throw std::runtime_error(std::string("invalid ") + name + ": " + text);
  }
  return value;
}

void usage(const char* program) {
  std::cout
      << "Measure receive-only ffs.x5-data Bulk IN with deterministic blocks.\n"
      << "Usage: " << program << " [options]\n"
      << "  --vid N                  USB VID (default 0x3652)\n"
      << "  --pid N                  one PID; default tries 0x1056 then 0x1055\n"
      << "  --duration SEC           maximum after first byte (default 10)\n"
      << "  --blocks N               exact complete blocks; 0 uses duration\n"
      << "  --wait-data SEC          fail if first byte is late (default 15)\n"
      << "  --idle-stop-ms MS        finish after source idle (default 500)\n"
      << "  --transfers N            async IN transfers, 2..64 (default 32)\n"
      << "  --transfer-size BYTES    16384..16777216 (default 262144)\n"
      << "  --block-size BYTES       must match source (default 1048576)\n"
      << "  --verify full|headers    payload memcmp+CRC or framing only\n"
      << "  --stats-ms MS            progress interval (default 1000)\n"
      << "  --minimum-active-seconds SEC  fail a too-short source run\n"
      << "  --minimum-mbps MBPS      fail below measured USB rate\n"
      << "  --help                   show this text\n\n"
      << "Safety: this program only claims the vendor ff/58/35 interface and\n"
      << "submits Bulk IN transfers. It never sends Bulk OUT/control writes,\n"
      << "detaches a kernel driver, changes an alternate setting, or modifies\n"
      << "the Gadget. Do not run it with orbvi_usb_receive or the ROS bridge.\n";
}

Options parse_options(int argc, char** argv) {
  Options result;
  bool explicit_pid = false;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--help" || argument == "-h") {
      usage(argv[0]);
      std::exit(0);
    }
    if (++index >= argc) throw std::runtime_error("missing value for " + argument);
    const char* value = argv[index];
    if (argument == "--vid") {
      result.vid = static_cast<std::uint16_t>(
          parse_unsigned(value, 1, 0xffff, "VID"));
    } else if (argument == "--pid") {
      if (!explicit_pid) {
        result.pids.clear();
        explicit_pid = true;
      }
      result.pids.push_back(static_cast<std::uint16_t>(
          parse_unsigned(value, 1, 0xffff, "PID")));
    } else if (argument == "--duration") {
      result.duration_seconds = static_cast<unsigned>(
          parse_unsigned(value, 1, 3600, "duration"));
    } else if (argument == "--wait-data") {
      result.wait_data_seconds = static_cast<unsigned>(
          parse_unsigned(value, 1, 300, "wait-data timeout"));
    } else if (argument == "--blocks") {
      result.maximum_blocks = static_cast<std::uint64_t>(
          parse_unsigned(value, 0, 1000000000UL, "block count"));
    } else if (argument == "--idle-stop-ms") {
      result.idle_stop_ms = static_cast<unsigned>(
          parse_unsigned(value, 100, 10000, "idle-stop interval"));
    } else if (argument == "--transfers") {
      result.transfers = static_cast<unsigned>(
          parse_unsigned(value, 2, 64, "transfer count"));
    } else if (argument == "--transfer-size") {
      result.transfer_size = static_cast<unsigned>(parse_unsigned(
          value, 16384, 16U * 1024U * 1024U, "transfer size"));
    } else if (argument == "--block-size") {
      result.block_size = static_cast<std::size_t>(parse_unsigned(
          value, orbvi::usb::transport_benchmark::kMinimumBlockSize,
          orbvi::usb::transport_benchmark::kMaximumBlockSize, "block size"));
    } else if (argument == "--verify") {
      const std::string mode = value;
      if (mode == "full") {
        result.verify_mode = VerifyMode::full;
      } else if (mode == "headers") {
        result.verify_mode = VerifyMode::headers;
      } else {
        throw std::runtime_error("invalid verify mode: " + mode);
      }
    } else if (argument == "--stats-ms") {
      result.stats_interval_ms = static_cast<unsigned>(
          parse_unsigned(value, 100, 60000, "statistics interval"));
    } else if (argument == "--minimum-active-seconds") {
      result.minimum_active_seconds =
          parse_double(value, 0.0, 3600.0, "minimum active seconds");
    } else if (argument == "--minimum-mbps") {
      result.minimum_mbps =
          parse_double(value, 0.0, 10000.0, "minimum MB/s");
    } else {
      throw std::runtime_error("unknown option: " + argument);
    }
  }
  const std::uint64_t transfer_memory =
      static_cast<std::uint64_t>(result.transfers) * result.transfer_size;
  if (transfer_memory > 256ULL * 1024ULL * 1024ULL) {
    throw std::runtime_error("requested libusb transfer memory exceeds 256 MiB");
  }
  if (result.minimum_active_seconds > result.duration_seconds) {
    throw std::runtime_error(
        "minimum active seconds cannot exceed duration");
  }
  return result;
}

struct InterfaceInfo {
  int number = -1;
  int alternate_setting = 0;
  std::uint8_t in_endpoint = 0;
};

struct DeviceListDeleter {
  void operator()(libusb_device** devices) const noexcept {
    if (devices) libusb_free_device_list(devices, 1);
  }
};

bool find_x5_interface(libusb_device* device, InterfaceInfo& output,
                       std::string& error) {
  libusb_config_descriptor* raw = nullptr;
  const int result = libusb_get_active_config_descriptor(device, &raw);
  if (result != LIBUSB_SUCCESS) {
    error = std::string("cannot read active USB configuration: ") +
            libusb_error_name(result);
    return false;
  }
  std::unique_ptr<libusb_config_descriptor, decltype(&libusb_free_config_descriptor)>
      config(raw, &libusb_free_config_descriptor);
  for (std::uint8_t index = 0; index < config->bNumInterfaces; ++index) {
    const libusb_interface& interface = config->interface[index];
    for (int alt_index = 0; alt_index < interface.num_altsetting; ++alt_index) {
      const libusb_interface_descriptor& alt = interface.altsetting[alt_index];
      if (alt.bInterfaceClass != 0xff || alt.bInterfaceSubClass != 0x58 ||
          alt.bInterfaceProtocol != 0x35) {
        continue;
      }
      unsigned bulk_in_count = 0;
      unsigned bulk_out_count = 0;
      InterfaceInfo found;
      found.number = alt.bInterfaceNumber;
      found.alternate_setting = alt.bAlternateSetting;
      for (std::uint8_t endpoint_index = 0;
           endpoint_index < alt.bNumEndpoints; ++endpoint_index) {
        const libusb_endpoint_descriptor& endpoint = alt.endpoint[endpoint_index];
        if ((endpoint.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) !=
            LIBUSB_TRANSFER_TYPE_BULK) {
          continue;
        }
        if ((endpoint.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) ==
            LIBUSB_ENDPOINT_IN) {
          found.in_endpoint = endpoint.bEndpointAddress;
          ++bulk_in_count;
        } else {
          ++bulk_out_count;
        }
      }
      if (bulk_in_count != 1 || bulk_out_count != 1) {
        error = "ff/58/35 must expose exactly one Bulk IN and one Bulk OUT";
        return false;
      }
      if (found.alternate_setting != 0) {
        error = "ff/58/35 is not alt zero; refusing to change it";
        return false;
      }
      output = found;
      return true;
    }
  }
  error = "vendor interface ff/58/35 not found";
  return false;
}

const char* speed_name(int speed) noexcept {
  switch (speed) {
    case LIBUSB_SPEED_LOW: return "Low-Speed";
    case LIBUSB_SPEED_FULL: return "Full-Speed";
    case LIBUSB_SPEED_HIGH: return "High-Speed 480M";
    case LIBUSB_SPEED_SUPER: return "SuperSpeed 5000M";
    case LIBUSB_SPEED_SUPER_PLUS: return "SuperSpeedPlus";
    default: return "unknown";
  }
}

class UsbSink {
 public:
  UsbSink(libusb_context* context, const Options& options)
      : context_(context), options_(options),
        verifier_(options.block_size, options.verify_mode) {}
  ~UsbSink() { close(); }

  UsbSink(const UsbSink&) = delete;
  UsbSink& operator=(const UsbSink&) = delete;

  bool open(std::string& error) {
    libusb_device** devices = nullptr;
    const ssize_t count = libusb_get_device_list(context_, &devices);
    if (count < 0) {
      error = std::string("cannot enumerate USB devices: ") +
              libusb_error_name(static_cast<int>(count));
      return false;
    }
    std::unique_ptr<libusb_device*, DeviceListDeleter> list(devices);
    libusb_device* selected = nullptr;
    std::uint16_t selected_pid = 0;
    bool matched_vid_pid = false;
    std::string interface_error;
    for (const auto pid : options_.pids) {
      for (ssize_t index = 0; index < count && !selected; ++index) {
        libusb_device_descriptor descriptor{};
        if (libusb_get_device_descriptor(devices[index], &descriptor) !=
                LIBUSB_SUCCESS ||
            descriptor.idVendor != options_.vid || descriptor.idProduct != pid) {
          continue;
        }
        matched_vid_pid = true;
        InterfaceInfo candidate;
        std::string candidate_error;
        if (find_x5_interface(devices[index], candidate, candidate_error)) {
          selected = devices[index];
          selected_pid = pid;
          interface_ = candidate;
        } else {
          interface_error = candidate_error;
        }
      }
      if (selected) break;
    }
    if (!selected) {
      error = matched_vid_pid
                  ? "ORBVI device has no usable ff/58/35 interface: " +
                        interface_error
                  : "ORBVI USB device not found";
      return false;
    }
    const int open_result = libusb_open(selected, &handle_);
    if (open_result != LIBUSB_SUCCESS) {
      error = std::string("cannot open ORBVI USB device: ") +
              libusb_error_name(open_result) +
              ". Check /dev/bus/usb permissions.";
      handle_ = nullptr;
      return false;
    }
    const int kernel_driver =
        libusb_kernel_driver_active(handle_, interface_.number);
    if (kernel_driver == 1) {
      error = "ff/58/35 has a kernel driver; refusing to detach it";
      close();
      return false;
    }
    if (kernel_driver < 0) {
      error = std::string("cannot prove ff/58/35 kernel-driver ownership: ") +
              libusb_error_name(kernel_driver);
      close();
      return false;
    }
    const int claim_result = libusb_claim_interface(handle_, interface_.number);
    if (claim_result != LIBUSB_SUCCESS) {
      error = std::string("cannot claim ff/58/35 interface: ") +
              libusb_error_name(claim_result);
      close();
      return false;
    }
    claimed_ = true;
    speed_ = libusb_get_device_speed(selected);
    std::cout << "USB: " << speed_name(speed_) << " VID:PID=" << std::hex
              << std::setfill('0') << std::setw(4) << options_.vid << ':'
              << std::setw(4) << selected_pid << std::dec << std::setfill(' ')
              << " bus=" << static_cast<unsigned>(libusb_get_bus_number(selected))
              << " address="
              << static_cast<unsigned>(libusb_get_device_address(selected))
              << " interface=" << interface_.number << " alt="
              << interface_.alternate_setting << " IN=0x" << std::hex
              << static_cast<unsigned>(interface_.in_endpoint) << std::dec
              << " (receive-only)\n";
    if (speed_ != LIBUSB_SPEED_SUPER && speed_ != LIBUSB_SPEED_SUPER_PLUS) {
      error = std::string("device is not SuperSpeed: ") + speed_name(speed_);
      close();
      return false;
    }
    return submit_transfers(error);
  }

  bool run(std::string& error) {
    const auto wait_deadline =
        Clock::now() + std::chrono::seconds(options_.wait_data_seconds);
    auto next_statistics =
        Clock::now() + std::chrono::milliseconds(options_.stats_interval_ms);
    std::uint64_t previous_bytes = 0;
    auto previous_time = Clock::now();
    while (!g_interrupted && !failed_ && !disconnected_) {
      const auto now = Clock::now();
      if (!first_data_time_ && now >= wait_deadline) {
        error = "timed out waiting for benchmark source data";
        failed_ = true;
        break;
      }
      if (options_.maximum_blocks != 0 &&
          verifier_.metrics().valid_blocks >= options_.maximum_blocks) {
        blocks_completed_ = true;
        break;
      }
      if (first_data_time_ &&
          now >= *first_data_time_ +
                     std::chrono::seconds(options_.duration_seconds)) {
        break;
      }
      if (last_data_time_ &&
          now >= *last_data_time_ +
                     std::chrono::milliseconds(options_.idle_stop_ms)) {
        idle_completed_ = true;
        break;
      }
      timeval timeout{0, 100000};
      const int result =
          libusb_handle_events_timeout_completed(context_, &timeout, nullptr);
      if (result != LIBUSB_SUCCESS && result != LIBUSB_ERROR_INTERRUPTED) {
        error = std::string("libusb event error: ") + libusb_error_name(result);
        ++usb_errors_;
        failed_ = true;
        break;
      }
      const auto after_events = Clock::now();
      if (after_events >= next_statistics) {
        const double seconds =
            std::chrono::duration<double>(after_events - previous_time).count();
        const double rate = seconds > 0.0
                                ? static_cast<double>(usb_bytes_ - previous_bytes) /
                                      seconds / 1000000.0
                                : 0.0;
        const VerifierMetrics metrics = verifier_.metrics();
        std::cout << std::fixed << std::setprecision(3)
                  << "usb_rate_mbps=" << rate << " usb_bytes=" << usb_bytes_
                  << " valid_blocks=" << metrics.valid_blocks
                  << " header_errors=" << metrics.header_errors
                  << " payload_errors=" << metrics.payload_errors
                  << " seq_gaps=" << metrics.sequence_gaps
                  << " usb_errors=" << usb_errors_ << '\n';
        previous_bytes = usb_bytes_;
        previous_time = after_events;
        next_statistics =
            after_events + std::chrono::milliseconds(options_.stats_interval_ms);
      }
    }
    measurement_end_time_ = Clock::now();
    if (g_interrupted) error = "interrupted";
    if (disconnected_) error = "USB device disconnected";
    return !g_interrupted && !failed_ && !disconnected_;
  }

  void close() {
    if (!handle_) return;
    stopping_ = true;
    const auto cancel_all = [this](bool report) {
      for (auto& slot : slots_) {
        if (!slot->submitted) continue;
        const int result = libusb_cancel_transfer(slot->transfer);
        if (result != LIBUSB_SUCCESS && result != LIBUSB_ERROR_NOT_FOUND &&
            report) {
          std::cerr << "cannot cancel Bulk IN transfer: "
                    << libusb_error_name(result) << '\n';
          ++usb_errors_;
        }
      }
    };
    cancel_all(true);
    const auto deadline = Clock::now() + std::chrono::seconds(5);
    auto next_retry = Clock::now() + std::chrono::milliseconds(500);
    while (active_transfers_ != 0 && Clock::now() < deadline) {
      timeval timeout{0, 100000};
      const int result =
          libusb_handle_events_timeout_completed(context_, &timeout, nullptr);
      if (result != LIBUSB_SUCCESS && result != LIBUSB_ERROR_INTERRUPTED) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      if (Clock::now() >= next_retry) {
        cancel_all(false);
        next_retry = Clock::now() + std::chrono::milliseconds(500);
      }
    }
    if (active_transfers_ != 0) {
      std::cerr << "fatal: libusb did not retire cancelled transfers\n"
                << std::flush;
      std::_Exit(3);
    }
    for (auto& slot : slots_) {
      if (slot->transfer) libusb_free_transfer(slot->transfer);
    }
    slots_.clear();
    if (claimed_) libusb_release_interface(handle_, interface_.number);
    libusb_close(handle_);
    handle_ = nullptr;
    claimed_ = false;
  }

  [[nodiscard]] std::uint64_t usb_bytes() const noexcept { return usb_bytes_; }
  [[nodiscard]] std::uint64_t usb_errors() const noexcept { return usb_errors_; }
  [[nodiscard]] VerifierMetrics verifier_metrics() const noexcept {
    return verifier_.metrics();
  }
  [[nodiscard]] double active_seconds() const noexcept {
    if (!first_data_time_ || !last_data_time_) return 0.0;
    return std::chrono::duration<double>(*last_data_time_ - *first_data_time_)
        .count();
  }
  [[nodiscard]] double wall_seconds() const noexcept {
    if (!first_data_time_) return 0.0;
    const auto end = measurement_end_time_.value_or(Clock::now());
    return std::chrono::duration<double>(end - *first_data_time_).count();
  }
  [[nodiscard]] bool idle_completed() const noexcept { return idle_completed_; }
  [[nodiscard]] bool blocks_completed() const noexcept {
    return blocks_completed_;
  }

 private:
  struct TransferSlot {
    UsbSink* owner = nullptr;
    libusb_transfer* transfer = nullptr;
    std::vector<unsigned char> buffer;
    bool submitted = false;
  };

  static void LIBUSB_CALL transfer_callback(libusb_transfer* transfer) {
    auto* slot = static_cast<TransferSlot*>(transfer->user_data);
    slot->owner->on_transfer(*slot);
  }

  bool submit_transfers(std::string& error) {
    try {
      slots_.reserve(options_.transfers);
      for (unsigned index = 0; index < options_.transfers; ++index) {
        auto slot = std::make_unique<TransferSlot>();
        slot->owner = this;
        slot->buffer.resize(options_.transfer_size);
        slot->transfer = libusb_alloc_transfer(0);
        if (!slot->transfer) throw std::bad_alloc();
        libusb_fill_bulk_transfer(slot->transfer, handle_, interface_.in_endpoint,
                                  slot->buffer.data(),
                                  static_cast<int>(slot->buffer.size()),
                                  &UsbSink::transfer_callback, slot.get(), 0);
        slots_.push_back(std::move(slot));
        auto& submitted = *slots_.back();
        const int result = libusb_submit_transfer(submitted.transfer);
        if (result != LIBUSB_SUCCESS) {
          error = std::string("cannot submit Bulk IN transfer: ") +
                  libusb_error_name(result);
          close();
          return false;
        }
        submitted.submitted = true;
        ++active_transfers_;
      }
    } catch (const std::exception& exception) {
      error = std::string("cannot allocate USB transfers: ") + exception.what();
      close();
      return false;
    }
    return true;
  }

  void on_transfer(TransferSlot& slot) {
    if (!slot.submitted) return;
    if (slot.transfer->status == LIBUSB_TRANSFER_COMPLETED &&
        slot.transfer->actual_length > 0) {
      const auto size = static_cast<std::size_t>(slot.transfer->actual_length);
      const auto now = Clock::now();
      if (!first_data_time_) first_data_time_ = now;
      last_data_time_ = now;
      usb_bytes_ += size;
      try {
        verifier_.feed(slot.buffer.data(), size);
      } catch (const std::exception& exception) {
        std::cerr << "benchmark verifier failed: " << exception.what() << '\n';
        ++usb_errors_;
        failed_ = true;
      }
    }
    switch (slot.transfer->status) {
      case LIBUSB_TRANSFER_COMPLETED:
        break;
      case LIBUSB_TRANSFER_CANCELLED:
        break;
      case LIBUSB_TRANSFER_NO_DEVICE:
        disconnected_ = true;
        break;
      default:
        ++usb_errors_;
        failed_ = true;
        break;
    }
    if (!stopping_ && !failed_ && !disconnected_ &&
        slot.transfer->status == LIBUSB_TRANSFER_COMPLETED) {
      const int result = libusb_submit_transfer(slot.transfer);
      if (result == LIBUSB_SUCCESS) return;
      ++usb_errors_;
      if (result == LIBUSB_ERROR_NO_DEVICE) disconnected_ = true;
      else failed_ = true;
    }
    slot.submitted = false;
    if (active_transfers_ != 0) --active_transfers_;
  }

  libusb_context* context_ = nullptr;
  const Options& options_;
  StreamVerifier verifier_;
  libusb_device_handle* handle_ = nullptr;
  InterfaceInfo interface_;
  std::vector<std::unique_ptr<TransferSlot>> slots_;
  std::optional<Clock::time_point> first_data_time_;
  std::optional<Clock::time_point> last_data_time_;
  std::optional<Clock::time_point> measurement_end_time_;
  std::size_t active_transfers_ = 0;
  std::uint64_t usb_bytes_ = 0;
  std::uint64_t usb_errors_ = 0;
  int speed_ = LIBUSB_SPEED_UNKNOWN;
  bool claimed_ = false;
  bool stopping_ = false;
  bool disconnected_ = false;
  bool failed_ = false;
  bool idle_completed_ = false;
  bool blocks_completed_ = false;
};

}  // namespace

int main(int argc, char** argv) {
  try {
    const Options options = parse_options(argc, argv);
    struct sigaction action {};
    action.sa_handler = interrupt_handler;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);

    libusb_context* raw_context = nullptr;
    const int init_result = libusb_init(&raw_context);
    if (init_result != LIBUSB_SUCCESS) {
      throw std::runtime_error(std::string("libusb_init failed: ") +
                               libusb_error_name(init_result));
    }
    std::unique_ptr<libusb_context, decltype(&libusb_exit)>
        context(raw_context, &libusb_exit);
    UsbSink sink(context.get(), options);
    std::string error;
    if (!sink.open(error)) throw std::runtime_error(error);
    std::cout << "transport_sink=ready block_bytes=" << options.block_size
              << " transfers=" << options.transfers
              << " transfer_bytes=" << options.transfer_size
              << " verify="
              << (options.verify_mode == VerifyMode::full ? "full" : "headers")
              << " wait_data_seconds=" << options.wait_data_seconds
              << " requested_blocks=" << options.maximum_blocks
              << " idle_stop_ms=" << options.idle_stop_ms
              << " minimum_active_seconds=" << options.minimum_active_seconds
              << '\n'
              << std::flush;
    const bool run_ok = sink.run(error);
    sink.close();

    const VerifierMetrics metrics = sink.verifier_metrics();
    const double active_seconds = sink.active_seconds();
    const double wall_seconds = sink.wall_seconds();
    const double rate = active_seconds > 0.0
                            ? static_cast<double>(sink.usb_bytes()) /
                                  active_seconds /
                                  1000000.0
                            : 0.0;
    const bool integrity_ok =
        metrics.valid_blocks != 0 && metrics.discarded_prefix_bytes == 0 &&
        metrics.header_errors == 0 && metrics.payload_errors == 0 &&
        metrics.sequence_gaps == 0 && metrics.sequence_reorders == 0 &&
        metrics.input_bytes == sink.usb_bytes() &&
        metrics.buffered_bytes == 0 &&
        metrics.valid_wire_bytes == metrics.input_bytes;
    const bool threshold_ok = rate >= options.minimum_mbps &&
                              active_seconds >= options.minimum_active_seconds;
    // Duration mode requires a clean observed idle. Exact-block mode stops as
    // soon as the requested complete block reaches the verifier; requiring an
    // exact count and zero tail also rejects a source with mismatched limits.
    const bool stop_ok =
        options.maximum_blocks == 0
            ? sink.idle_completed()
            : sink.blocks_completed() &&
                  metrics.valid_blocks == options.maximum_blocks;
    const bool pass = run_ok && stop_ok &&
                      sink.usb_errors() == 0 && integrity_ok && threshold_ok;
    const char* stop_reason = sink.blocks_completed()
                                  ? "blocks"
                                  : (sink.idle_completed() ? "idle" :
                                                             "duration_or_error");
    std::cout << std::fixed << std::setprecision(6)
              << "transport_sink_summary usb_bytes=" << sink.usb_bytes()
              << " valid_wire_bytes=" << metrics.valid_wire_bytes
              << " valid_payload_bytes=" << metrics.valid_payload_bytes
              << " valid_blocks=" << metrics.valid_blocks
              << " partial_tail_bytes=" << metrics.buffered_bytes
              << " discarded_prefix_bytes=" << metrics.discarded_prefix_bytes
              << " header_errors=" << metrics.header_errors
              << " payload_errors=" << metrics.payload_errors
              << " sequence_gaps=" << metrics.sequence_gaps
              << " sequence_reorders=" << metrics.sequence_reorders
              << " usb_errors=" << sink.usb_errors()
              << " active_seconds=" << active_seconds
              << " wall_seconds=" << wall_seconds
              << " idle_completed=" << (sink.idle_completed() ? 1 : 0)
              << " blocks_completed=" << (sink.blocks_completed() ? 1 : 0)
              << " requested_blocks=" << options.maximum_blocks
              << " stop_reason=" << stop_reason
              << " usb_mbps=" << rate
              << " minimum_active_seconds=" << options.minimum_active_seconds
              << " minimum_mbps=" << options.minimum_mbps
              << " result=" << (pass ? "PASS" : "FAIL") << '\n';
    if (!run_ok && !error.empty()) std::cerr << "transport run failed: " << error << '\n';
    return pass ? 0 : 1;
  } catch (const std::exception& exception) {
    std::cerr << "fatal: " << exception.what() << '\n';
    return 2;
  }
}
