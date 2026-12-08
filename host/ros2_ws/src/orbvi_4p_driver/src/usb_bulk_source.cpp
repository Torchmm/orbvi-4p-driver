#include "orbvi_4p_driver/usb_bulk_source.hpp"

#include "orbvi_usb/control_protocol.hpp"
#include "orbvi_usb/libusb_control.hpp"

#include <libusb.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace orbvi::usb::ros2 {
namespace {

struct InterfaceInfo {
  int number = -1;
  int alternate_setting = 0;
  std::uint8_t in_endpoint = 0;
  std::uint8_t out_endpoint = 0;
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
  std::unique_ptr<libusb_config_descriptor,
                  decltype(&libusb_free_config_descriptor)>
      config(raw, &libusb_free_config_descriptor);
  for (std::uint8_t index = 0; index < config->bNumInterfaces; ++index) {
    const auto& interface = config->interface[index];
    for (int alt_index = 0; alt_index < interface.num_altsetting; ++alt_index) {
      const auto& alt = interface.altsetting[alt_index];
      if (alt.bInterfaceClass != 0xff || alt.bInterfaceSubClass != 0x58 ||
          alt.bInterfaceProtocol != 0x35) {
        continue;
      }
      InterfaceInfo found;
      found.number = alt.bInterfaceNumber;
      found.alternate_setting = alt.bAlternateSetting;
      unsigned bulk_in = 0;
      unsigned bulk_out = 0;
      for (std::uint8_t endpoint_index = 0;
           endpoint_index < alt.bNumEndpoints; ++endpoint_index) {
        const auto& endpoint = alt.endpoint[endpoint_index];
        if ((endpoint.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) !=
            LIBUSB_TRANSFER_TYPE_BULK) {
          continue;
        }
        if ((endpoint.bEndpointAddress & LIBUSB_ENDPOINT_DIR_MASK) ==
            LIBUSB_ENDPOINT_IN) {
          found.in_endpoint = endpoint.bEndpointAddress;
          ++bulk_in;
        } else {
          found.out_endpoint = endpoint.bEndpointAddress;
          ++bulk_out;
        }
      }
      if (bulk_in != 1 || bulk_out != 1) {
        error = "ff/58/35 must have exactly one Bulk IN and one Bulk OUT";
        return false;
      }
      if (found.alternate_setting != 0) {
        error = "ff/58/35 is not on alternate setting zero; refusing to change it";
        return false;
      }
      output = found;
      return true;
    }
  }
  error = "vendor interface ff/58/35 not found";
  return false;
}

unsigned speed_mbps(int speed) noexcept {
  switch (speed) {
    case LIBUSB_SPEED_LOW:
      return 2;
    case LIBUSB_SPEED_FULL:
      return 12;
    case LIBUSB_SPEED_HIGH:
      return 480;
    case LIBUSB_SPEED_SUPER:
      return 5000;
    case LIBUSB_SPEED_SUPER_PLUS:
      return 10000;
    default:
      return 0;
  }
}

const char* transfer_status_name(libusb_transfer_status status) noexcept {
  switch (status) {
    case LIBUSB_TRANSFER_COMPLETED:
      return "completed";
    case LIBUSB_TRANSFER_ERROR:
      return "error";
    case LIBUSB_TRANSFER_TIMED_OUT:
      return "timed-out";
    case LIBUSB_TRANSFER_CANCELLED:
      return "cancelled";
    case LIBUSB_TRANSFER_STALL:
      return "stalled";
    case LIBUSB_TRANSFER_NO_DEVICE:
      return "no-device";
    case LIBUSB_TRANSFER_OVERFLOW:
      return "overflow";
  }
  return "unknown";
}

bool is_superspeed(int speed) noexcept {
  return speed == LIBUSB_SPEED_SUPER || speed == LIBUSB_SPEED_SUPER_PLUS;
}

}  // namespace

class UsbBulkSource::Impl {
 public:
  Impl(UsbBulkSourceOptions options, BytesHandler bytes_handler,
       ConnectionHandler connection_handler)
      : options_(std::move(options)),
        bytes_handler_(std::move(bytes_handler)),
        connection_handler_(std::move(connection_handler)) {
    if (!bytes_handler_) throw std::invalid_argument("USB bytes handler is empty");
    if (options_.pids.empty() || options_.transfers < 2 ||
        options_.transfers > 64 || options_.transfer_size < 16384 ||
        options_.transfer_size > 16U * 1024U * 1024U ||
        options_.reconnect_ms == 0 || options_.control_timeout_ms == 0 ||
        (options_.manage_stream &&
         (options_.lease_timeout_ms < 2000 || options_.lease_timeout_ms > 30000 ||
          options_.keepalive_ms == 0 ||
          options_.keepalive_ms >= options_.lease_timeout_ms ||
          options_.camera_mask != 0x0f || options_.maximum_skew_ns == 0))) {
      throw std::invalid_argument("invalid USB source options");
    }
  }

  ~Impl() { stop(); }

  void start() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (worker_.joinable()) throw std::logic_error("USB source already started");
    stopping_.store(false);
    worker_ = std::thread(&Impl::run, this);
  }

  void stop() noexcept {
    stopping_.store(true);
    wake_.notify_all();
    std::thread worker;
    {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      if (!worker_.joinable()) return;
      worker = std::move(worker_);
    }
    worker.join();
  }

  UsbBulkSourceSnapshot snapshot() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return snapshot_;
  }

  void note_control_response(
      const orbvi::usb::ControlResponse& response) noexcept {
    if (response.opcode == orbvi::usb::ControlOpcode::stop &&
        (response.status == orbvi::usb::ControlStatus::accepted ||
         response.status == orbvi::usb::ControlStatus::already_in_state)) {
      stop_acknowledged_.store(response.request_id, std::memory_order_release);
    }
  }

 private:
  class Connection {
   public:
    Connection(libusb_context* context, Impl& owner)
        : context_(context), owner_(owner) {}
    ~Connection() { close(); }

    bool open(std::string& error) {
      libusb_device** devices = nullptr;
      const ssize_t count = libusb_get_device_list(context_, &devices);
      if (count < 0) {
        error = std::string("cannot enumerate USB devices: ") +
                libusb_error_name(static_cast<int>(count));
        return false;
      }
      std::unique_ptr<libusb_device*, DeviceListDeleter> list(devices);
      struct Candidate {
        libusb_device* device = nullptr;
        InterfaceInfo interface;
        std::uint16_t pid = 0;
      };
      std::vector<Candidate> candidates;
      bool matched_vid_pid = false;
      std::string interface_error;
      for (const auto pid : owner_.options_.pids) {
        candidates.clear();
        for (ssize_t index = 0; index < count; ++index) {
          libusb_device_descriptor descriptor{};
          if (libusb_get_device_descriptor(devices[index], &descriptor) !=
                  LIBUSB_SUCCESS ||
              descriptor.idVendor != owner_.options_.vid ||
              descriptor.idProduct != pid) {
            continue;
          }
          if (owner_.options_.bus_number != 0 &&
              libusb_get_bus_number(devices[index]) !=
                  owner_.options_.bus_number) {
            continue;
          }
          if (owner_.options_.device_address != 0 &&
              libusb_get_device_address(devices[index]) !=
                  owner_.options_.device_address) {
            continue;
          }
          matched_vid_pid = true;
          InterfaceInfo interface;
          std::string candidate_error;
          if (find_x5_interface(devices[index], interface, candidate_error)) {
            candidates.push_back({devices[index], interface, pid});
          } else {
            interface_error = candidate_error;
          }
        }
        if (!candidates.empty()) break;
      }
      if (candidates.empty()) {
        error = matched_vid_pid
                    ? "ORBVI VID:PID found but no usable ff/58/35 interface: " +
                          interface_error
                    : "ORBVI USB device not found";
        return false;
      }
      if (candidates.size() != 1) {
        error = "multiple compatible ORBVI devices found; set usb.bus_number "
                "and usb.device_address";
        return false;
      }
      const Candidate candidate = candidates.front();
      interface_ = candidate.interface;
      const int open_result = libusb_open(candidate.device, &handle_);
      if (open_result != LIBUSB_SUCCESS) {
        handle_ = nullptr;
        error = std::string("cannot open ORBVI USB device: ") +
                libusb_error_name(open_result) +
                ". Check the temporary device-node ACL.";
        return false;
      }
      if (libusb_kernel_driver_active(handle_, interface_.number) == 1) {
        error = "ff/58/35 already has a kernel driver; refusing to detach it";
        close();
        return false;
      }
      const int claim_result =
          libusb_claim_interface(handle_, interface_.number);
      if (claim_result != LIBUSB_SUCCESS) {
        error = std::string("cannot claim ff/58/35 interface: ") +
                libusb_error_name(claim_result);
        close();
        return false;
      }
      claimed_ = true;
      speed_ = libusb_get_device_speed(candidate.device);
      if (owner_.options_.require_superspeed && !is_superspeed(speed_)) {
        error = "ORBVI device is not connected at SuperSpeed";
        close();
        return false;
      }
      if (!submit(error)) return false;
      if (owner_.options_.manage_stream) {
        control_request_id_ = orbvi::usb::next_control_request_id();
        if (!send_control(orbvi::usb::ControlOpcode::start, error)) {
          close();
          return false;
        }
        stream_requested_ = true;
        next_keepalive_ = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(
                              owner_.options_.keepalive_ms);
      }
      UsbConnectionEvent event;
      event.connected = true;
      event.superspeed = is_superspeed(speed_);
      event.speed_mbps = speed_mbps(speed_);
      event.detail = owner_.options_.manage_stream
                         ? "claimed ff/58/35 and sent USB START"
                         : "claimed ff/58/35 Bulk-IN (legacy no-control mode)";
      owner_.connection_changed(event);
      announced_connected_ = true;
      return true;
    }

    void run() {
      disconnected_ = false;
      failed_ = false;
      closing_ = false;
      while (!owner_.stopping_.load() && !disconnected_ && !failed_) {
        timeval timeout{0, 100000};
        const int result =
            libusb_handle_events_timeout_completed(context_, &timeout, nullptr);
        if (result != LIBUSB_SUCCESS && result != LIBUSB_ERROR_INTERRUPTED) {
          owner_.record_error(std::string("libusb event error: ") +
                              libusb_error_name(result));
          failed_ = true;
        }
        if (!failed_ && !disconnected_ && stream_requested_ &&
            std::chrono::steady_clock::now() >= next_keepalive_) {
          std::string error;
          if (!send_control(orbvi::usb::ControlOpcode::keepalive, error)) {
            owner_.record_error(error);
            failed_ = true;
          } else {
            next_keepalive_ = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(
                                  owner_.options_.keepalive_ms);
          }
        }
      }
    }

    void close() noexcept {
      if (!handle_) return;
      if (stream_requested_ && !disconnected_) {
        std::string error;
        owner_.stop_acknowledged_.store(0, std::memory_order_release);
        if (!send_control(orbvi::usb::ControlOpcode::stop, error)) {
          owner_.record_error(error);
        } else {
          // Keep receiving until the matching STOP response. This consumes
          // the Producer's final complete records and prevents an old ACK or
          // partial record from being presented to the next host process.
          const auto control_drain = std::chrono::steady_clock::now() +
                                     std::chrono::seconds(12);
          while (std::chrono::steady_clock::now() < control_drain &&
                 owner_.stop_acknowledged_.load(std::memory_order_acquire) !=
                     control_request_id_) {
            timeval timeout{0, 50000};
            libusb_handle_events_timeout_completed(context_, &timeout, nullptr);
          }
        }
        stream_requested_ = false;
      }
      // During the STOP drain, callbacks keep resubmitting IN transfers so
      // the service acknowledgement and Producer's final complete records do
      // not remain queued for the next host process. Switch to cancellation
      // mode only after that drain window.
      closing_ = true;
      const auto cancel_all = [this] {
        for (auto& slot : slots_) {
          if (slot->submitted) libusb_cancel_transfer(slot->transfer);
        }
      };
      cancel_all();
      const auto deadline = std::chrono::steady_clock::now() +
                            std::chrono::seconds(5);
      auto retry = std::chrono::steady_clock::now() +
                   std::chrono::milliseconds(500);
      while (active_transfers_ != 0 &&
             std::chrono::steady_clock::now() < deadline) {
        timeval timeout{0, 100000};
        libusb_handle_events_timeout_completed(context_, &timeout, nullptr);
        if (std::chrono::steady_clock::now() >= retry) {
          cancel_all();
          retry = std::chrono::steady_clock::now() +
                  std::chrono::milliseconds(500);
        }
      }
      if (active_transfers_ != 0) {
        // Match the proven standalone receiver invariant: in-flight libusb
        // user_data must never be freed. Continuing would be a use-after-free.
        owner_.record_error(
            "libusb did not retire cancelled transfers within five seconds");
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
      if (announced_connected_) {
        UsbConnectionEvent event;
        event.connected = false;
        event.detail = disconnected_ ? "USB device disconnected"
                                     : (failed_ ? "USB receive failed"
                                                : "USB source stopped");
        owner_.connection_changed(event);
        announced_connected_ = false;
      }
    }

   private:
    struct TransferSlot {
      Connection* owner = nullptr;
      libusb_transfer* transfer = nullptr;
      std::vector<unsigned char> buffer;
      bool submitted = false;
    };

    static void LIBUSB_CALL transfer_callback(libusb_transfer* transfer) {
      auto* slot = static_cast<TransferSlot*>(transfer->user_data);
      slot->owner->on_transfer(*slot);
    }

    bool send_control(orbvi::usb::ControlOpcode opcode,
                      std::string& error) {
      orbvi::usb::ControlRequest request;
      request.opcode = opcode;
      request.request_id = control_request_id_;
      if (opcode == orbvi::usb::ControlOpcode::start) {
        request.camera_mask = owner_.options_.camera_mask;
        request.flags = orbvi::usb::kControlProductionFlags;
        request.maximum_skew_ns = owner_.options_.maximum_skew_ns;
        request.lease_timeout_ms = owner_.options_.lease_timeout_ms;
      }
      const bool sent = orbvi::usb::send_libusb_control_request(
          handle_, interface_.out_endpoint, request,
          owner_.options_.control_timeout_ms, error);
      owner_.record_control(sent);
      return sent;
    }

    bool submit(std::string& error) {
      try {
        slots_.reserve(owner_.options_.transfers);
        for (unsigned index = 0; index < owner_.options_.transfers; ++index) {
          auto slot = std::make_unique<TransferSlot>();
          slot->owner = this;
          slot->buffer.resize(owner_.options_.transfer_size);
          slot->transfer = libusb_alloc_transfer(0);
          if (!slot->transfer) throw std::bad_alloc();
          libusb_fill_bulk_transfer(
              slot->transfer, handle_, interface_.in_endpoint,
              slot->buffer.data(), static_cast<int>(slot->buffer.size()),
              &Connection::transfer_callback, slot.get(),
              owner_.options_.transfer_timeout_ms);
          slots_.push_back(std::move(slot));
          auto& stored = *slots_.back();
          const int result = libusb_submit_transfer(stored.transfer);
          if (result != LIBUSB_SUCCESS) {
            error = std::string("cannot submit Bulk-IN transfer: ") +
                    libusb_error_name(result);
            close();
            return false;
          }
          stored.submitted = true;
          ++active_transfers_;
        }
      } catch (const std::exception& exception) {
        error = std::string("cannot allocate USB transfers: ") +
                exception.what();
        close();
        return false;
      }
      return true;
    }

    void on_transfer(TransferSlot& slot) noexcept {
      if (!slot.submitted) return;
      if ((slot.transfer->status == LIBUSB_TRANSFER_COMPLETED ||
           slot.transfer->status == LIBUSB_TRANSFER_TIMED_OUT) &&
          slot.transfer->actual_length > 0) {
        const auto length =
            static_cast<std::size_t>(slot.transfer->actual_length);
        owner_.record_bytes(length);
        try {
          owner_.bytes_handler_(slot.buffer.data(), length);
        } catch (const std::exception& exception) {
          owner_.record_error(std::string("X5US receive callback failed: ") +
                              exception.what());
          failed_ = true;
        } catch (...) {
          owner_.record_error("X5US receive callback failed");
          failed_ = true;
        }
      }
      switch (slot.transfer->status) {
        case LIBUSB_TRANSFER_COMPLETED:
          break;
        case LIBUSB_TRANSFER_TIMED_OUT:
          break;
        case LIBUSB_TRANSFER_CANCELLED:
          break;
        case LIBUSB_TRANSFER_NO_DEVICE:
          disconnected_ = true;
          break;
        default:
          owner_.record_error(std::string("Bulk-IN transfer failed: ") +
                              transfer_status_name(slot.transfer->status));
          failed_ = true;
          break;
      }
      if (!closing_ && !owner_.stopping_.load() && !disconnected_ && !failed_ &&
          (slot.transfer->status == LIBUSB_TRANSFER_COMPLETED ||
           slot.transfer->status == LIBUSB_TRANSFER_TIMED_OUT)) {
        const int result = libusb_submit_transfer(slot.transfer);
        if (result == LIBUSB_SUCCESS) return;
        owner_.record_error(std::string("cannot resubmit Bulk-IN transfer: ") +
                            libusb_error_name(result));
        if (result == LIBUSB_ERROR_NO_DEVICE) {
          disconnected_ = true;
        } else {
          failed_ = true;
        }
      }
      slot.submitted = false;
      if (active_transfers_ != 0) --active_transfers_;
    }

    libusb_context* context_ = nullptr;
    Impl& owner_;
    libusb_device_handle* handle_ = nullptr;
    InterfaceInfo interface_;
    std::vector<std::unique_ptr<TransferSlot>> slots_;
    std::size_t active_transfers_ = 0;
    int speed_ = LIBUSB_SPEED_UNKNOWN;
    bool claimed_ = false;
    bool closing_ = false;
    bool disconnected_ = false;
    bool failed_ = false;
    bool announced_connected_ = false;
    bool stream_requested_ = false;
    std::uint64_t control_request_id_ = 0;
    std::chrono::steady_clock::time_point next_keepalive_{};
  };

  void run() noexcept {
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      snapshot_.running = true;
    }
    libusb_context* raw_context = nullptr;
    const int init_result = libusb_init(&raw_context);
    if (init_result != LIBUSB_SUCCESS) {
      record_error(std::string("libusb_init failed: ") +
                   libusb_error_name(init_result));
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      snapshot_.running = false;
      return;
    }
    std::unique_ptr<libusb_context, decltype(&libusb_exit)>
        context(raw_context, &libusb_exit);
    while (!stopping_.load()) {
      Connection connection(context.get(), *this);
      std::string error;
      if (!connection.open(error)) {
        record_error(error);
        UsbConnectionEvent event;
        event.detail = error;
        connection_changed(event);
      } else {
        connection.run();
        connection.close();
      }
      if (stopping_.load()) break;
      std::unique_lock<std::mutex> lock(wait_mutex_);
      wake_.wait_for(lock, std::chrono::milliseconds(options_.reconnect_ms),
                     [this] { return stopping_.load(); });
    }
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot_.running = false;
    snapshot_.connected = false;
  }

  void record_bytes(std::size_t bytes) noexcept {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot_.bytes += bytes;
    ++snapshot_.transfers;
  }

  void record_error(std::string error) noexcept {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    ++snapshot_.errors;
    snapshot_.last_error = std::move(error);
  }

  void record_control(bool success) noexcept {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    ++snapshot_.control_requests;
    if (!success) ++snapshot_.control_errors;
  }

  void connection_changed(const UsbConnectionEvent& event) noexcept {
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      const bool was_connected = snapshot_.connected;
      snapshot_.connected = event.connected;
      snapshot_.superspeed = event.superspeed;
      snapshot_.speed_mbps = event.speed_mbps;
      if (event.connected && !was_connected) ++snapshot_.connections;
      if (!event.connected && was_connected) ++snapshot_.disconnects;
      if (!event.connected && !event.detail.empty()) {
        snapshot_.last_error = event.detail;
      }
    }
    if (connection_handler_) {
      try {
        connection_handler_(event);
      } catch (...) {
        record_error("USB connection callback failed");
      }
    }
  }

  UsbBulkSourceOptions options_;
  BytesHandler bytes_handler_;
  ConnectionHandler connection_handler_;
  std::atomic<bool> stopping_{false};
  mutable std::mutex lifecycle_mutex_;
  std::thread worker_;
  std::mutex wait_mutex_;
  std::condition_variable wake_;
  mutable std::mutex snapshot_mutex_;
  UsbBulkSourceSnapshot snapshot_;
  std::atomic<std::uint64_t> stop_acknowledged_{0};
};

UsbBulkSource::UsbBulkSource(UsbBulkSourceOptions options,
                             BytesHandler bytes_handler,
                             ConnectionHandler connection_handler)
    : impl_(std::make_unique<Impl>(std::move(options),
                                   std::move(bytes_handler),
                                   std::move(connection_handler))) {}

UsbBulkSource::~UsbBulkSource() = default;

void UsbBulkSource::start() { impl_->start(); }

void UsbBulkSource::stop() noexcept { impl_->stop(); }

void UsbBulkSource::note_control_response(
    const orbvi::usb::ControlResponse& response) noexcept {
  impl_->note_control_response(response);
}

UsbBulkSourceSnapshot UsbBulkSource::snapshot() const {
  return impl_->snapshot();
}

}  // namespace orbvi::usb::ros2
