#define main orbvi_usb_producer_embedded_main
#include "../src/main.cpp"
#undef main

#include <cassert>
#include <functional>
#include <initializer_list>
#include <iostream>
#include <string>
#include <vector>

namespace {

Options parse(std::initializer_list<const char*> arguments) {
  std::vector<std::string> storage;
  storage.reserve(arguments.size());
  for (const char* argument : arguments) storage.emplace_back(argument);
  std::vector<char*> argv;
  argv.reserve(storage.size());
  for (auto& argument : storage) argv.push_back(argument.data());
  return parse_options(static_cast<int>(argv.size()), argv.data());
}

void expect_invalid(const std::function<void()>& operation) {
  bool rejected = false;
  try {
    operation();
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  assert(rejected);
}

}  // namespace

int main() {
  {
    const auto defaults = parse({"producer", "--camera-mask", "1"});
    assert(defaults.trigger.frequency_hz == 10);
    assert(defaults.time_metadata.authority == board::BoardTimeAuthority::external_pps_uart);
    assert(defaults.time_metadata.source_capture_uncertainty_ns == 1000000);
    const auto explicit_options = parse({"producer", "--camera-mask", "1", "--time-authority", "external-pps-uart", "--time-pps-assert", "/tmp/pps/assert", "--time-refid", ".EXT."});
    assert(explicit_options.time_metadata.pps_assert_path == "/tmp/pps/assert");
    assert(explicit_options.time_metadata.ntpd_refid == ".EXT.");
  }
  expect_invalid([] { parse({"producer", "--camera-mask", "1", "--time-authority", "trusted-gnss"}); });

  {
    const auto options = parse({"producer", "--camera-mask", "0xf",
                                "--max-skew-ns", "1000000",
                                "--image-transport", "nv12-bulk"});
    assert(options.image_transport == ImageTransport::nv12_bulk);
    assert(!options.publisher.pack_raw10);
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--software-trigger",
               "--trigger-first-pulse-timeout-ms", "123",
               "--trigger-fifo", "required", "--trigger-fifo-priority",
               "42", "--trigger-frequency-hz", "28"});
    assert(options.external_trigger);
    assert(options.software_trigger);
    assert(options.trigger_first_pulse_timeout ==
           std::chrono::milliseconds(123));
    assert(options.trigger.realtime == board::RealtimeScheduling::require_fifo);
    assert(options.trigger.fifo_priority == 42);
    assert(options.trigger.frequency_hz == 28);
    assert(options.drain_timeout == std::chrono::milliseconds(10000));
    assert(options.post_send_hold == std::chrono::milliseconds(1000));
    assert(options.publisher.socket_write_mode ==
           board::SocketWriteMode::gather);
    assert(options.publisher.socket_io_mode ==
           board::SocketIoMode::nonblocking);
    assert(options.publisher.thread_affinity_profile ==
           board::ThreadAffinityProfile::none);
  }
  {
    const Options options = parse(
        {"producer", "--camera-mask", "0xf", "--max-skew-ns", "1000000",
         "--image-transport", "raw8-uvc", "--raw8-uvc-socket",
         "/tmp/raw8.sock"});
    assert(options.image_transport == ImageTransport::raw8_uvc);
    assert(options.raw8_uvc.socket_path == "/tmp/raw8.sock");
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--free-run"});
    assert(!options.external_trigger);
    assert(!options.software_trigger);
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--read-exposure"});
    assert(options.read_exposure);
  }
  {
    const Options options = parse({"producer", "--help"});
    assert(options.help);
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--drain-timeout-ms",
               "2500", "--post-send-hold-ms", "750"});
    assert(options.drain_timeout == std::chrono::milliseconds(2500));
    assert(options.post_send_hold == std::chrono::milliseconds(750));
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--post-send-hold-ms",
               "0"});
    assert(options.post_send_hold == std::chrono::milliseconds(0));
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--socket-write-mode",
               "record"});
    assert(options.publisher.socket_write_mode ==
           board::SocketWriteMode::record);
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--socket-write-mode",
               "gather"});
    assert(options.publisher.socket_write_mode ==
           board::SocketWriteMode::gather);
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--socket-io-mode",
               "blocking"});
    assert(options.publisher.socket_io_mode == board::SocketIoMode::blocking);
  }
  {
    const Options options =
        parse({"producer", "--camera-mask", "1", "--socket-io-mode",
               "nonblocking"});
    assert(options.publisher.socket_io_mode ==
           board::SocketIoMode::nonblocking);
  }
  {
    const Options options = parse(
        {"producer", "--camera-mask", "1", "--thread-affinity-profile",
         "split8-tx1"});
    assert(options.publisher.thread_affinity_profile ==
           board::ThreadAffinityProfile::split8_tx1);
  }
  {
    const Options options = parse(
        {"producer", "--camera-mask", "1", "--thread-affinity-profile",
         "split8-bridge01"});
    assert(options.publisher.thread_affinity_profile ==
           board::ThreadAffinityProfile::split8_bridge01);
  }

  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--image-transport", "raw8-uvc"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--image-transport", "invalid"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--thread-affinity-profile", "unknown"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--software-trigger", "--trigger-frequency-hz",
                             "0"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--software-trigger", "--trigger-frequency-hz",
                             "31"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--software-trigger", "--free-run"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--trigger-fifo", "disabled"}));
  });
  expect_invalid([] {
    static_cast<void>(parse(
        {"producer", "--camera-mask", "1", "--software-trigger",
         "--trigger-first-pulse-timeout-ms", "0"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--software-trigger", "--trigger-fifo",
                             "sometimes"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--software-trigger", "--trigger-fifo-priority",
                             "2147483648"}));
  });
  expect_invalid([] {
    static_cast<void>(
        parse({"producer", "--camera-mask", "1", "--drain-timeout-ms",
               "1000", "--post-send-hold-ms", "1000"}));
  });
  expect_invalid([] {
    static_cast<void>(
        parse({"producer", "--camera-mask", "1", "--drain-timeout-ms",
               "999", "--post-send-hold-ms", "1000"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--socket-write-mode", "invalid"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--socket-write-mode"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--socket-io-mode", "invalid"}));
  });
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--socket-io-mode"}));
  });
  // GPIO number is intentionally not configurable: software mode is fixed to
  // the audited board line GPIO417.
  expect_invalid([] {
    static_cast<void>(parse({"producer", "--camera-mask", "1",
                             "--software-trigger", "--trigger-gpio", "418"}));
  });
  std::cout << "PASS: producer trigger, socket-write, socket-io and shutdown CLI validation\n";
  return 0;
}
