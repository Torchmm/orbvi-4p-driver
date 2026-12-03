#include "orbvi_usb/raw_stream_capture.hpp"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace usb = orbvi::usb;

namespace {

void check(bool value, const char* expression, int line) {
  if (!value) {
    throw std::runtime_error("check failed at line " + std::to_string(line) +
                             ": " + expression);
  }
}
#define CHECK(expression) check(static_cast<bool>(expression), #expression, __LINE__)

struct MemorySink {
  std::mutex mutex;
  std::condition_variable condition;
  std::vector<std::uint8_t> bytes;
  std::size_t commit_calls = 0;
  std::size_t fail_on_call = 0;
  bool block_first = false;
  bool first_entered = false;
  bool release_first = false;
  bool fail_finish = false;
};

usb::RawStreamCaptureIo memory_io(const std::shared_ptr<MemorySink>& sink) {
  usb::RawStreamCaptureIo io;
  io.commit_chunk =
      [sink](const std::uint8_t* data, std::size_t size,
             std::string& error) {
        std::unique_lock<std::mutex> lock(sink->mutex);
        ++sink->commit_calls;
        if (sink->block_first && sink->commit_calls == 1) {
          sink->first_entered = true;
          sink->condition.notify_all();
          sink->condition.wait(lock, [&] { return sink->release_first; });
        }
        if (sink->fail_on_call == sink->commit_calls) {
          error = "injected atomic write failure";
          return false;
        }
        sink->bytes.insert(sink->bytes.end(), data, data + size);
        return true;
      };
  io.finish = [sink](std::string& error) {
    if (sink->fail_finish) {
      error = "injected finalizer failure";
      return false;
    }
    return true;
  };
  return io;
}

usb::RawStreamCaptureOptions options(std::uint64_t maximum_bytes) {
  usb::RawStreamCaptureOptions result;
  result.maximum_bytes = maximum_bytes;
  result.queue_capacity_bytes = 1024;
  result.maximum_record_bytes = 128;
  return result;
}

void test_chunking_and_boundary_extension() {
  auto sink = std::make_shared<MemorySink>();
  usb::RawStreamCapture capture(options(8), memory_io(sink));
  const std::vector<std::uint8_t> first{9, 8, 0, 1, 2};
  const std::vector<std::uint8_t> second{3, 0, 4, 5};
  const std::vector<std::uint8_t> third{6, 7, 8, 0, 99, 0};
  capture.feed(first.data(), first.size());
  capture.feed(second.data(), second.size());
  CHECK(!capture.terminal());
  capture.feed(third.data(), third.size());
  CHECK(capture.terminal());
  CHECK(capture.finish());

  const std::vector<std::uint8_t> expected{
      0, 1, 2, 3, 0, 4, 5, 6, 7, 8, 0};
  {
    std::lock_guard<std::mutex> lock(sink->mutex);
    CHECK(sink->bytes == expected);
  }
  const auto status = capture.snapshot();
  CHECK(status.complete);
  CHECK(!status.failed);
  CHECK(status.accepted_bytes == expected.size());
  CHECK(status.written_bytes == expected.size());
  CHECK(status.discarded_prefix_bytes == 2);
  CHECK(status.target_boundary_reached);
  CHECK(status.queue_high_water_bytes > 0);
}

void test_disconnect_discards_only_partial_record() {
  auto sink = std::make_shared<MemorySink>();
  usb::RawStreamCapture capture(options(4), memory_io(sink));
  const std::vector<std::uint8_t> old_connection{9, 0, 1, 2};
  capture.feed(old_connection.data(), old_connection.size());
  capture.reset_input_alignment();
  const std::vector<std::uint8_t> new_connection{8, 7, 0, 4, 0, 5, 0};
  capture.feed(new_connection.data(), new_connection.size());
  CHECK(capture.finish());

  const std::vector<std::uint8_t> expected{0, 0, 4, 0};
  {
    std::lock_guard<std::mutex> lock(sink->mutex);
    CHECK(sink->bytes == expected);
  }
  const auto status = capture.snapshot();
  CHECK(status.discarded_prefix_bytes == 3);
  CHECK(status.discarded_partial_bytes == 2);
}

void test_incomplete_capture_never_writes_partial_record() {
  auto sink = std::make_shared<MemorySink>();
  usb::RawStreamCapture capture(options(100), memory_io(sink));
  const std::vector<std::uint8_t> input{9, 0, 1, 2, 3};
  capture.feed(input.data(), input.size());
  CHECK(!capture.finish());
  {
    std::lock_guard<std::mutex> lock(sink->mutex);
    CHECK(sink->bytes == std::vector<std::uint8_t>{0});
    CHECK(sink->bytes.back() == 0);
  }
  const auto status = capture.snapshot();
  CHECK(status.failed);
  CHECK(!status.complete);
  CHECK(status.discarded_partial_bytes == 3);
  CHECK(status.error.find("before the requested byte limit") !=
        std::string::npos);
}

void test_until_stop_commits_only_complete_records() {
  auto sink = std::make_shared<MemorySink>();
  auto capture_options = options(0);
  capture_options.complete_on_finish = true;
  usb::RawStreamCapture capture(capture_options, memory_io(sink));
  const std::vector<std::uint8_t> input{9, 8, 0, 1, 2, 0, 3, 4};
  capture.feed(input.data(), input.size());
  CHECK(!capture.terminal());
  CHECK(capture.finish());
  {
    std::lock_guard<std::mutex> lock(sink->mutex);
    CHECK(sink->bytes == std::vector<std::uint8_t>({0, 1, 2, 0}));
  }
  const auto status = capture.snapshot();
  CHECK(status.complete);
  CHECK(!status.failed);
  CHECK(status.completed_on_finish);
  CHECK(!status.target_boundary_reached);
  CHECK(status.discarded_prefix_bytes == 2);
  CHECK(status.discarded_partial_bytes == 2);
}

void test_until_stop_requires_a_complete_record() {
  auto sink = std::make_shared<MemorySink>();
  auto capture_options = options(0);
  capture_options.complete_on_finish = true;
  usb::RawStreamCapture capture(capture_options, memory_io(sink));
  const std::vector<std::uint8_t> input{1, 2, 3};
  capture.feed(input.data(), input.size());
  CHECK(!capture.finish());
  const auto status = capture.snapshot();
  CHECK(status.failed);
  CHECK(!status.complete);
  CHECK(status.error.find("without a complete COBS record") !=
        std::string::npos);
}

void test_atomic_write_failure_is_visible() {
  auto sink = std::make_shared<MemorySink>();
  sink->fail_on_call = 2;
  usb::RawStreamCapture capture(options(5), memory_io(sink));
  const std::vector<std::uint8_t> input{0, 1, 2, 3, 0};
  capture.feed(input.data(), input.size());
  CHECK(!capture.finish());
  {
    std::lock_guard<std::mutex> lock(sink->mutex);
    CHECK(sink->bytes == std::vector<std::uint8_t>{0});
    CHECK(sink->bytes.back() == 0);
  }
  const auto status = capture.snapshot();
  CHECK(status.failed);
  CHECK(status.error.find("injected atomic write failure") !=
        std::string::npos);
}

void test_finalizer_failure_is_visible() {
  auto sink = std::make_shared<MemorySink>();
  sink->fail_finish = true;
  usb::RawStreamCapture capture(options(5), memory_io(sink));
  const std::vector<std::uint8_t> input{0, 1, 2, 3, 0};
  capture.feed(input.data(), input.size());
  CHECK(!capture.finish());
  const auto status = capture.snapshot();
  CHECK(status.failed);
  CHECK(!status.complete);
  CHECK(status.error.find("injected finalizer failure") != std::string::npos);
  std::lock_guard<std::mutex> lock(sink->mutex);
  CHECK(sink->bytes == input);
  CHECK(sink->bytes.back() == 0);
}

void test_queue_overflow_is_visible_and_bounded() {
  auto sink = std::make_shared<MemorySink>();
  sink->block_first = true;
  auto capture_options = options(100);
  capture_options.queue_capacity_bytes = 4;
  usb::RawStreamCapture capture(capture_options, memory_io(sink));
  const std::vector<std::uint8_t> boundary{0};
  capture.feed(boundary.data(), boundary.size());
  {
    std::unique_lock<std::mutex> lock(sink->mutex);
    CHECK(sink->condition.wait_for(
        lock, std::chrono::seconds(2), [&] { return sink->first_entered; }));
  }
  const std::vector<std::uint8_t> records{1, 2, 3, 0, 4, 5, 6, 0};
  capture.feed(records.data(), records.size());
  CHECK(capture.terminal());
  {
    std::lock_guard<std::mutex> lock(sink->mutex);
    sink->release_first = true;
    sink->condition.notify_all();
  }
  CHECK(!capture.finish());
  const auto status = capture.snapshot();
  CHECK(status.failed);
  CHECK(status.queue_high_water_bytes == 4);
  CHECK(status.error.find("queue overflow") != std::string::npos);
  std::lock_guard<std::mutex> lock(sink->mutex);
  CHECK(!sink->bytes.empty());
  CHECK(sink->bytes.back() == 0);
}

void test_path_backed_capture() {
  char path[] = "/tmp/orbvi-raw-capture-test-XXXXXX";
  const int temporary = ::mkstemp(path);
  CHECK(temporary >= 0);
  CHECK(::close(temporary) == 0);
  try {
    auto capture_options = options(5);
    capture_options.path = path;
    usb::RawStreamCapture capture(capture_options);
    const std::vector<std::uint8_t> input{9, 0, 1, 2, 3, 0, 4, 0};
    capture.feed(input.data(), input.size());
    CHECK(capture.finish());

    std::ifstream file(path, std::ios::binary);
    const std::vector<std::uint8_t> bytes{
        std::istreambuf_iterator<char>(file),
        std::istreambuf_iterator<char>()};
    CHECK(bytes == std::vector<std::uint8_t>({0, 1, 2, 3, 0}));
  } catch (...) {
    (void)::unlink(path);
    throw;
  }
  CHECK(::unlink(path) == 0);
}

void test_invalid_options_do_not_truncate_path() {
  char path[] = "/tmp/orbvi-raw-capture-invalid-XXXXXX";
  const int temporary = ::mkstemp(path);
  CHECK(temporary >= 0);
  const std::vector<std::uint8_t> marker{1, 2, 3, 0};
  CHECK(::write(temporary, marker.data(), marker.size()) ==
        static_cast<ssize_t>(marker.size()));
  CHECK(::close(temporary) == 0);
  try {
    usb::RawStreamCaptureOptions invalid;
    invalid.path = path;
    invalid.maximum_bytes = 0;
    bool rejected = false;
    try {
      usb::RawStreamCapture capture(invalid);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    CHECK(rejected);
    std::ifstream file(path, std::ios::binary);
    const std::vector<std::uint8_t> bytes{
        std::istreambuf_iterator<char>(file),
        std::istreambuf_iterator<char>()};
    CHECK(bytes == marker);
  } catch (...) {
    (void)::unlink(path);
    throw;
  }
  CHECK(::unlink(path) == 0);
}

}  // namespace

int main() {
  try {
    test_chunking_and_boundary_extension();
    test_disconnect_discards_only_partial_record();
    test_incomplete_capture_never_writes_partial_record();
    test_until_stop_commits_only_complete_records();
    test_until_stop_requires_a_complete_record();
    test_atomic_write_failure_is_visible();
    test_finalizer_failure_is_visible();
    test_queue_overflow_is_visible_and_bounded();
    test_path_backed_capture();
    test_invalid_options_do_not_truncate_path();
    std::cout << "raw stream capture tests passed\n";
    return 0;
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
