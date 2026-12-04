#pragma once

#include "orbvi_usb/board/thread_runtime.hpp"
#include "orbvi_usb/board/types.hpp"

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace orbvi::usb::board {

class ParallelImageGroupProcessor;

struct ByteSlice {
  const std::uint8_t* data = nullptr;
  std::size_t size = 0;
};

struct ByteStreamWriteMetrics {
  // Counts actual sendmsg(2) invocations.  A call which returns EINTR or
  // EAGAIN is still a syscall and is therefore included.
  std::uint64_t send_syscalls = 0;
  // Counts actual poll(2) invocations made while waiting after EAGAIN.
  std::uint64_t poll_waits = 0;
  std::uint64_t eagain_events = 0;
  // A positive sendmsg result smaller than the bytes submitted by that
  // syscall is one partial write.
  std::uint64_t partial_writes = 0;
  // Bytes accepted by the socket, including bytes from a failed all-or-error
  // write.  Session changes make such a failed prefix uncommitted protocol
  // data, but it is still useful transport load.
  std::uint64_t bytes = 0;
};

class ByteStream {
 public:
  virtual ~ByteStream() = default;
  virtual bool connect(const std::string& path, std::string& error) = 0;
  virtual bool write_all(const std::uint8_t* data, std::size_t size,
                         std::string& error) = 0;
  // Default compatibility path preserves existing ByteStream implementations.
  // UnixByteStream overrides this with one logical gather write and one total
  // deadline shared by all slices.
  // completed_slices is the exact complete prefix accepted before success or
  // failure.  This lets callers commit independent records without replaying
  // an already complete prefix after a reconnect.  A partially accepted slice
  // is deliberately not counted.
  virtual bool write_many(const ByteSlice* slices, std::size_t count,
                          std::size_t& completed_slices,
                          std::string& error);
  // Return and reset metrics accumulated since the previous call.  Streams
  // without transport-level observability keep the default all-zero result.
  virtual ByteStreamWriteMetrics take_write_metrics() noexcept;
  virtual void close() noexcept = 0;
};

using ByteStreamFactory = std::function<std::unique_ptr<ByteStream>()>;
using GenerationFactory = std::function<std::uint64_t()>;
using DrainCancelPredicate = std::function<bool()>;

// Selects only the local Producer -> x5-bulkd Unix socket I/O behavior.
// Connection establishment is always bounded and nonblocking. In blocking
// mode O_NONBLOCK is cleared only after connect succeeds, and every logical
// write_many operation still has one total send_timeout deadline.
enum class SocketIoMode {
  nonblocking,
  blocking,
};

std::unique_ptr<ByteStream> make_unix_byte_stream(
    std::chrono::milliseconds send_timeout,
    SocketIoMode io_mode = SocketIoMode::nonblocking);

// Create a writer which duplicates an already-connected AF_UNIX stream each
// time ByteStream::connect() is called.  The original descriptor remains
// owned by the resident control service/Producer process and may be used for
// independent reads of host-to-board commands.  No second bulk.sock client is
// created, preserving x5-bulkd's single-client ownership contract.
std::unique_ptr<ByteStream> make_inherited_unix_byte_stream(
    int connected_fd, std::chrono::milliseconds send_timeout,
    SocketIoMode io_mode = SocketIoMode::nonblocking);

// Create a data-only writer for an already enabled FunctionFS IN endpoint.
// The vendor x5-bulkd process must continue to own ep0, ep2 and the Unix
// control socket. Opening/closing this additional ep1 descriptor therefore
// cannot unbind the composite Gadget, while large direct writes avoid the
// vendor bridge's 64 KiB socketpair copy. The caller is still responsible for
// retaining its inherited control socket descriptor for the process lifetime.
std::unique_ptr<ByteStream> make_functionfs_in_stream(
    std::string endpoint_path);

// Selects only how the single ordered publisher submits already-complete
// X5US records to bulk.sock.  It does not change record contents, sequence
// allocation, reconnect boundaries, queue ownership, or Gadget state.
enum class SocketWriteMode {
  gather,
  record,
};

struct PublisherOptions {
  std::string socket_path = "/run/x5-usb-gadget/bulk.sock";
  // Gather is the production default. Record is a diagnostic/A-B fallback
  // that calls write_all once per complete record in the same wire order.
  SocketWriteMode socket_write_mode = SocketWriteMode::gather;
  // Nonblocking preserves the established poll-based production path.
  // Blocking is an explicit A/B option for the Producer-side Unix socket;
  // it does not alter x5-bulkd, FunctionFS, or USB Gadget configuration.
  SocketIoMode socket_io_mode = SocketIoMode::nonblocking;
  // Optional X5 eight-core role split. None preserves normal scheduling.
  ThreadAffinityProfile thread_affinity_profile =
      ThreadAffinityProfile::none;
  std::size_t image_queue_groups = 2;
  std::size_t image_queue_bytes = 32U * 1024U * 1024U;
  // Fixed CPU pool used to prepare the selected cameras within one group.
  // The ordered publisher thread remains the sole ByteStream writer.
  std::size_t image_workers = 4;
  // Default transport policy converts established RAW10 16-bit containers to
  // tight MIPI packed RAW10 before CRC/COBS. False retains the input layout
  // while still using parallel per-camera encoding.
  bool pack_raw10 = true;
  std::size_t imu_queue_samples = 4096;
  std::size_t imu_burst_after_group = 64;
  std::chrono::milliseconds reconnect_interval{250};
  std::chrono::milliseconds send_timeout{2000};
  std::chrono::milliseconds session_interval{1000};
  SessionMetadata session;
  // Called after each successful Unix-socket connection and before the
  // SESSION_INITIAL record is built. Production supplies a boot-scoped,
  // file-locked allocator; tests may omit it for process-local numbering.
  GenerationFactory next_generation;
  // Nonblocking, called only by the sole wire writer. Empty means no reply.
  // Replies are reserved in image/command/IMU/lookahead order, never injected
  // by a second process into bulk.sock.
  std::function<std::vector<std::uint8_t>()> next_control_reply;
};

struct PublisherMetrics {
  std::uint64_t image_groups_accepted = 0;
  std::uint64_t image_groups_sent = 0;
  std::uint64_t image_groups_evicted = 0;
  std::uint64_t image_groups_encoding_dropped = 0;
  std::uint64_t image_groups_shutdown_dropped = 0;
  bool image_sent_group_id_valid = false;
  std::uint32_t image_first_sent_group_id = 0;
  std::uint32_t image_last_sent_group_id = 0;
  bool image_evicted_group_id_valid = false;
  std::uint32_t image_first_evicted_group_id = 0;
  std::uint32_t image_last_evicted_group_id = 0;
  bool image_failed_group_id_valid = false;
  std::uint32_t image_first_failed_group_id = 0;
  std::uint32_t image_last_failed_group_id = 0;
  bool image_preparation_error_valid = false;
  std::string image_first_preparation_error;
  std::string image_last_preparation_error;
  std::uint64_t image_frames_evicted = 0;
  std::uint64_t image_bytes_evicted = 0;
  std::uint64_t image_frames_shutdown_dropped = 0;
  std::uint64_t image_bytes_shutdown_dropped = 0;
  std::uint64_t image_prepare_attempts = 0;
  std::uint64_t image_groups_prepared = 0;
  std::uint64_t image_frames_prepared = 0;
  std::uint64_t image_input_bytes_prepared = 0;
  std::uint64_t image_packed_bytes_prepared = 0;
  std::uint64_t image_wire_bytes_prepared = 0;
  // Wall time measures group latency/throughput; worker time is the sum of
  // per-frame CPU task durations and may exceed wall time under parallelism.
  std::uint64_t image_prepare_wall_nanoseconds = 0;
  std::uint64_t image_prepare_max_nanoseconds = 0;
  std::uint64_t image_worker_nanoseconds = 0;
  // Counts are per image preparation attempt, including deterministic drops,
  // stale look-ahead work, and transport retries.
  std::uint64_t x5_frame_id_carriers_verified = 0;
  std::uint64_t x5_frame_id_carriers_normalized = 0;
  std::uint64_t x5_frame_id_carrier_mismatches = 0;
  // The publisher overlaps one future group's CPU preparation with the
  // current group's ordered transport writes. These counters make the
  // pipeline visible on the real board without changing the X5US stream.
  std::uint64_t image_send_attempts = 0;
  std::uint64_t image_send_wall_nanoseconds = 0;
  std::uint64_t image_send_max_nanoseconds = 0;
  std::uint64_t image_pipeline_jobs = 0;
  std::uint64_t image_pipeline_wait_nanoseconds = 0;
  std::uint64_t image_pipeline_wait_max_nanoseconds = 0;
  std::uint64_t image_pipeline_stale_preparations = 0;
  std::uint64_t image_queue_groups_high_water = 0;
  std::uint64_t image_queue_bytes_high_water = 0;
  std::uint64_t imu_samples_accepted = 0;
  std::uint64_t imu_samples_sent = 0;
  std::uint64_t imu_samples_evicted = 0;
  std::uint64_t imu_samples_encoding_dropped = 0;
  std::uint64_t imu_samples_shutdown_dropped = 0;
  std::uint64_t imu_queue_samples_high_water = 0;
  // Stage attempt counters include reconnect retries. Encode sample attempts
  // also include deterministic samples later counted as encoding_dropped;
  // send sample attempts count every record submitted in a socket attempt.
  std::uint64_t imu_encode_batch_attempts = 0;
  std::uint64_t imu_encode_sample_attempts = 0;
  std::uint64_t imu_encode_wall_nanoseconds = 0;
  std::uint64_t imu_encode_max_nanoseconds = 0;
  std::uint64_t imu_send_batch_attempts = 0;
  std::uint64_t imu_send_sample_attempts = 0;
  std::uint64_t imu_send_wall_nanoseconds = 0;
  std::uint64_t imu_send_max_nanoseconds = 0;
  std::uint64_t connections = 0;
  std::uint64_t reconnects = 0;
  std::uint64_t sessions_sent = 0;
  // Initial SESSION setup is intentionally excluded. These describe only
  // periodic SESSION records attempted by the steady-state writer.
  std::uint64_t periodic_session_encode_attempts = 0;
  std::uint64_t periodic_session_encode_wall_nanoseconds = 0;
  std::uint64_t periodic_session_encode_max_nanoseconds = 0;
  std::uint64_t periodic_session_send_attempts = 0;
  std::uint64_t periodic_session_send_wall_nanoseconds = 0;
  std::uint64_t periodic_session_send_max_nanoseconds = 0;
  std::uint64_t socket_send_syscalls = 0;
  std::uint64_t socket_poll_waits = 0;
  std::uint64_t socket_eagain_events = 0;
  std::uint64_t socket_partial_writes = 0;
  std::uint64_t socket_bytes_sent = 0;
  // A clean bounded run parks the writer while retaining the bulk.sock file
  // descriptor. This gives x5-bulkd/FunctionFS time to retire bytes already
  // accepted by the Unix socket before close(2).
  std::uint64_t post_send_hold_attempts = 0;
  std::uint64_t post_send_holds_completed = 0;
  std::uint64_t post_send_hold_failures = 0;
  std::uint64_t post_send_hold_nanoseconds = 0;
  std::uint64_t transport_errors = 0;
  std::uint64_t encoding_errors = 0;
  std::uint64_t fatal_errors = 0;
};

// A single writer owns the Unix stream.  Camera and IIO threads only copy/move
// owned data into bounded queues and never wait for USB or FunctionFS.
class AsyncPublisher {
 public:
  explicit AsyncPublisher(PublisherOptions options,
                          ByteStreamFactory stream_factory = {});
  ~AsyncPublisher();

  AsyncPublisher(const AsyncPublisher&) = delete;
  AsyncPublisher& operator=(const AsyncPublisher&) = delete;

  void start();
  void stop();
  bool enqueue_image_group(RawFrameGroup&& group);
  bool enqueue_imu(ImuSample sample);
  // Wait until every item accepted so far has reached one terminal outcome:
  // sent, queue-evicted, or dropped because deterministic encoding validation
  // failed. Producers must stop enqueueing before using this as a shutdown
  // drain barrier. Returns false on timeout or if stop() interrupts the drain.
  // cancel_requested is polled at a bounded interval because an async signal
  // handler cannot safely notify this condition variable. An empty predicate
  // preserves the original wait-until-drained-or-timeout behavior.
  [[nodiscard]] bool drain_for(
      std::chrono::milliseconds timeout,
      DrainCancelPredicate cancel_requested = DrainCancelPredicate{});
  // After a successful drain, park the writer without closing bulk.sock and
  // hold it quiescent for hold_duration. timeout includes both the worker
  // acknowledgement and the requested hold. On success the writer deliberately
  // remains parked until stop(); this prevents a periodic SESSION record from
  // racing the final close. Returns false on timeout, a new transport failure,
  // fatal worker failure, or stop(). Producers must not enqueue after calling
  // this method.
  [[nodiscard]] bool post_send_hold_for(
      std::chrono::milliseconds hold_duration,
      std::chrono::milliseconds timeout);
  [[nodiscard]] PublisherMetrics metrics() const;
  [[nodiscard]] std::string last_error() const;

 private:
  void run() noexcept;

  PublisherOptions options_;
  ByteStreamFactory stream_factory_;
  std::unique_ptr<ParallelImageGroupProcessor> image_processor_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::condition_variable drained_condition_;
  std::deque<RawFrameGroup> image_queue_;
  std::deque<ImuSample> imu_queue_;
  std::size_t image_queue_bytes_ = 0;
  PublisherMetrics metrics_;
  std::string last_error_;
  bool started_ = false;
  bool stopping_ = false;
  bool fatal_ = false;
  bool post_send_hold_requested_ = false;
  bool post_send_hold_active_ = false;
  std::uint64_t post_send_hold_transport_errors_ = 0;
  std::thread worker_;
};

}  // namespace orbvi::usb::board
