#include "orbvi_usb/board/parallel_image_processor.hpp"

#include "orbvi_usb/board/raw10_codec.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <future>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace orbvi::usb::board {
namespace {

using Clock = std::chrono::steady_clock;

unsigned selected_frames(std::uint32_t camera_mask) noexcept {
  unsigned count = 0;
  for (unsigned camera = 0; camera < 4; ++camera) {
    if ((camera_mask & (1U << camera)) != 0) ++count;
  }
  return count;
}

std::uint64_t elapsed_nanoseconds(Clock::time_point start,
                                  Clock::time_point finish) noexcept {
  const auto value =
      std::chrono::duration_cast<std::chrono::nanoseconds>(finish - start)
          .count();
  return value > 0 ? static_cast<std::uint64_t>(value) : 0;
}

struct FrameResult {
  unsigned camera = 0;
  std::vector<std::uint8_t> record;
  std::uint64_t input_bytes = 0;
  std::uint64_t packed_bytes = 0;
  std::uint64_t worker_nanoseconds = 0;
  X5FrameIdCarrierResult carrier;
  std::string error;
};

}  // namespace

class ParallelImageGroupProcessor::Impl {
 public:
  explicit Impl(std::size_t worker_count,
                ThreadAffinityProfile affinity_profile)
      : worker_count_(worker_count),
        affinity_profile_(affinity_profile),
        initializing_workers_(worker_count) {
    if (worker_count_ == 0 || worker_count_ > 4) {
      throw std::invalid_argument("image worker count must be in 1..4");
    }
    workers_.reserve(worker_count_);
    try {
      for (std::size_t index = 0; index < worker_count_; ++index) {
        workers_.emplace_back([this, index] { worker_loop(index); });
      }
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        initialized_.wait(lock,
                          [this] { return initializing_workers_ == 0; });
        if (!initialization_error_.empty()) {
          stopping_ = true;
          throw std::runtime_error(initialization_error_);
        }
      }
    } catch (...) {
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        stopping_ = true;
      }
      queue_changed_.notify_all();
      for (auto& worker : workers_) {
        if (worker.joinable()) worker.join();
      }
      throw;
    }
  }

  ~Impl() {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      stopping_ = true;
    }
    queue_changed_.notify_all();
    for (auto& worker : workers_) {
      if (worker.joinable()) worker.join();
    }
  }

  std::size_t worker_count() const noexcept { return worker_count_; }

  template <typename Function>
  auto submit(Function&& function)
      -> std::future<decltype(std::forward<Function>(function)())> {
    using Result = decltype(std::forward<Function>(function)());
    auto task = std::make_shared<std::packaged_task<Result()>>(
        std::forward<Function>(function));
    auto future = task->get_future();
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (stopping_) throw std::logic_error("image worker pool is stopping");
      jobs_.emplace_back([task] { (*task)(); });
    }
    queue_changed_.notify_one();
    return future;
  }

  std::mutex& prepare_mutex() noexcept { return prepare_mutex_; }

 private:
  void worker_loop(std::size_t worker_index) noexcept {
    std::string initialization_error;
    const std::string name = "x5us-img" + std::to_string(worker_index);
    const bool initialized = configure_current_thread(
        affinity_profile_, ProducerThreadRole::image_worker,
        static_cast<unsigned>(worker_index), name.c_str(),
        initialization_error);
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (!initialized && initialization_error_.empty()) {
        initialization_error_ = std::move(initialization_error);
      }
      --initializing_workers_;
    }
    initialized_.notify_all();
    if (!initialized) return;

    for (;;) {
      std::function<void()> job;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_changed_.wait(lock,
                            [this] { return stopping_ || !jobs_.empty(); });
        if (stopping_ && jobs_.empty()) return;
        job = std::move(jobs_.front());
        jobs_.pop_front();
      }
      job();
    }
  }

  const std::size_t worker_count_;
  const ThreadAffinityProfile affinity_profile_;
  std::vector<std::thread> workers_;
  std::mutex queue_mutex_;
  std::condition_variable queue_changed_;
  std::condition_variable initialized_;
  std::deque<std::function<void()>> jobs_;
  std::size_t initializing_workers_ = 0;
  std::string initialization_error_;
  bool stopping_ = false;
  // The public contract intentionally accepts one ordered group at a time.
  // Serializing callers also guarantees references captured by tasks remain
  // valid until every future is consumed.
  std::mutex prepare_mutex_;
};

ParallelImageGroupProcessor::ParallelImageGroupProcessor(
    std::size_t worker_count, ThreadAffinityProfile affinity_profile)
    : impl_(std::make_unique<Impl>(worker_count, affinity_profile)) {}

ParallelImageGroupProcessor::~ParallelImageGroupProcessor() = default;

std::size_t ParallelImageGroupProcessor::worker_count() const noexcept {
  return impl_->worker_count();
}

bool ParallelImageGroupProcessor::prepare(
    const WireEncoder& encoder, const RawFrameGroup& group,
    std::uint64_t first_sequence, bool pack_raw10,
    PreparedImageGroup& output, std::string& error) {
  std::lock_guard<std::mutex> prepare_lock(impl_->prepare_mutex());
  if (group.camera_mask == 0 || (group.camera_mask & ~0x0fU) != 0) {
    error = "invalid image group camera mask";
    return false;
  }
  const std::size_t frame_count = selected_frames(group.camera_mask);
  if (frame_count >
      std::numeric_limits<std::uint64_t>::max() - first_sequence) {
    error = "X5US image group sequence range exhausted";
    return false;
  }
  for (unsigned camera = 0; camera < group.frames.size(); ++camera) {
    if ((group.camera_mask & (1U << camera)) == 0) continue;
    if (group.frames[camera].camera_id != camera ||
        group.frames[camera].pixels.empty()) {
      error = "image group camera identity or ownership mismatch";
      return false;
    }
  }

  const auto wall_start = Clock::now();
  std::array<std::future<FrameResult>, 4> futures;
  std::array<bool, 4> submitted{};
  std::uint64_t sequence = first_sequence;
  std::exception_ptr submission_failure;
  try {
    for (unsigned camera = 0; camera < group.frames.size(); ++camera) {
      if ((group.camera_mask & (1U << camera)) == 0) continue;
      const OwnedRawFrame& frame = group.frames[camera];
      const std::uint64_t frame_sequence = sequence++;
      futures[camera] = impl_->submit(
          [&encoder, &frame, &group, camera, frame_sequence, pack_raw10,
           group_id = group.group_id]() {
            const auto task_start = Clock::now();
            FrameResult result;
            result.camera = camera;
            result.input_bytes = frame.pixels.size();
            try {
              auto time_sync = group.time_sync;
              time_sync.session_id = encoder.session_id();
              time_sync.raw_timestamp_ns = frame.sensor_timestamp_ns;
              time_sync.synchronized_timestamp_ns = group.camera_synchronized_timestamp_ns[camera];
              const OwnedRawFrame* encoded_frame = &frame;
              OwnedRawFrame packed;
              if (pack_raw10 && frame.pixel_format != RawPixelFormat::nv12) {
                if (!pack_x5_raw10_frame(frame, packed, result.carrier,
                                         result.error)) {
                  result.worker_nanoseconds =
                      elapsed_nanoseconds(task_start, Clock::now());
                  return result;
                }
                encoded_frame = &packed;
              }
              result.packed_bytes = encoded_frame->pixels.size();
              result.record = encoder.image_at_sequence(
                  *encoded_frame, group_id, frame_sequence, &time_sync);
            } catch (const std::logic_error& exception) {
              result.error = exception.what();
              result.record.clear();
            }
            result.worker_nanoseconds =
                elapsed_nanoseconds(task_start, Clock::now());
            return result;
          });
      submitted[camera] = true;
    }
  } catch (...) {
    submission_failure = std::current_exception();
  }

  PreparedImageGroup candidate;
  candidate.group_id = group.group_id;
  candidate.camera_mask = group.camera_mask;
  candidate.first_sequence = first_sequence;
  candidate.frame_count = frame_count;
  std::exception_ptr task_failure = submission_failure;
  std::string first_error;
  for (unsigned camera = 0; camera < futures.size(); ++camera) {
    if (!submitted[camera]) continue;
    try {
      FrameResult result = futures[camera].get();
      candidate.input_bytes += result.input_bytes;
      candidate.packed_bytes += result.packed_bytes;
      candidate.worker_nanoseconds += result.worker_nanoseconds;
      candidate.x5_frame_id_carriers_verified +=
          result.carrier.verified ? 1U : 0U;
      candidate.x5_frame_id_carriers_normalized +=
          result.carrier.normalized ? 1U : 0U;
      candidate.x5_frame_id_carrier_mismatches +=
          result.carrier.mismatch ? 1U : 0U;
      if (!result.error.empty() && first_error.empty()) {
        first_error = "camera" + std::to_string(camera) + ": " + result.error;
      }
      candidate.wire_bytes += result.record.size();
      candidate.records[camera] = std::move(result.record);
    } catch (...) {
      if (!task_failure) task_failure = std::current_exception();
    }
  }
  if (task_failure) std::rethrow_exception(task_failure);
  if (!first_error.empty()) {
    output.x5_frame_id_carriers_verified =
        candidate.x5_frame_id_carriers_verified;
    output.x5_frame_id_carriers_normalized =
        candidate.x5_frame_id_carriers_normalized;
    output.x5_frame_id_carrier_mismatches =
        candidate.x5_frame_id_carrier_mismatches;
    error = std::move(first_error);
    return false;
  }
  candidate.wall_nanoseconds =
      elapsed_nanoseconds(wall_start, Clock::now());
  output = std::move(candidate);
  error.clear();
  return true;
}

}  // namespace orbvi::usb::board
