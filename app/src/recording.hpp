#pragma once
#include "model.hpp"
#include <functional>

namespace orbvi::app {
class Recorder {
 public:
  Recorder();
  ~Recorder();
  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;
  void start(const RecordingOptions&); // throws on setup failure; never opens USB
  void enqueue_group(std::shared_ptr<const CaptureGroup>);
  void enqueue_imu(const CaptureImu&);
  void stop(); // drain bounded queues and finalize MP4 on owning worker thread
  RecordingStatus status() const;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
void save_bgra_png(const BgraImage&, const std::filesystem::path&);
std::filesystem::path save_snapshot(const CaptureGroup&, const std::filesystem::path& parent);
}
