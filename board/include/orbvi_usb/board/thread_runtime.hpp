#pragma once

#include <cerrno>
#include <cstring>
#include <iostream>
#include <mutex>
#include <pthread.h>
#include <sched.h>
#include <sstream>
#include <string>
#include <sys/syscall.h>
#include <unistd.h>

namespace orbvi::usb::board {

// Disabled by default so offline tools and older boards retain the scheduler's
// normal policy.  The split8 profiles are deliberately board-specific: X5
// has eight CPUs, DWC3 interrupts were observed on CPU0, and production
// measurements showed that RAW preparation and the sole socket writer need
// separate CPUs.  split8_bridge01 additionally reserves CPU0-1 for DWC3 and
// the two active vendor x5-bulkd data-plane threads during a bounded trial.
enum class ThreadAffinityProfile {
  none,
  split8_tx1,
  split8_bridge01,
};

enum class ProducerThreadRole {
  main_auxiliary,
  image_worker,
  usb_sender,
  image_coordinator,
};

inline const char* thread_affinity_profile_name(
    ThreadAffinityProfile profile) noexcept {
  switch (profile) {
    case ThreadAffinityProfile::none:
      return "none";
    case ThreadAffinityProfile::split8_tx1:
      return "split8-tx1";
    case ThreadAffinityProfile::split8_bridge01:
      return "split8-bridge01";
  }
  return "unknown";
}

inline std::string cpu_set_text(const cpu_set_t& mask) {
  std::ostringstream output;
  bool first = true;
  for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
    if (!CPU_ISSET(cpu, &mask)) continue;
    if (!first) output << ',';
    output << cpu;
    first = false;
  }
  return first ? std::string("empty") : output.str();
}

inline bool configure_current_thread(ThreadAffinityProfile profile,
                                     ProducerThreadRole role,
                                     unsigned role_index,
                                     const char* thread_name,
                                     std::string& error) {
  if (!thread_name || std::strlen(thread_name) > 15U) {
    error = "invalid Linux thread name";
    return false;
  }
  int status = ::pthread_setname_np(::pthread_self(), thread_name);
  if (status != 0) {
    error = std::string("pthread_setname_np(") + thread_name + "): " +
            std::strerror(status);
    return false;
  }
  if (profile == ThreadAffinityProfile::none) {
    error.clear();
    return true;
  }
  if (profile != ThreadAffinityProfile::split8_tx1 &&
      profile != ThreadAffinityProfile::split8_bridge01) {
    error = "unknown thread affinity profile";
    return false;
  }

  cpu_set_t requested;
  CPU_ZERO(&requested);
  if (profile == ThreadAffinityProfile::split8_bridge01) {
    switch (role) {
      case ProducerThreadRole::main_auxiliary:
      case ProducerThreadRole::image_coordinator:
        CPU_SET(7, &requested);
        break;
      case ProducerThreadRole::usb_sender:
        CPU_SET(6, &requested);
        break;
      case ProducerThreadRole::image_worker:
        if (role_index >= 4U) {
          error = "image worker affinity index is outside 0..3";
          return false;
        }
        CPU_SET(static_cast<int>(2U + role_index), &requested);
        break;
    }
  } else {
    switch (role) {
      case ProducerThreadRole::main_auxiliary:
      case ProducerThreadRole::image_coordinator:
        CPU_SET(6, &requested);
        CPU_SET(7, &requested);
        break;
      case ProducerThreadRole::usb_sender:
        CPU_SET(1, &requested);
        break;
      case ProducerThreadRole::image_worker:
        if (role_index >= 4U) {
          error = "image worker affinity index is outside 0..3";
          return false;
        }
        CPU_SET(static_cast<int>(2U + role_index), &requested);
        break;
    }
  }

  status = ::pthread_setaffinity_np(::pthread_self(), sizeof(requested),
                                    &requested);
  if (status != 0) {
    error = std::string("pthread_setaffinity_np(") + thread_name + "," +
            cpu_set_text(requested) + "): " + std::strerror(status);
    return false;
  }
  cpu_set_t effective;
  CPU_ZERO(&effective);
  status = ::pthread_getaffinity_np(::pthread_self(), sizeof(effective),
                                    &effective);
  if (status != 0) {
    error = std::string("pthread_getaffinity_np(") + thread_name + "): " +
            std::strerror(status);
    return false;
  }
  for (int cpu = 0; cpu < CPU_SETSIZE; ++cpu) {
    if (CPU_ISSET(cpu, &requested) != CPU_ISSET(cpu, &effective)) {
      error = std::string("affinity verification mismatch for ") +
              thread_name + ": requested=" + cpu_set_text(requested) +
              " effective=" + cpu_set_text(effective);
      return false;
    }
  }

  static std::mutex log_mutex;
  {
    std::lock_guard<std::mutex> lock(log_mutex);
    std::cerr << "thread runtime role=" << thread_name
              << " tid=" << static_cast<long>(::syscall(SYS_gettid))
              << " profile=" << thread_affinity_profile_name(profile)
              << " requested=" << cpu_set_text(requested)
              << " effective=" << cpu_set_text(effective) << '\n';
  }
  error.clear();
  return true;
}

}  // namespace orbvi::usb::board
