#pragma once

// Native Windows test shim: the processor still runs real std::thread workers.
// Linux thread naming and CPU-affinity behavior require Linux verification.
#ifndef _WIN32
#error This shim is only for the native Windows test harness.
#endif
#include <string>
namespace orbvi::usb::board {
enum class ThreadAffinityProfile { none, split8_tx1, split8_bridge01 };
enum class ProducerThreadRole {
  main_auxiliary, image_worker, usb_sender, image_coordinator
};
inline bool configure_current_thread(ThreadAffinityProfile,
    ProducerThreadRole, unsigned, const char*, std::string& error) {
  error.clear();
  return true;
}
}
