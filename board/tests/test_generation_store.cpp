#include "orbvi_usb/board/generation_store.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace fs = std::filesystem;
namespace board = orbvi::usb::board;

int main() {
  std::array<char, 64> pattern{};
  std::strcpy(pattern.data(), "/tmp/orbvi-generation-test-XXXXXX");
  char* made = ::mkdtemp(pattern.data());
  assert(made != nullptr);
  const fs::path root(made);
  const fs::path counter = root / "producer.generation";

  // A pre-existing empty file is ambiguous (it may be crash damage), so the
  // allocator fails closed. Only a file atomically created by this call may
  // use the initial generation one.
  std::ofstream(counter).close();
  bool rejected_empty = false;
  try {
    (void)board::allocate_boot_generation(counter.string());
  } catch (const std::exception&) {
    rejected_empty = true;
  }
  assert(rejected_empty);
  fs::remove(counter);
  assert(board::allocate_boot_generation(counter.string()) == 1);
  assert(board::allocate_boot_generation(counter.string()) == 2);

  constexpr unsigned kThreads = 8;
  constexpr unsigned kPerThread = 4;
  std::mutex mutex;
  std::vector<std::uint64_t> allocated;
  std::exception_ptr failure;
  std::vector<std::thread> workers;
  for (unsigned thread = 0; thread < kThreads; ++thread) {
    workers.emplace_back([&] {
      try {
        for (unsigned attempt = 0; attempt < kPerThread; ++attempt) {
          const auto value =
              board::allocate_boot_generation(counter.string());
          std::lock_guard<std::mutex> lock(mutex);
          allocated.push_back(value);
        }
      } catch (...) {
        std::lock_guard<std::mutex> lock(mutex);
        if (!failure) failure = std::current_exception();
      }
    });
  }
  for (auto& worker : workers) worker.join();
  if (failure) std::rethrow_exception(failure);

  assert(allocated.size() == kThreads * kPerThread);
  std::sort(allocated.begin(), allocated.end());
  for (std::size_t index = 0; index < allocated.size(); ++index) {
    assert(allocated[index] == index + 3U);
  }
  std::ifstream saved(counter);
  std::uint64_t persisted = 0;
  saved >> persisted;
  assert(saved.good() || saved.eof());
  assert(persisted == 2U + kThreads * kPerThread);

  const fs::path target = root / "unrelated";
  const fs::path symlink = root / "symlink-generation";
  {
    std::ofstream output(target);
    output << "41\n";
  }
  fs::create_symlink(target, symlink);
  bool rejected_symlink = false;
  try {
    (void)board::allocate_boot_generation(symlink.string());
  } catch (const std::exception&) {
    rejected_symlink = true;
  }
  assert(rejected_symlink);
  std::ifstream unchanged(target);
  unchanged >> persisted;
  assert(persisted == 41);

  fs::remove_all(root);
  std::cout << "PASS: boot-scoped generation allocation is locked and persistent\n";
  return 0;
}
