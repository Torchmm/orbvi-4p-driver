#include "orbvi_usb/board/device_parameter_store.hpp"
#include "orbvi_usb/protocol.hpp"
#include <atomic>
#include <cerrno>
#include <cstring>
#include <fstream>
#include <stdexcept>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

namespace orbvi::usb::board {
namespace {
constexpr std::size_t kFileSize = 20 + kDeviceParametersSize;
std::vector<std::uint8_t> file_bytes(const DeviceParameters& p, std::uint32_t revision) {
  if (!revision) throw std::invalid_argument("parameter revision is zero");
  std::vector<std::uint8_t> bytes(16, 0);
  store_le32(bytes.data(), 0x4342524f); // ORBC
  store_le32(bytes.data() + 4, 1); store_le32(bytes.data() + 8, revision);
  store_le32(bytes.data() + 12, static_cast<std::uint32_t>(kDeviceParametersSize));
  const auto config = encode_device_parameters(p);
  bytes.insert(bytes.end(), config.begin(), config.end());
  const auto crc = crc32_iso_hdlc(bytes.data(), bytes.size());
  bytes.resize(bytes.size() + 4); store_le32(bytes.data() + bytes.size() - 4, crc);
  return bytes;
}
}
bool load_device_parameters(const std::filesystem::path& path, DeviceParameters& p,
                             std::uint32_t& revision, std::string& error) {
  try {
    std::ifstream input(path, std::ios::binary);
    std::array<std::uint8_t, kFileSize> bytes{};
    if (!input || !input.read(reinterpret_cast<char*>(bytes.data()), bytes.size()) ||
        input.peek() != std::char_traits<char>::eof())
      throw std::runtime_error("parameter file missing, truncated or oversized");
    const auto* b = bytes.data();
    if (load_le32(b) != 0x4342524f || load_le32(b + 4) != 1 || !load_le32(b + 8) ||
        load_le32(b + 12) != kDeviceParametersSize ||
        load_le32(b + kFileSize - 4) != crc32_iso_hdlc(b, kFileSize - 4))
      throw std::runtime_error("parameter file version/length/revision/CRC invalid");
    DeviceParameters candidate;
    if (!decode_device_parameters(b + 16, kDeviceParametersSize, candidate, error)) return false;
    p = candidate; revision = load_le32(b + 8); error.clear(); return true;
  } catch (const std::exception& e) { error = e.what(); return false; }
}
bool save_device_parameters(const std::filesystem::path& path, const DeviceParameters& p,
                             std::uint32_t revision, std::string& error) {
  namespace fs = std::filesystem;
  fs::path temporary;
  try {
    const auto bytes = file_bytes(p, revision); // Validate before touching storage.
    const auto parent = path.has_parent_path() ? path.parent_path() : fs::path(".");
    fs::create_directories(parent);
    static std::atomic<unsigned> serial{0};
#ifdef _WIN32
    temporary = path.wstring() + L".tmp." + std::to_wstring(GetCurrentProcessId()) +
                L"." + std::to_wstring(++serial);
    HANDLE handle = CreateFileW(temporary.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW,
                                FILE_ATTRIBUTE_NORMAL, nullptr);
    if (handle == INVALID_HANDLE_VALUE) throw std::runtime_error("cannot create parameter temporary file");
    DWORD written = 0;
    const bool ok = WriteFile(handle, bytes.data(), static_cast<DWORD>(bytes.size()), &written, nullptr) &&
                    written == bytes.size() && FlushFileBuffers(handle);
    CloseHandle(handle);
    if (!ok || !MoveFileExW(temporary.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
      throw std::runtime_error("cannot flush/replace parameter file");
#else
    temporary = path.string() + ".tmp." + std::to_string(::getpid()) + "." + std::to_string(++serial);
    const int fd = ::open(temporary.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
    if (fd < 0) throw std::runtime_error("cannot create parameter temporary file");
    std::size_t offset = 0;
    while (offset < bytes.size()) {
      const auto count = ::write(fd, bytes.data() + offset, bytes.size() - offset);
      if (count < 0 && errno == EINTR) continue;
      if (count <= 0) { ::close(fd); throw std::runtime_error("cannot write parameter file"); }
      offset += static_cast<std::size_t>(count);
    }
    const bool flushed = ::fsync(fd) == 0;
    const bool closed = ::close(fd) == 0;
    if (!flushed || !closed) throw std::runtime_error("cannot fsync parameter file");
    fs::rename(temporary, path);
    const int directory = ::open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (directory < 0) throw std::runtime_error("cannot open parameter directory for fsync");
    const bool durable = ::fsync(directory) == 0;
    ::close(directory);
    if (!durable) throw std::runtime_error("parameter replaced but directory fsync failed; durability uncertain");
#endif
    error.clear(); return true;
  } catch (const std::exception& e) {
    if (!temporary.empty()) { std::error_code ignored; fs::remove(temporary, ignored); }
    error = e.what(); return false;
  }
}
}
