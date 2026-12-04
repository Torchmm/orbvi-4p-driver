#include "orbvi_usb/board/device_parameter_store.hpp"
#include "orbvi_usb/protocol.hpp"
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#define CHECK(x) do { if (!(x)) throw std::runtime_error(#x); } while (false)
int main() {
  using namespace orbvi::usb;
  namespace fs = std::filesystem;
  const auto directory = fs::temp_directory_path() / ("orbvi-parameters-" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  fs::create_directory(directory);
  const auto path = directory / "parameters.bin";
  std::string error;
  DeviceParameters p, copy;
  std::uint32_t revision = 99;
  CHECK(!board::load_device_parameters(path, copy, revision, error));
  CHECK(revision == 99);
  p.trigger_hz = 15;
  CHECK(board::save_device_parameters(path, p, 7, error));
  CHECK(board::load_device_parameters(path, copy, revision, error));
  CHECK(copy.trigger_hz == 15 && revision == 7);
  // Existing on-board files have config v1 in the same 100-byte container.
  // Migration must retain other settings/revision and default to full size.
  std::vector<std::uint8_t> legacy(100);
  { std::ifstream input(path, std::ios::binary);
    CHECK(static_cast<bool>(input.read(reinterpret_cast<char*>(legacy.data()), legacy.size()))); }
  store_le32(legacy.data() + 16, 1); store_le32(legacy.data() + 28, 0);
  store_le32(legacy.data() + 96, crc32_iso_hdlc(legacy.data(), 96));
  { std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output.write(reinterpret_cast<const char*>(legacy.data()), legacy.size()); }
  CHECK(board::load_device_parameters(path, copy, revision, error));
  CHECK(copy.resolution_profile == 0 && copy.trigger_hz == 15 && revision == 7);
  p.trigger_hz = 20;
  p.resolution_profile = 4;
  CHECK(board::save_device_parameters(path, p, 8, error));
  CHECK(board::load_device_parameters(path, copy, revision, error));
  CHECK(copy.trigger_hz == 20 && revision == 8);
  CHECK(copy.resolution_profile == 4);
  p.trigger_hz = 31;
  CHECK(!board::save_device_parameters(path, p, 9, error));
  CHECK(board::load_device_parameters(path, copy, revision, error));
  CHECK(copy.trigger_hz == 20 && revision == 8);
  CHECK(!board::save_device_parameters(path / "child", copy, 9, error));
  { std::fstream file(path, std::ios::in | std::ios::out | std::ios::binary);
    file.seekp(23); file.put('\xff'); }
  CHECK(!board::load_device_parameters(path, copy, revision, error));
  CHECK(copy.trigger_hz == 20 && revision == 8);
  fs::resize_file(path, 2);
  CHECK(!board::load_device_parameters(path, copy, revision, error));
  fs::remove(path);
  fs::remove(directory);
  std::cout << "parameter persistence passed\n";
}
