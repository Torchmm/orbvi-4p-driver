#pragma once
#include "orbvi_usb/device_control.hpp"
#include <filesystem>

namespace orbvi::usb::board {
// Loads only a complete versioned, CRC-protected configuration. Failure leaves
// caller outputs untouched. Missing files are reported as failure too.
bool load_device_parameters(const std::filesystem::path&, DeviceParameters&,
                             std::uint32_t& revision, std::string& error);
// temp + file fsync + atomic replacement + directory fsync on Linux.
bool save_device_parameters(const std::filesystem::path&, const DeviceParameters&,
                             std::uint32_t revision, std::string& error);
}
