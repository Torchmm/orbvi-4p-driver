#pragma once
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace orbvi::image_proc {
// Conservative allocation bounds, applied before constructing any plane view.
constexpr std::uint32_t kNv12MaxDimension = 16384;
constexpr std::uint32_t kNv12MaxStride = 65536;
constexpr std::uint64_t kNv12MaxFrameBytes = 128ULL * 1024 * 1024;
inline bool conversion_demand(bool enabled, std::size_t subscribers,
                              std::size_t intra_process_subscribers) noexcept {
  return enabled && (subscribers != 0 || intra_process_subscribers != 0);
}
template<class Frame>
bool validate_nv12_frame(const Frame& frame, std::string& error) {
  const auto bytes = std::uint64_t(frame.stride_y) * frame.height +
                     std::uint64_t(frame.stride_uv) * (frame.height / 2);
  if (frame.encoding != "nv12" || frame.width < 2 || frame.height < 2 ||
      (frame.width & 1U) || (frame.height & 1U) ||
      frame.width > kNv12MaxDimension || frame.height > kNv12MaxDimension ||
      frame.stride_y < frame.width || frame.stride_uv < frame.width ||
      frame.stride_y > kNv12MaxStride || frame.stride_uv > kNv12MaxStride ||
      bytes > kNv12MaxFrameBytes || bytes != frame.data.size()) {
    error = "invalid NV12 geometry, encoding, strides or plane size";
    return false;
  }
  return true;
}
template<class Group>
bool validate_nv12_group(const Group& group, std::string& error) {
  if (group.frames.size() != 4) { error="expected four frames"; return false; }
  for (std::size_t camera=0; camera<4; ++camera) {
    if (group.frames[camera].camera_id != camera) {
      error="camera IDs must be unique and ordered 0..3"; return false;
    }
    if (!validate_nv12_frame(group.frames[camera],error)) return false;
  }
  return true;
}
// A read-only plane view owns the complete DDS group. Copy this object into an
// asynchronous estimator job; never retain only data() beyond its lifetime.
template<class Group>
class OwnedYView {
 public:
  OwnedYView(std::shared_ptr<const Group> owner, std::size_t camera)
      : owner_(std::move(owner)), camera_(camera) {}
  const std::uint8_t* data() const { return frame().data.data(); }
  std::uint32_t width() const { return frame().width; }
  std::uint32_t height() const { return frame().height; }
  std::uint32_t stride() const { return frame().stride_y; }
  const std::shared_ptr<const Group>& owner() const { return owner_; }
 private:
  const auto& frame() const { return owner_->frames[camera_]; }
  std::shared_ptr<const Group> owner_;
  std::size_t camera_;
};
template<class Group>
OwnedYView<Group> checked_y_view(std::shared_ptr<const Group> owner,
                                std::size_t camera) {
  std::string error;
  if (!owner || camera>=4 || !validate_nv12_group(*owner,error))
    throw std::invalid_argument("invalid NV12 group: "+error);
  return OwnedYView<Group>(std::move(owner),camera);
}
} // namespace orbvi::image_proc
