#include <orbvi_usb_msgs/msg/four_camera_group.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {

using Group = orbvi_usb_msgs::msg::FourCameraGroup;

class IntraBenchmark final : public rclcpp::Node {
 public:
  explicit IntraBenchmark(const rclcpp::NodeOptions& options)
      : Node("orbvi_four_camera_group_intra_benchmark", options) {
    const auto count = declare_parameter<std::int64_t>("count", 300);
    const auto rate_hz = declare_parameter<double>("rate_hz", 30.0);
    if (count <= 0 || rate_hz <= 0.0) {
      throw std::invalid_argument("count and rate_hz must be positive");
    }
    count_ = static_cast<std::uint64_t>(count);
    auto qos = rclcpp::QoS(rclcpp::KeepLast(2)).best_effort();
    publisher_ = create_publisher<Group>("/orbvi/intra_benchmark", qos);
    subscription_ = create_subscription<Group>(
        "/orbvi/intra_benchmark", qos,
        [this](Group::ConstSharedPtr message) {
          ++received_;
          if (have_sequence_ && message->group_sequence != last_sequence_ + 1U) {
            gaps_ += message->group_sequence > last_sequence_
                         ? message->group_sequence - last_sequence_ - 1U
                         : 1U;
          }
          have_sequence_ = true;
          last_sequence_ = message->group_sequence;
        });
    template_.session_id[0] = 1;
    template_.selected_time_source = Group::SELECTED_TIME_SOURCE_HOST_FALLBACK;
    for (std::size_t camera = 0; camera < template_.images.size(); ++camera) {
      auto& image = template_.images[camera];
      image.width = 1280;
      image.height = 1088;
      image.step = 1280;
      image.encoding = "bayer_grbg8";
      image.data.resize(1280U * 1088U, static_cast<std::uint8_t>(camera));
    }
    ready_after_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / rate_hz)),
        [this] { tick(); });
  }

 private:
  void tick() {
    const auto now_steady = std::chrono::steady_clock::now();
    if (now_steady < ready_after_) return;
    if (published_ >= count_) {
      if (received_ < published_ && now_steady < ready_after_ +
                                                   std::chrono::seconds(15)) {
        return;
      }
      const auto elapsed_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          last_publish_ - first_publish_).count();
      const auto hz = published_ > 1 && elapsed_ns > 0
                          ? static_cast<double>(published_ - 1U) * 1.0e9 /
                                elapsed_ns
                          : 0.0;
      std::cout << "mode=intra_process_zero_copy\n"
                << "published=" << published_ << "\n"
                << "received=" << received_ << "\n"
                << "sequence_gaps=" << gaps_ << "\n"
                << "effective_hz=" << hz << "\n"
                << "copy_publish_max_ms=" << max_publish_ns_ / 1.0e6
                << '\n';
      rclcpp::shutdown();
      return;
    }
    auto message = std::make_unique<Group>(template_);
    message->group_sequence = published_;
    message->header.stamp = now();
    for (std::size_t camera = 0; camera < message->images.size(); ++camera) {
      message->images[camera].header.stamp = message->header.stamp;
    }
    const auto start = std::chrono::steady_clock::now();
    publisher_->publish(std::move(message));
    const auto finish = std::chrono::steady_clock::now();
    const auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(
        finish - start).count();
    max_publish_ns_ = std::max(max_publish_ns_,
                               static_cast<std::uint64_t>(duration));
    if (published_ == 0) first_publish_ = finish;
    last_publish_ = finish;
    ++published_;
  }

  Group template_;
  std::uint64_t count_ = 0;
  std::uint64_t published_ = 0;
  std::uint64_t received_ = 0;
  std::uint64_t gaps_ = 0;
  std::uint64_t last_sequence_ = 0;
  std::uint64_t max_publish_ns_ = 0;
  bool have_sequence_ = false;
  std::chrono::steady_clock::time_point ready_after_{};
  std::chrono::steady_clock::time_point first_publish_{};
  std::chrono::steady_clock::time_point last_publish_{};
  rclcpp::Publisher<Group>::SharedPtr publisher_;
  rclcpp::Subscription<Group>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.use_intra_process_comms(true);
  rclcpp::spin(std::make_shared<IntraBenchmark>(options));
  return 0;
}
