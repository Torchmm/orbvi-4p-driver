#include <orbvi_usb_msgs/msg/four_camera_group.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

using Group = orbvi_usb_msgs::msg::FourCameraGroup;

class TestPublisher final : public rclcpp::Node {
 public:
  TestPublisher() : Node("orbvi_four_camera_group_test_publisher") {
    const auto topic = declare_parameter<std::string>(
        "topic", "/orbvi/four_camera_group");
    const auto reliability =
        declare_parameter<std::string>("reliability", "best_effort");
    const auto depth = declare_parameter<std::int64_t>("depth", 2);
    const auto count = declare_parameter<std::int64_t>("count", 300);
    const auto rate_hz = declare_parameter<double>("rate_hz", 30.0);
    const auto width = declare_parameter<std::int64_t>("width", 1280);
    const auto height = declare_parameter<std::int64_t>("height", 1088);
    const auto startup_delay_ms =
        declare_parameter<std::int64_t>("startup_delay_ms", 2000);
    const auto shutdown_delay_ms =
        declare_parameter<std::int64_t>("shutdown_delay_ms", 2000);
    if (topic.empty() || (reliability != "best_effort" &&
                          reliability != "reliable") ||
        depth <= 0 || depth > 64 || count <= 0 || rate_hz <= 0.0 ||
        width <= 0 || height <= 0 || width > 8192 || height > 8192 ||
        startup_delay_ms < 0 || startup_delay_ms > 30000 ||
        shutdown_delay_ms < 0 || shutdown_delay_ms > 30000) {
      throw std::invalid_argument("invalid test publisher parameter");
    }
    count_ = static_cast<std::uint64_t>(count);
    ready_after_ = std::chrono::steady_clock::now() +
                   std::chrono::milliseconds(startup_delay_ms);
    shutdown_delay_ = std::chrono::milliseconds(shutdown_delay_ms);
    auto qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<std::size_t>(depth)));
    if (reliability == "reliable") {
      qos.reliable();
    } else {
      qos.best_effort();
    }
    publisher_ = create_publisher<Group>(topic, qos);
    message_.header.frame_id = "orbvi_four_camera_group";
    message_.boot_id = 0x12345678U;
    message_.session_id[0] = 0xaa;
    message_.sync_state = Group::SYNC_STATE_PPS_LOCKED_SIMULATED;
    message_.clock_domain = Group::CLOCK_DOMAIN_BOARD_MONOTONIC_RAW;
    message_.device_time_source = Group::DEVICE_TIME_SOURCE_MCU;
    message_.selected_time_source =
        Group::SELECTED_TIME_SOURCE_HOST_FALLBACK;
    message_.absolute_time_valid = false;
    message_.sensor_time_mapping_valid = true;
    for (std::size_t camera = 0; camera < message_.images.size(); ++camera) {
      auto& image = message_.images[camera];
      image.header.frame_id = "orbvi_camera" + std::to_string(camera) +
                              "_optical_frame";
      image.width = static_cast<std::uint32_t>(width);
      image.height = static_cast<std::uint32_t>(height);
      image.encoding = "bayer_grbg8";
      image.step = static_cast<std::uint32_t>(width);
      image.data.resize(static_cast<std::size_t>(width * height),
                        static_cast<std::uint8_t>(camera));
    }
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / rate_hz)),
        [this] { publish_one(); });
  }

 private:
  void publish_one() {
    if (std::chrono::steady_clock::now() < ready_after_) return;
    if (published_ >= count_) {
      if (!finish_after_.has_value()) {
        finish_after_ = std::chrono::steady_clock::now() + shutdown_delay_;
        return;
      }
      if (std::chrono::steady_clock::now() < *finish_after_) return;
      const auto elapsed_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          last_publish_ - first_publish_).count();
      const double effective_hz = published_ > 1 && elapsed_ns > 0
                                      ? static_cast<double>(published_ - 1) *
                                            1.0e9 / elapsed_ns
                                      : 0.0;
      RCLCPP_INFO(get_logger(), "published=%llu",
                  static_cast<unsigned long long>(published_));
      RCLCPP_INFO(get_logger(), "effective_hz=%.3f publish_max_ms=%.3f",
                  effective_hz, publish_max_ns_ / 1.0e6);
      timer_->cancel();
      rclcpp::shutdown();
      return;
    }
    message_.group_sequence = published_;
    message_.header.stamp = now();
    for (std::size_t camera = 0; camera < message_.images.size(); ++camera) {
      message_.images[camera].header.stamp = message_.header.stamp;
      message_.raw_timestamp_ns[camera] =
          1000000000ULL + published_ * 33333333ULL;
    }
    const auto publish_start = std::chrono::steady_clock::now();
    publisher_->publish(message_);
    const auto publish_end = std::chrono::steady_clock::now();
    const auto publish_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        publish_end - publish_start).count();
    publish_max_ns_ = std::max(publish_max_ns_,
                               static_cast<std::uint64_t>(publish_ns));
    if (published_ == 0) first_publish_ = publish_end;
    last_publish_ = publish_end;
    ++published_;
  }

  Group message_;
  std::uint64_t count_ = 0;
  std::uint64_t published_ = 0;
  std::chrono::steady_clock::time_point ready_after_{};
  std::optional<std::chrono::steady_clock::time_point> finish_after_;
  std::chrono::milliseconds shutdown_delay_{2000};
  std::chrono::steady_clock::time_point first_publish_{};
  std::chrono::steady_clock::time_point last_publish_{};
  std::uint64_t publish_max_ns_ = 0;
  rclcpp::Publisher<Group>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<TestPublisher>());
  } catch (const std::exception& exception) {
    std::cerr << "four-camera group test publisher failed: "
              << exception.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  return 0;
}
