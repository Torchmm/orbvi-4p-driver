#include "orbvi_image_proc/bayer_conversion.hpp"

#include <opencv2/core/mat.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace orbvi::image_proc {
namespace {

using Image = sensor_msgs::msg::Image;

std::vector<std::string> default_topics(const std::string& suffix) {
  std::vector<std::string> topics;
  topics.reserve(4);
  for (unsigned camera = 0; camera < 4; ++camera) {
    topics.push_back("/orbvi/cam" + std::to_string(camera) + "/" + suffix);
  }
  return topics;
}

bool has_subscribers(const rclcpp::Publisher<Image>::SharedPtr& publisher) {
  return publisher &&
         (publisher->get_subscription_count() != 0U ||
          publisher->get_intra_process_subscription_count() != 0U);
}

Image make_image_message(const Image::_header_type& header,
                         const std::string& encoding,
                         const cv::Mat& pixels) {
  Image output;
  output.header = header;
  output.height = static_cast<std::uint32_t>(pixels.rows);
  output.width = static_cast<std::uint32_t>(pixels.cols);
  output.encoding = encoding;
  output.is_bigendian = false;
  output.step = static_cast<std::uint32_t>(
      static_cast<std::size_t>(pixels.cols) * pixels.elemSize());
  output.data.resize(static_cast<std::size_t>(output.step) * output.height);
  for (int row = 0; row < pixels.rows; ++row) {
    std::memcpy(output.data.data() + static_cast<std::size_t>(row) * output.step,
                pixels.ptr(row), output.step);
  }
  return output;
}

class BayerConverterNode final : public rclcpp::Node {
 public:
  BayerConverterNode() : Node("orbvi_bayer_converter") {
    const auto inputs = declare_parameter<std::vector<std::string>>(
        "input_topics", default_topics("image_raw"));
    const auto mono_outputs = declare_parameter<std::vector<std::string>>(
        "mono_topics", default_topics("image_mono"));
    const auto color_outputs = declare_parameter<std::vector<std::string>>(
        "color_topics", default_topics("image_color"));
    publish_mono_ = declare_parameter("publish_mono", true);
    publish_color_ = declare_parameter("publish_color", true);
    lazy_ = declare_parameter("lazy", true);
    const auto qos_depth = declare_parameter<std::int64_t>("qos_depth", 5);

    if (!publish_mono_ && !publish_color_) {
      throw std::invalid_argument(
          "at least one of publish_mono or publish_color must be true");
    }
    if (inputs.empty() || inputs.size() != mono_outputs.size() ||
        inputs.size() != color_outputs.size()) {
      throw std::invalid_argument(
          "input_topics, mono_topics and color_topics must have equal nonzero lengths");
    }
    if (qos_depth < 1 || qos_depth > 1000) {
      throw std::invalid_argument("qos_depth must be in 1..1000");
    }

    auto qos = rclcpp::SensorDataQoS();
    qos.keep_last(static_cast<std::size_t>(qos_depth));
    pipelines_.resize(inputs.size());
    for (std::size_t index = 0; index < inputs.size(); ++index) {
      auto& pipeline = pipelines_[index];
      pipeline.callback_group = create_callback_group(
          rclcpp::CallbackGroupType::MutuallyExclusive);
      if (publish_mono_) {
        pipeline.mono = create_publisher<Image>(mono_outputs[index], qos);
      }
      if (publish_color_) {
        pipeline.color = create_publisher<Image>(color_outputs[index], qos);
      }
      rclcpp::SubscriptionOptions options;
      options.callback_group = pipeline.callback_group;
      pipeline.input = create_subscription<Image>(
          inputs[index], qos,
          [this, index](Image::ConstSharedPtr message) {
            convert(index, std::move(message));
          },
          options);
      RCLCPP_INFO(get_logger(),
                  "camera %zu: %s -> mono=%s color=%s (lazy=%s)", index,
                  inputs[index].c_str(),
                  publish_mono_ ? mono_outputs[index].c_str() : "disabled",
                  publish_color_ ? color_outputs[index].c_str() : "disabled",
                  lazy_ ? "true" : "false");
    }
  }

 private:
  struct Pipeline {
    rclcpp::CallbackGroup::SharedPtr callback_group;
    rclcpp::Subscription<Image>::SharedPtr input;
    rclcpp::Publisher<Image>::SharedPtr mono;
    rclcpp::Publisher<Image>::SharedPtr color;
  };

  void convert(std::size_t index, Image::ConstSharedPtr message) {
    auto& pipeline = pipelines_.at(index);
    const bool make_mono = publish_mono_ &&
                           (!lazy_ || has_subscribers(pipeline.mono));
    const bool make_color = publish_color_ &&
                            (!lazy_ || has_subscribers(pipeline.color));
    if (!make_mono && !make_color) return;

    const auto required_step = static_cast<std::size_t>(message->width);
    const auto required_size = static_cast<std::size_t>(message->step) *
                               static_cast<std::size_t>(message->height);
    if (message->width < 2U || message->height < 2U ||
        message->step < required_step || message->data.size() < required_size) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "camera %zu rejected malformed image: %ux%u step=%u bytes=%zu",
          index, message->width, message->height, message->step,
          message->data.size());
      return;
    }

    cv::Mat source(static_cast<int>(message->height),
                   static_cast<int>(message->width), CV_8UC1,
                   const_cast<std::uint8_t*>(message->data.data()),
                   static_cast<std::size_t>(message->step));
    BayerConversionResult converted;
    std::string error;
    if (!convert_bayer8(source, message->encoding, make_mono, make_color,
                        converted, error)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "camera %zu conversion failed: %s", index,
                            error.c_str());
      return;
    }

    if (make_mono) {
      pipeline.mono->publish(make_image_message(
          message->header, sensor_msgs::image_encodings::MONO8,
          converted.mono));
    }
    if (make_color) {
      pipeline.color->publish(make_image_message(
          message->header, sensor_msgs::image_encodings::RGB8,
          converted.rgb));
    }
  }

  bool publish_mono_ = true;
  bool publish_color_ = true;
  bool lazy_ = true;
  std::vector<Pipeline> pipelines_;
};

}  // namespace
}  // namespace orbvi::image_proc

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<orbvi::image_proc::BayerConverterNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception& exception) {
    RCLCPP_FATAL(rclcpp::get_logger("orbvi_bayer_converter"), "%s",
                 exception.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
