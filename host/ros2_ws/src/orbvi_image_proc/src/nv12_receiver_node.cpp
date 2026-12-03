#include "orbvi_image_proc/nv12_view.hpp"
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <orbvi_usb_msgs/msg/image_group.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <array>
#include <cstring>

namespace orbvi::image_proc {
using Group = orbvi_usb_msgs::msg::ImageGroup;
using Image = sensor_msgs::msg::Image;
class Nv12Receiver final : public rclcpp::Node {
 public:
  Nv12Receiver() : Node("orbvi_nv12_receiver") {
    const auto topic=declare_parameter<std::string>("input_topic","/orbvi/image_group");
    const auto depth=declare_parameter<int>("qos_depth",2);
    if(depth<1 || depth>64) throw std::invalid_argument("qos_depth must be in 1..64");
    mono_enabled_=declare_parameter<bool>("publish_mono",true);
    color_enabled_=declare_parameter<bool>("publish_color",true);
    auto qos=rclcpp::SensorDataQoS(); qos.keep_last(depth);
    for(std::size_t i=0;i<4;++i) {
      auto prefix="/orbvi/cam"+std::to_string(i);
      mono_[i]=create_publisher<Image>(prefix+"/image_mono",qos);
      color_[i]=create_publisher<Image>(prefix+"/image_color",qos);
    }
    subscription_=create_subscription<Group>(topic,qos,[this](Group::ConstSharedPtr group){ receive(std::move(group)); });
  }
 private:
  template<class Publisher>
  bool demanded(bool enabled,const Publisher& publisher) {
    return conversion_demand(enabled,publisher->get_subscription_count(),
                              publisher->get_intra_process_subscription_count());
  }
  Image output(const Group& group,std::size_t camera,const cv::Mat& pixels,const char* encoding) {
    Image result;
    result.header=group.frames[camera].header;
    result.width=pixels.cols; result.height=pixels.rows; result.encoding=encoding;
    result.step=pixels.cols*pixels.elemSize(); result.is_bigendian=false;
    result.data.resize(std::size_t(result.step)*result.height);
    for(int row=0;row<pixels.rows;++row)
      std::memcpy(result.data.data()+std::size_t(row)*result.step,pixels.ptr(row),result.step);
    return result;
  }
  void receive(Group::ConstSharedPtr group) {
    std::string error;
    if(!validate_nv12_group(*group,error)) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"rejected NV12 group: %s",error.c_str()); return;
    }
    for(std::size_t camera=0;camera<4;++camera) {
      const auto& frame=group->frames[camera];
      if(frame.header.stamp.sec!=group->header.stamp.sec ||
         frame.header.stamp.nanosec!=group->header.stamp.nanosec) {
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"rejected inconsistent group timestamps"); return;
      }
    }
    // Prepare all requested outputs before any DDS write, so a conversion error
    // cannot publish a partial group. No color conversion without demand.
    std::array<std::unique_ptr<Image>,4> mono, color;
    try {
      for(std::size_t camera=0;camera<4;++camera) {
        const bool make_mono=demanded(mono_enabled_,mono_[camera]);
        const bool make_color=demanded(color_enabled_,color_[camera]);
        if(!make_mono && !make_color) continue;
        auto view=checked_y_view(group,camera);
        cv::Mat y(view.height(),view.width(),CV_8UC1,
                  const_cast<std::uint8_t*>(view.data()),view.stride());
        if(make_mono) mono[camera]=std::make_unique<Image>(output(*group,camera,y,"mono8"));
        if(make_color) {
          const auto& frame=group->frames[camera];
          const auto uv_offset=std::size_t(frame.stride_y)*frame.height;
          cv::Mat uv(frame.height/2,frame.width/2,CV_8UC2,
                     const_cast<std::uint8_t*>(frame.data.data()+uv_offset),frame.stride_uv);
          cv::Mat bgr;
          cv::cvtColorTwoPlane(y,uv,bgr,cv::COLOR_YUV2BGR_NV12);
          color[camera]=std::make_unique<Image>(output(*group,camera,bgr,"bgr8"));
        }
      }
    } catch(const std::exception& e) {
      RCLCPP_WARN(get_logger(),"NV12 conversion failed: %s",e.what()); return;
    }
    for(std::size_t camera=0;camera<4;++camera) {
      if(mono[camera]) mono_[camera]->publish(std::move(mono[camera]));
      if(color[camera]) color_[camera]->publish(std::move(color[camera]));
    }
  }
  bool mono_enabled_=true,color_enabled_=true;
  rclcpp::Subscription<Group>::SharedPtr subscription_;
  std::array<rclcpp::Publisher<Image>::SharedPtr,4> mono_,color_;
};
}
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<orbvi::image_proc::Nv12Receiver>());
  rclcpp::shutdown();
}
