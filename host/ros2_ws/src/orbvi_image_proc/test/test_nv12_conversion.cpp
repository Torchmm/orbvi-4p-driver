#include "orbvi_image_proc/nv12_view.hpp"
#include <orbvi_usb_msgs/msg/image_group.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <gtest/gtest.h>
#include <memory>

namespace {
using Group=orbvi_usb_msgs::msg::ImageGroup;
std::shared_ptr<Group> fixture() {
  auto group=std::make_shared<Group>();
  for(unsigned camera=0;camera<4;++camera) {
    auto& frame=group->frames[camera];
    frame.camera_id=camera; frame.width=4; frame.height=4;
    frame.encoding="nv12"; frame.stride_y=6; frame.stride_uv=8;
    frame.data.assign(40,0xee); // Padding must never become active pixels.
    for(unsigned row=0;row<4;++row)
      for(unsigned col=0;col<4;++col) frame.data[row*6+col]=81;
    for(unsigned row=0;row<2;++row)
      for(unsigned col=0;col<4;col+=2) {
        frame.data[24+row*8+col]=90;
        frame.data[24+row*8+col+1]=240; // NV12 UV yields red.
      }
  }
  return group;
}
TEST(Nv12, SeparatePaddedPlaneStridesProduceBgrRed) {
  auto group=fixture();
  auto view=orbvi::image_proc::checked_y_view(std::shared_ptr<const Group>(group),0);
  cv::Mat y(view.height(),view.width(),CV_8UC1,
            const_cast<std::uint8_t*>(view.data()),view.stride());
  auto& frame=group->frames[0];
  cv::Mat uv(2,2,CV_8UC2,frame.data.data()+24,frame.stride_uv), bgr;
  cv::cvtColorTwoPlane(y,uv,bgr,cv::COLOR_YUV2BGR_NV12);
  ASSERT_EQ(bgr.rows,4); ASSERT_EQ(bgr.cols,4);
  for(int row=0;row<4;++row) for(int col=0;col<4;++col) {
    const auto pixel=bgr.at<cv::Vec3b>(row,col);
    EXPECT_LT(pixel[0],5); EXPECT_LT(pixel[1],5); EXPECT_GT(pixel[2],250);
    EXPECT_EQ(y.at<std::uint8_t>(row,col),81);
  }
}
TEST(Nv12, RejectEntireGroupBeforeExposingAnyPlane) {
  auto group=fixture(); group->frames[3].data.pop_back();
  EXPECT_THROW(orbvi::image_proc::checked_y_view(std::shared_ptr<const Group>(group),0),std::invalid_argument);
  group=fixture(); group->frames[2].camera_id=1;
  EXPECT_THROW(orbvi::image_proc::checked_y_view(std::shared_ptr<const Group>(group),0),std::invalid_argument);
}
TEST(Nv12, NoConversionDemandWithoutSubscribers) {
  EXPECT_FALSE(orbvi::image_proc::conversion_demand(true,0,0));
  EXPECT_FALSE(orbvi::image_proc::conversion_demand(false,1,1));
  EXPECT_TRUE(orbvi::image_proc::conversion_demand(true,0,1));
}
}
