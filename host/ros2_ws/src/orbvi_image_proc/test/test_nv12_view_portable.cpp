#include "orbvi_image_proc/nv12_view.hpp"
#include <array>
#include <cassert>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
struct Frame { unsigned camera_id=0,width=4,height=2,stride_y=6,stride_uv=8; std::string encoding="nv12"; std::vector<std::uint8_t> data=std::vector<std::uint8_t>(20,128); };
struct Group { std::array<Frame,4> frames; };
int main() {
  using namespace orbvi::image_proc;
  auto group=std::make_shared<Group>();
  for(unsigned i=0;i<4;++i) group->frames[i].camera_id=i;
  std::string error;
  assert(validate_nv12_group(*group,error));
  auto view=checked_y_view(std::shared_ptr<const Group>(group),2);
  assert(view.data()==group->frames[2].data.data() && view.stride()==6);
  std::weak_ptr<Group> weak=group; group.reset(); assert(!weak.expired());
  assert(view.width()==4 && view.height()==2);
  auto bad=std::make_shared<Group>();
  for(unsigned i=0;i<4;++i) bad->frames[i].camera_id=i;
  bad->frames[3].data.resize(19); assert(!validate_nv12_group(*bad,error));
  bad->frames[3].data.resize(20); bad->frames[3].camera_id=2; assert(!validate_nv12_group(*bad,error));
  bad->frames[3].camera_id=3; bad->frames[0].width=3; assert(!validate_nv12_group(*bad,error));
  bad->frames[0].width=4; bad->frames[1].stride_uv=3; assert(!validate_nv12_group(*bad,error));
  bad->frames[1].stride_uv=8; bad->frames[0].height=0xffffffffU; assert(!validate_nv12_group(*bad,error));
  assert(!conversion_demand(false,0,0)); assert(conversion_demand(true,0,1));
  return 0;
}
