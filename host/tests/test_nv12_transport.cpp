#include "orbvi_usb/protocol.hpp"
#include "orbvi_usb/image_group_queue.hpp"
#include "orbvi_4p_driver/core.hpp"
#include "orbvi_usb/board/wire_encoder.hpp"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <iostream>
using namespace orbvi::usb;
int main() {
  ImageDescriptor d;
  d.width=4; d.height=2; d.stride=6; d.data_size=18;
  d.pixel_format=static_cast<PixelFormat>(5);
  const std::vector<std::uint8_t> p{1,2,3,4,99,99,5,6,7,8,99,99,10,11,20,21,99,99};
  ros2::PreparedImage out; std::string error;
  assert(ros2::prepare_image(d,p.data(),p.size(),ros2::Rotation::deg90_cw,out,error));
  assert(out.width==2 && out.height==4 && out.step==2);
  assert((out.data==std::vector<std::uint8_t>{5,1,6,2,7,3,8,4,10,11,20,21}));
  assert(ros2::prepare_image(d,p.data(),p.size(),ros2::Rotation::deg180,out,error));
  assert((out.data==std::vector<std::uint8_t>{8,7,6,5,4,3,2,1,20,21,10,11}));
  assert(ros2::prepare_image(d,p.data(),p.size(),ros2::Rotation::deg270_cw,out,error));
  assert((out.data==std::vector<std::uint8_t>{4,8,3,7,2,6,1,5,20,21,10,11}));
  assert(ros2::prepare_image(d,p.data(),p.size(),ros2::Rotation::deg0,out,error));
  assert(out.step==6 && out.data==p);
  d.width=3; assert(!ros2::prepare_image(d,p.data(),p.size(),ros2::Rotation::deg0,out,error));
  d.width=4; d.height=3; assert(!ros2::prepare_image(d,p.data(),p.size(),ros2::Rotation::deg0,out,error));
  d.height=2; assert(!ros2::prepare_image(d,p.data(),p.size()-1,ros2::Rotation::deg0,out,error));
  board::SessionMetadata m;
  m.capabilities=board::kCapabilityImage | board::kCapabilityTimeMetadata;
  m.boot_id[0]=2; m.producer_start_monotonic_ns=100; m.camera_mask=1;
  m.image_payload_version=2; m.imu_payload_version=0;
  std::array<std::uint8_t,16> id{}; id[0]=9;
  board::WireEncoder encoder(id,m);
  const auto initial=encoder.initial_session();
  std::vector<std::uint8_t> decoded;
  assert(cobs_decode(initial.data(),initial.size()-1,decoded,kMaxV2DecodedRecordSize,error));
  SessionInfo session;
  assert(decode_session_payload(decoded.data()+kWireHeaderV2Size,decoded.size()-kWireHeaderV2Size,session,error));
  assert(session.image_payload_version==2);
  board::OwnedRawFrame f;
  f.width=4; f.height=2; f.stride=6; f.pixels=p; f.pixel_format=board::RawPixelFormat::nv12;
  f.sensor_timestamp_ns=1000; f.system_timestamp_ns=2000;
  f.exposure_duration_us=420; f.exposure_duration_valid=true;
  f.orientation=board::OwnedRawFrame::Orientation::rotate_90_cw;
  f.time_sync.clock_domain=TimestampClockDomain::board_monotonic;
  f.time_sync.raw_timestamp_ns=1000; f.time_sync.session_id=id;
  f.time_sync.sync_generation=7; f.time_sync.sync_age_ms=22;
  const auto record=encoder.image(f,42);
  assert(cobs_decode(record.data(),record.size()-1,decoded,kMaxV2DecodedRecordSize,error));
  MessageHeader header;
  assert(decode_header_v2(decoded.data(),decoded.size(),header,error));
  auto* payload=decoded.data()+kWireHeaderV2Size;
  const auto payload_size=decoded.size()-kWireHeaderV2Size;
  assert(crc32_iso_hdlc(payload,payload_size)==header.payload_crc32);
  assert(decode_image_descriptor(payload,payload_size,d,error));
  assert(d.payload_version==2 && image_descriptor_size(2)==144 && image_descriptor_size(1)==64 && image_descriptor_size(3)==0);
  assert(d.pixel_format==PixelFormat::nv12 && d.exposure_duration_us==420 && d.exposure_duration_valid);
  assert(d.time_sync.raw_timestamp_ns==1000 && d.time_sync.sync_generation==7 && d.time_sync.session_id==id);
  assert(d.system_timestamp_ns==2000 && d.sync_group_id==42);
  assert(d.orientation==ImageOrientation::rotate_90_cw);
  // Stored orientation is descriptive: a zero-rotation receiver must preserve
  // the board's actual dimensions and UV ordering, without rotating again.
  assert(ros2::prepare_image(d, payload+image_descriptor_size(2), d.data_size,
                            ros2::Rotation::deg0,out,error));
  assert(out.width==4 && out.height==2 && out.data==p);
  assert(crc32_iso_hdlc(payload+image_descriptor_size(d.payload_version),d.data_size)==d.data_crc32);
  Message image_message;
  image_message.header=header;
  image_message.payload.assign(payload,payload+payload_size);
  ImageGroupAssembler assembler(0,1);
  std::optional<ImageGroup> complete;
  assert(assembler.accept_image(Message(image_message),complete,error)==ImageGroupAcceptResult::complete);
  assert(complete && complete->complete());
  std::uint32_t bad_camera=99;
  assert(validate_image_group_data_crc(*complete,bad_camera));
  complete->frames[0].message.payload.back()^=1;
  assert(!validate_image_group_data_crc(*complete,bad_camera) && bad_camera==0);
  image_message.header.timestamp_ns++;
  assert(assembler.accept_image(Message(image_message),complete,error)==ImageGroupAcceptResult::rejected);
  image_message.header.timestamp_ns--;
  image_message.header.session_id.bytes[0]^=1;
  assert(assembler.accept_image(Message(image_message),complete,error)==ImageGroupAcceptResult::rejected);
  // Geometry must be rejected even after the descriptor CRC is repaired.
  const auto repair_crc=[&] { store_le32(payload+52,0); store_le32(payload+52,crc32_iso_hdlc(payload,image_descriptor_size(2))); };
  store_le32(payload+16,3); repair_crc();
  assert(!decode_image_descriptor(payload,payload_size,d,error));
  store_le32(payload+16,4); repair_crc();
  assert(!decode_image_descriptor(payload,payload_size-1,d,error));
  store_le32(payload+24,5); repair_crc();
  assert(!decode_image_descriptor(payload,payload_size,d,error));
  store_le32(payload+24,6); repair_crc();
  payload[136]^=1;
  assert(!decode_image_descriptor(payload,payload_size,d,error));
  payload[136]^=1;
  payload[image_descriptor_size(2)]^=1;
  assert(crc32_iso_hdlc(payload+image_descriptor_size(2),f.pixels.size())!=load_le32(payload+48));
  f.width=3;
  bool threw=false;
  try { encoder.image(f,42); } catch(const std::invalid_argument&) { threw=true; }
  assert(threw);
  std::cout << "NV12 geometry and wire passed\n";
}
