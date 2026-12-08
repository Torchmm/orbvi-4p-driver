#include <gtest/gtest.h>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <atomic>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// Compile the node implementation into this test so publisher and subscribers
// can use rclcpp intra-process delivery. The production main is excluded by a
// target definition in CMake.
#include "../src/orbvi_usb_node.cpp"

#ifndef ORBVI_REAL_REPLAY_PATH
#define ORBVI_REAL_REPLAY_PATH ""
#endif

#ifndef ORBVI_REAL_CAM4_REPLAY_PATH
#define ORBVI_REAL_CAM4_REPLAY_PATH ""
#endif

namespace {

using namespace std::chrono_literals;

orbvi::usb::SessionId synthetic_session_id(std::uint8_t seed) {
  orbvi::usb::SessionId result;
  for (std::size_t index = 0; index < result.bytes.size(); ++index) {
    result.bytes[index] = static_cast<std::uint8_t>(seed + index);
  }
  return result;
}

std::vector<std::uint8_t> synthetic_session_payload(
    std::uint64_t generation, std::uint64_t start_monotonic_ns) {
  std::vector<std::uint8_t> payload(orbvi::usb::kSessionPayloadV1Size, 0);
  orbvi::usb::store_le32(payload.data(), 1);
  orbvi::usb::store_le32(payload.data() + 4,
                         orbvi::usb::kSessionCapabilityImu |
                             orbvi::usb::kSessionCapabilityPeriodicSession);
  orbvi::usb::store_le64(payload.data() + 8, generation);
  for (std::size_t index = 0; index < 16; ++index) {
    payload[16 + index] = static_cast<std::uint8_t>(0xa0U + index);
  }
  orbvi::usb::store_le64(payload.data() + 32, start_monotonic_ns);
  orbvi::usb::store_le32(payload.data() + 52,
                         orbvi::usb::kMaxPayloadSize);
  orbvi::usb::store_le32(payload.data() + 60, 1);
  return payload;
}

std::vector<std::uint8_t> synthetic_imu_payload() {
  std::vector<std::uint8_t> payload(orbvi::usb::kImuPayloadV1Size, 0);
  orbvi::usb::store_le32(payload.data(), 1);
  return payload;
}

void append_bytes(std::vector<std::uint8_t>& output,
                  const std::vector<std::uint8_t>& input) {
  output.insert(output.end(), input.begin(), input.end());
}

std::vector<std::uint8_t> synthetic_waiting_session(
    const orbvi::usb::SessionId& id, std::uint64_t generation,
    std::uint64_t start_monotonic_ns, std::size_t periodic_sessions) {
  const auto payload =
      synthetic_session_payload(generation, start_monotonic_ns);
  std::vector<std::uint8_t> output = orbvi::usb::encode_v2_record(
      orbvi::usb::MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0,
      start_monotonic_ns, id, payload, true);
  append_bytes(output, orbvi::usb::encode_v2_record(
                           orbvi::usb::MessageType::imu, 0, 1,
                           start_monotonic_ns + 1000, id,
                           synthetic_imu_payload()));
  for (std::size_t index = 0; index < periodic_sessions; ++index) {
    append_bytes(output, orbvi::usb::encode_v2_record(
                             orbvi::usb::MessageType::session, 0, index + 2,
                             start_monotonic_ns + 2000 + index, id, payload));
  }
  return output;
}

std::vector<std::uint8_t> synthetic_ready_session(
    const orbvi::usb::SessionId& id, std::uint64_t generation,
    std::uint64_t start_monotonic_ns, std::size_t imu_samples) {
  const auto payload =
      synthetic_session_payload(generation, start_monotonic_ns);
  std::vector<std::uint8_t> output = orbvi::usb::encode_v2_record(
      orbvi::usb::MessageType::session, orbvi::usb::kV2FlagSessionInitial, 0,
      start_monotonic_ns, id, payload, true);
  const auto imu = synthetic_imu_payload();
  for (std::size_t index = 0; index < imu_samples; ++index) {
    append_bytes(output, orbvi::usb::encode_v2_record(
                             orbvi::usb::MessageType::imu, 0, index + 1,
                             start_monotonic_ns + 1000 + index * 1000000, id,
                             imu));
  }
  return output;
}

class TemporaryReplay {
 public:
  TemporaryReplay(const std::string& label,
                  const std::vector<std::uint8_t>& bytes)
      : path_(std::filesystem::temp_directory_path() /
              ("orbvi-usb-" + label + "-" +
               std::to_string(std::chrono::steady_clock::now()
                                  .time_since_epoch()
                                  .count()) +
               ".x5us")) {
    std::ofstream output(path_, std::ios::binary | std::ios::trunc);
    if (!output.write(reinterpret_cast<const char*>(bytes.data()),
                      static_cast<std::streamsize>(bytes.size()))) {
      throw std::runtime_error("cannot write synthetic replay");
    }
  }

  ~TemporaryReplay() {
    std::error_code error;
    std::filesystem::remove(path_, error);
  }

  TemporaryReplay(const TemporaryReplay&) = delete;
  TemporaryReplay& operator=(const TemporaryReplay&) = delete;

  [[nodiscard]] std::string path() const { return path_.string(); }

 private:
  std::filesystem::path path_;
};


std::vector<std::uint8_t> synthetic_raw8_image(std::uint32_t camera,
                                             std::uint64_t timestamp) {
  using namespace orbvi::usb;
  std::vector<std::uint8_t> payload(kImageDescriptorV1Size+16,42);
  std::fill_n(payload.begin(),kImageDescriptorV1Size,0);
  store_le32(payload.data(),1); store_le32(payload.data()+4,camera);
  store_le32(payload.data()+8,1); store_le32(payload.data()+12,1);
  store_le32(payload.data()+16,4); store_le32(payload.data()+20,4);
  store_le32(payload.data()+24,4);
  store_le32(payload.data()+28,static_cast<std::uint32_t>(PixelFormat::raw8));
  store_le32(payload.data()+32,16); store_le32(payload.data()+36,kImageRequiredFlags);
  store_le64(payload.data()+40,timestamp);
  store_le32(payload.data()+48,crc32_iso_hdlc(payload.data()+kImageDescriptorV1Size,16));
  store_le32(payload.data()+56,static_cast<std::uint32_t>(ColorFilter::mono));
  store_le32(payload.data()+52,crc32_iso_hdlc(payload.data(),kImageDescriptorV1Size));
  return payload;
}

// Covers both session payload negotiation and legacy mapping with nonzero
// per-camera skew. The atomic group uses one selected stamp; originals survive.
void check_synthetic_image_session(std::uint32_t declared_image_version,
                                   bool expect_group) {
  using namespace orbvi::usb;
  const auto id=synthetic_session_id(0x51);
  auto session=synthetic_session_payload(1,1000000000ULL);
  store_le32(session.data()+4,kSessionCapabilityImage|kSessionCapabilityImu|
                                  kSessionCapabilityFourCameraFsync |
                                  (declared_image_version==2 ? kSessionCapabilityTimeMetadata : 0U));
  store_le64(session.data()+40,10000); // 10 us accepted capture skew
  store_le32(session.data()+48,0x0f);
  store_le32(session.data()+56,declared_image_version);
  auto wire=encode_v2_record(MessageType::session,kV2FlagSessionInitial,0,
                            1000000000ULL,id,session,true);
  for(unsigned i=0;i<40;++i)
    append_bytes(wire,encode_v2_record(MessageType::imu,0,i+1,
        1000001000ULL+i*1000000ULL,id,synthetic_imu_payload()));
  for(unsigned camera=0;camera<4;++camera) {
    const auto stamp=1040000000ULL+camera*1000ULL;
    append_bytes(wire,encode_v2_record(MessageType::image,0,41+camera,stamp,
                                      id,synthetic_raw8_image(camera,stamp)));
  }
  TemporaryReplay replay("image-negotiation",wire);
  int argc=1; char name[]="image_negotiation"; char* argv[]={name,nullptr};
  rclcpp::init(argc,argv);
  rclcpp::NodeOptions options; options.use_intra_process_comms(true);
  auto observer=std::make_shared<rclcpp::Node>("image_negotiation_observer",options);
  std::atomic<unsigned> groups{0},individuals{0};
  std::atomic<std::uint64_t> unsupported{0},received{0};
  std::atomic<bool> complete{false};
  std::mutex mutex;
  orbvi_usb_msgs::msg::ImageGroup evidence;
  auto sub=observer->create_subscription<orbvi_usb_msgs::msg::ImageGroup>(
      "/orbvi/image_group",rclcpp::SensorDataQoS(),
      [&](orbvi_usb_msgs::msg::ImageGroup::ConstSharedPtr message) {
        { std::lock_guard<std::mutex> lock(mutex); evidence=*message; }
        ++groups;
      });
  auto individual=observer->create_subscription<sensor_msgs::msg::Image>(
      "/orbvi/cam0/image_raw",rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::Image::ConstSharedPtr){++individuals;});
  auto diag=observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/orbvi/diagnostics",rclcpp::QoS(10).reliable(),
      [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        for(const auto& status:message->status) for(const auto& value:status.values) {
          if(status.name=="orbvi_4p_driver/replay" && value.key=="complete") complete=value.value=="1";
          if(status.name=="orbvi_4p_driver/x5us" && value.key=="unsupported_messages") unsupported=std::stoull(value.value);
          if(status.name=="orbvi_4p_driver/x5us" && value.key=="image_groups_received") received=std::stoull(value.value);
        }
      });
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{},3);
  executor.add_node(observer);
  std::thread spin([&]{executor.spin();});
  rclcpp::NodeOptions bridge_options; bridge_options.use_intra_process_comms(true);
  bridge_options.parameter_overrides({
      rclcpp::Parameter("transport.mode","replay"),
      rclcpp::Parameter("transport.replay_path",replay.path()),
      rclcpp::Parameter("time.selection_policy","legacy_monotonic_map"),
      rclcpp::Parameter("time.calibration_samples",32),
      rclcpp::Parameter("diagnostics.period_ms",100),
      rclcpp::Parameter("image_group.enabled",true),
      rclcpp::Parameter("cameras.publish_individual",false),
  });
  auto bridge=std::make_shared<orbvi::usb::ros2::OrbviUsbNode>(bridge_options);
  for (unsigned camera = 0; camera < 4; ++camera) {
    const auto prefix = "/orbvi/cam" + std::to_string(camera);
    EXPECT_EQ(bridge->count_publishers(prefix + "/image_raw"), 0U);
    EXPECT_EQ(bridge->count_publishers(prefix + "/camera_info"), 0U);
  }
  executor.add_node(bridge);
  const auto deadline=std::chrono::steady_clock::now()+3s;
  while(std::chrono::steady_clock::now()<deadline &&
        (!complete || (expect_group ? groups.load()==0 : unsupported.load()<4)))
    std::this_thread::sleep_for(10ms);
  const auto image_endpoints = bridge->get_publishers_info_by_topic("/orbvi/image_group");
  const auto imu_endpoints = bridge->get_publishers_info_by_topic("/orbvi/imu0");
  EXPECT_EQ(image_endpoints.size(), 1U);
  EXPECT_EQ(imu_endpoints.size(), 1U);
  if (!image_endpoints.empty()) {
    EXPECT_EQ(image_endpoints.front().qos_profile().get_rmw_qos_profile().reliability,
              RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  }
  if (!imu_endpoints.empty()) {
    EXPECT_EQ(imu_endpoints.front().qos_profile().get_rmw_qos_profile().reliability,
              RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  }
  executor.remove_node(bridge); bridge.reset(); executor.cancel(); spin.join();
  executor.remove_node(observer); observer.reset(); rclcpp::shutdown();
  EXPECT_TRUE(complete.load());
  EXPECT_EQ(individuals.load(),0U);
  if(expect_group) {
    ASSERT_EQ(groups.load(),1U);
    std::lock_guard<std::mutex> lock(mutex);
    for(unsigned camera=0;camera<4;++camera) {
      EXPECT_EQ(evidence.raw_timestamp_ns[camera],1040000000ULL+camera*1000ULL);
      EXPECT_EQ(evidence.frames[camera].header.stamp,evidence.header.stamp);
      EXPECT_EQ(evidence.frames[camera].data,std::vector<std::uint8_t>(16,42));
    }
  } else {
    EXPECT_EQ(groups.load(),0U);
    EXPECT_EQ(received.load(),0U);
    EXPECT_GE(unsupported.load(),4U);
  }
  (void)sub; (void)individual; (void)diag;
}
TEST(ReplayTopics, DeclaredV2SessionRejectsV1ImageDowngrade) {
  check_synthetic_image_session(2,false);
}
TEST(ReplayTopics, LegacyMappingPublishesAtomicGroupWithCaptureSkew) {
  check_synthetic_image_session(1,true);
}

TEST(ReplayTopics, RealBoardBytesReachTypedRosTopics) {
  const std::string capture = ORBVI_REAL_REPLAY_PATH;
  if (capture.empty()) GTEST_SKIP() << "real board replay artifact unavailable";

  int argc = 1;
  const char* program = "test_replay_topics";
  char* argv[] = {const_cast<char*>(program), nullptr};
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions observer_options;
  observer_options.use_intra_process_comms(true);
  auto observer = std::make_shared<rclcpp::Node>(
      "orbvi_4p_driver_replay_observer", observer_options);
  std::atomic<std::uint64_t> images{0};
  std::atomic<std::uint64_t> imus{0};
  std::atomic<std::uint64_t> diagnostics{0};
  std::atomic<std::uint64_t> diagnosed_imu_published{0};
  std::atomic<std::uint64_t> diagnosed_imu_queue_dropped{~0ULL};
  std::atomic<std::uint64_t> diagnosed_imu_mapping_dropped{~0ULL};
  std::atomic<std::uint64_t> diagnosed_image_queue_dropped{~0ULL};
  std::atomic<std::uint64_t> diagnosed_image_mapping_dropped{~0ULL};
  std::mutex evidence_mutex;
  std::string encoding;
  std::string image_frame;
  std::uint32_t width = 0;
  std::uint32_t height = 0;
  std::uint32_t step = 0;
  std::size_t image_bytes = 0;
  bool image_has_signal = false;
  std::int32_t image_stamp_sec = 0;
  double orientation_covariance = 0.0;
  bool imu_finite = false;
  bool replay_diagnostic = false;

  auto sensor_qos = rclcpp::SensorDataQoS();
  // The fixture intentionally replays faster than real time. Keep a bounded
  // but deep SensorDataQoS receive history so the test detects an actual
  // publication loss instead of cancelling with callbacks still queued.
  sensor_qos.keep_last(512);
  auto image_subscription = observer->create_subscription<sensor_msgs::msg::Image>(
      "/orbvi/cam0/image_raw", sensor_qos,
      [&](sensor_msgs::msg::Image::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(evidence_mutex);
        encoding = message->encoding;
        image_frame = message->header.frame_id;
        width = message->width;
        height = message->height;
        step = message->step;
        image_bytes = message->data.size();
        image_has_signal = std::any_of(
            message->data.begin(), message->data.end(),
            [](std::uint8_t byte) { return byte != 0; });
        image_stamp_sec = message->header.stamp.sec;
        ++images;
      });
  auto imu_subscription = observer->create_subscription<sensor_msgs::msg::Imu>(
      "/orbvi/imu0", rclcpp::QoS(sensor_qos).reliable(),
      [&](sensor_msgs::msg::Imu::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(evidence_mutex);
        orientation_covariance = message->orientation_covariance[0];
        imu_finite = std::isfinite(message->linear_acceleration.x) &&
                     std::isfinite(message->angular_velocity.x);
        ++imus;
      });
  auto diagnostic_subscription =
      observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/orbvi/diagnostics", rclcpp::QoS(10).reliable(),
          [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(evidence_mutex);
            for (const auto& status : message->status) {
              if (status.name == "orbvi_4p_driver/replay" &&
                  status.message.find("not a USB") != std::string::npos) {
                replay_diagnostic = true;
              }
              if (status.name == "orbvi_4p_driver/x5us") {
                for (const auto& value : status.values) {
                  try {
                    if (value.key == "imu_published") {
                      diagnosed_imu_published.store(std::stoull(value.value));
                    } else if (value.key == "imu_queue_dropped") {
                      diagnosed_imu_queue_dropped.store(
                          std::stoull(value.value));
                    } else if (value.key == "imu_mapping_dropped") {
                      diagnosed_imu_mapping_dropped.store(
                          std::stoull(value.value));
                    } else if (value.key == "image_groups_queue_dropped") {
                      diagnosed_image_queue_dropped.store(
                          std::stoull(value.value));
                    } else if (value.key ==
                               "image_groups_mapping_dropped") {
                      diagnosed_image_mapping_dropped.store(
                          std::stoull(value.value));
                    }
                  } catch (const std::exception&) {
                  }
                }
              }
            }
            ++diagnostics;
          });

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 4);
  executor.add_node(observer);
  std::thread spin_thread([&] { executor.spin(); });

  rclcpp::NodeOptions bridge_options;
  bridge_options.use_intra_process_comms(true);
  bridge_options.parameter_overrides({
      rclcpp::Parameter("time.selection_policy", "auto_device_or_host"),
      rclcpp::Parameter("transport.mode", "replay"),
      rclcpp::Parameter("transport.replay_path", capture),
      // 1 MiB every 5 ms is 209.7 MB/s: approximately the measured live
      // four-camera packed stream rate. With the production two-group queue,
      // the former single-worker two-pass transform deterministically dropped
      // groups during this replay.
      rclcpp::Parameter("transport.replay_chunk_bytes", 1048576),
      rclcpp::Parameter("transport.replay_chunk_delay_ms", 5),
      rclcpp::Parameter("time.calibration_samples", 32),
      rclcpp::Parameter("diagnostics.period_ms", 100),
      rclcpp::Parameter("queues.image_groups", 4),
      rclcpp::Parameter("queues.image_bytes", 67108864),
      rclcpp::Parameter("qos.sensor_depth", 512),
      rclcpp::Parameter("cameras.rotation_degrees",
                        std::vector<std::int64_t>{90, 90, 90, 90}),
  });
  auto bridge = std::make_shared<orbvi::usb::ros2::OrbviUsbNode>(
      bridge_options);
  executor.add_node(bridge);

  for (std::size_t camera = 0; camera < 4; ++camera) {
    EXPECT_EQ(bridge->count_publishers(
                  "/orbvi/cam" + std::to_string(camera) + "/image_raw"),
              1U);
    EXPECT_EQ(bridge->count_publishers(
                  "/orbvi/cam" + std::to_string(camera) + "/camera_info"),
              0U);
  }
  EXPECT_EQ(bridge->count_publishers("/orbvi/imu0"), 1U);
  EXPECT_EQ(bridge->count_publishers("/orbvi/diagnostics"), 1U);

  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (std::chrono::steady_clock::now() < deadline &&
         (images.load() < 4 || imus.load() < 247 ||
          diagnostics.load() == 0 || diagnosed_imu_published.load() < 247)) {
    std::this_thread::sleep_for(20ms);
  }

  executor.remove_node(bridge);
  bridge.reset();
  executor.cancel();
  spin_thread.join();
  executor.remove_node(observer);
  observer.reset();
  rclcpp::shutdown();

  EXPECT_EQ(images.load(), 4U);
  EXPECT_EQ(imus.load(), 247U);
  EXPECT_EQ(diagnosed_imu_published.load(), 247U);
  EXPECT_EQ(diagnosed_imu_queue_dropped.load(), 0U);
  EXPECT_EQ(diagnosed_imu_mapping_dropped.load(), 0U);
  EXPECT_EQ(diagnosed_image_queue_dropped.load(), 0U);
  EXPECT_EQ(diagnosed_image_mapping_dropped.load(), 0U);
  EXPECT_GT(diagnostics.load(), 0U);
  std::lock_guard<std::mutex> lock(evidence_mutex);
  EXPECT_EQ(encoding, "bayer_grbg16");
  EXPECT_EQ(image_frame, "orbvi_camera0_optical_frame");
  EXPECT_EQ(width, 1280U);
  EXPECT_EQ(height, 1088U);
  EXPECT_EQ(step, 2560U);
  EXPECT_EQ(image_bytes, 1280U * 1088U * 2U);
  EXPECT_TRUE(image_has_signal);
  EXPECT_GT(image_stamp_sec, 0);
  EXPECT_EQ(orientation_covariance, -1.0);
  EXPECT_TRUE(imu_finite);
  EXPECT_TRUE(replay_diagnostic);

  (void)image_subscription;
  (void)imu_subscription;
  (void)diagnostic_subscription;
}

TEST(ReplayTopics, RealFourCameraBoardBytesReachEveryTypedRosTopic) {
  const std::string capture = ORBVI_REAL_CAM4_REPLAY_PATH;
  if (capture.empty()) GTEST_SKIP() << "four-camera board replay artifact unavailable";

  int argc = 1;
  const char* program = "test_replay_topics_cam4";
  char* argv[] = {const_cast<char*>(program), nullptr};
  rclcpp::init(argc, argv);

  struct Evidence {
    std::array<std::uint64_t, 4> images{};
    std::array<bool, 4> image_layout_valid{{true, true, true, true}};
    std::array<bool, 4> image_frame_valid{{true, true, true, true}};
    std::array<bool, 4> image_stamp_valid{{true, true, true, true}};
    std::array<bool, 4> image_signal_seen{};
    std::uint64_t imus = 0;
    bool imu_orientation_unavailable = true;
    bool imu_finite = true;
    bool imu_stamp_valid = true;
    std::uint64_t diagnostics = 0;
    bool replay_diagnostic = false;
    bool replay_is_warn = false;
    bool replay_evidence_limit = false;
    bool replay_complete = false;
    bool usb_diagnostic_seen = false;
    std::uint64_t image_groups_received = 0;
    std::uint64_t image_groups_published = 0;
    std::uint64_t image_groups_crc_dropped = ~0ULL;
    std::uint64_t image_groups_queue_dropped = ~0ULL;
    std::uint64_t image_groups_stale_dropped = ~0ULL;
    std::uint64_t image_groups_mapping_dropped = ~0ULL;
    std::uint64_t image_groups_transform_dropped = ~0ULL;
    std::uint64_t image_prepare_worker_threads = 0;
    std::uint64_t image_prepare_batches = 0;
    std::uint64_t image_crc_worker_ns_total = 0;
    std::uint64_t image_transform_worker_ns_total = 0;
    std::uint64_t image_prepare_group_wall_ns_total = 0;
    std::uint64_t image_prepare_group_wall_ns_max = 0;
    std::uint64_t image_publish_group_wall_ns_total = 0;
    std::uint64_t image_pipeline_group_wall_ns_total = 0;
    std::uint64_t imu_received = 0;
    std::uint64_t imu_published = 0;
    std::uint64_t imu_queue_dropped = ~0ULL;
    std::uint64_t imu_stale_dropped = ~0ULL;
    std::uint64_t imu_mapping_dropped = ~0ULL;
    std::uint64_t imu_decode_dropped = ~0ULL;
    std::uint64_t unsupported_messages = ~0ULL;
    std::uint64_t parser_errors = ~0ULL;
  } evidence;
  std::mutex evidence_mutex;

  rclcpp::NodeOptions observer_options;
  observer_options.use_intra_process_comms(true);
  auto observer = std::make_shared<rclcpp::Node>(
      "orbvi_4p_driver_cam4_replay_observer", observer_options);
  auto sensor_qos = rclcpp::SensorDataQoS();
  // File replay is intentionally faster than sensor time.  The deep, bounded
  // history prevents the test harness itself from dropping the 1878 IMU
  // messages while retaining SensorDataQoS best-effort semantics.
  sensor_qos.keep_last(2048);

  std::array<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr, 4>
      image_subscriptions;
  for (std::size_t camera = 0; camera < 4; ++camera) {
    const std::string expected_frame =
        "orbvi_camera" + std::to_string(camera) + "_optical_frame";
    image_subscriptions[camera] =
        observer->create_subscription<sensor_msgs::msg::Image>(
            "/orbvi/cam" + std::to_string(camera) + "/image_raw", sensor_qos,
            [&, camera, expected_frame](
                sensor_msgs::msg::Image::ConstSharedPtr message) {
              const bool has_signal = std::any_of(
                  message->data.begin(), message->data.end(),
                  [](std::uint8_t byte) { return byte != 0; });
              std::lock_guard<std::mutex> lock(evidence_mutex);
              ++evidence.images[camera];
              evidence.image_layout_valid[camera] =
                  evidence.image_layout_valid[camera] &&
                  message->encoding == "bayer_grbg16" &&
                  message->width == 1280U && message->height == 1088U &&
                  message->step == 2560U &&
                  message->data.size() == 1280U * 1088U * 2U &&
                  message->is_bigendian == 0;
              evidence.image_frame_valid[camera] =
                  evidence.image_frame_valid[camera] &&
                  message->header.frame_id == expected_frame;
              evidence.image_stamp_valid[camera] =
                  evidence.image_stamp_valid[camera] &&
                  message->header.stamp.sec > 0;
              evidence.image_signal_seen[camera] =
                  evidence.image_signal_seen[camera] || has_signal;
            });

  }

  auto imu_subscription = observer->create_subscription<sensor_msgs::msg::Imu>(
      "/orbvi/imu0", rclcpp::QoS(sensor_qos).reliable(),
      [&](sensor_msgs::msg::Imu::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(evidence_mutex);
        ++evidence.imus;
        evidence.imu_orientation_unavailable =
            evidence.imu_orientation_unavailable &&
            message->orientation_covariance[0] == -1.0;
        evidence.imu_finite =
            evidence.imu_finite &&
            std::isfinite(message->linear_acceleration.x) &&
            std::isfinite(message->linear_acceleration.y) &&
            std::isfinite(message->linear_acceleration.z) &&
            std::isfinite(message->angular_velocity.x) &&
            std::isfinite(message->angular_velocity.y) &&
            std::isfinite(message->angular_velocity.z);
        evidence.imu_stamp_valid = evidence.imu_stamp_valid &&
                                   message->header.stamp.sec > 0 &&
                                   message->header.frame_id == "orbvi_imu_frame";
      });

  auto diagnostic_subscription =
      observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/orbvi/diagnostics", rclcpp::QoS(10).reliable(),
          [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
            std::lock_guard<std::mutex> lock(evidence_mutex);
            ++evidence.diagnostics;
            for (const auto& status : message->status) {
              if (status.name == "orbvi_4p_driver/usb") {
                evidence.usb_diagnostic_seen = true;
              } else if (status.name == "orbvi_4p_driver/replay") {
                evidence.replay_diagnostic =
                    evidence.replay_diagnostic ||
                    status.message.find("not a USB") != std::string::npos;
                evidence.replay_is_warn =
                    evidence.replay_is_warn ||
                    status.level == diagnostic_msgs::msg::DiagnosticStatus::WARN;
                for (const auto& value : status.values) {
                  if (value.key == "evidence_limit" &&
                      value.value.find("proves no USB") != std::string::npos) {
                    evidence.replay_evidence_limit = true;
                  } else if (value.key == "complete") {
                    evidence.replay_complete = value.value == "1";
                  }
                }
              } else if (status.name == "orbvi_4p_driver/x5us") {
                std::uint64_t malformed = 0;
                std::uint64_t checksums = 0;
                std::uint64_t sequences = 0;
                std::uint64_t sequence_gaps = 0;
                try {
                  for (const auto& value : status.values) {
                    const auto numeric = [&value] { return std::stoull(value.value); };
                    if (value.key == "image_groups_received") {
                      evidence.image_groups_received = numeric();
                    } else if (value.key == "image_groups_published") {
                      evidence.image_groups_published = numeric();
                    } else if (value.key == "image_groups_crc_dropped") {
                      evidence.image_groups_crc_dropped = numeric();
                    } else if (value.key == "image_groups_queue_dropped") {
                      evidence.image_groups_queue_dropped = numeric();
                    } else if (value.key == "image_groups_stale_dropped") {
                      evidence.image_groups_stale_dropped = numeric();
                    } else if (value.key == "image_groups_mapping_dropped") {
                      evidence.image_groups_mapping_dropped = numeric();
                    } else if (value.key == "image_groups_transform_dropped") {
                      evidence.image_groups_transform_dropped = numeric();
                    } else if (value.key == "image_prepare_worker_threads") {
                      evidence.image_prepare_worker_threads = numeric();
                    } else if (value.key == "image_prepare_batches") {
                      evidence.image_prepare_batches = numeric();
                    } else if (value.key == "image_crc_worker_ns_total") {
                      evidence.image_crc_worker_ns_total = numeric();
                    } else if (value.key == "image_transform_worker_ns_total") {
                      evidence.image_transform_worker_ns_total = numeric();
                    } else if (value.key ==
                               "image_prepare_group_wall_ns_total") {
                      evidence.image_prepare_group_wall_ns_total = numeric();
                    } else if (value.key ==
                               "image_prepare_group_wall_ns_max") {
                      evidence.image_prepare_group_wall_ns_max = numeric();
                    } else if (value.key ==
                               "image_publish_group_wall_ns_total") {
                      evidence.image_publish_group_wall_ns_total = numeric();
                    } else if (value.key ==
                               "image_pipeline_group_wall_ns_total") {
                      evidence.image_pipeline_group_wall_ns_total = numeric();
                    } else if (value.key == "imu_received") {
                      evidence.imu_received = numeric();
                    } else if (value.key == "imu_published") {
                      evidence.imu_published = numeric();
                    } else if (value.key == "imu_queue_dropped") {
                      evidence.imu_queue_dropped = numeric();
                    } else if (value.key == "imu_stale_dropped") {
                      evidence.imu_stale_dropped = numeric();
                    } else if (value.key == "imu_mapping_dropped") {
                      evidence.imu_mapping_dropped = numeric();
                    } else if (value.key == "imu_decode_dropped") {
                      evidence.imu_decode_dropped = numeric();
                    } else if (value.key == "unsupported_messages") {
                      evidence.unsupported_messages = numeric();
                    } else if (value.key == "parser_malformed_records") {
                      malformed = numeric();
                    } else if (value.key == "parser_checksum_errors") {
                      checksums = numeric();
                    } else if (value.key == "parser_sequence_errors") {
                      sequences = numeric();
                    } else if (value.key == "parser_sequence_gaps") {
                      sequence_gaps = numeric();
                    }
                  }
                  evidence.parser_errors =
                      malformed + checksums + sequences + sequence_gaps;
                } catch (const std::exception&) {
                  evidence.parser_errors = ~0ULL;
                }
              }
            }
          });

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 4);
  executor.add_node(observer);
  std::thread spin_thread([&] { executor.spin(); });

  rclcpp::NodeOptions bridge_options;
  bridge_options.use_intra_process_comms(true);
  bridge_options.parameter_overrides({
      rclcpp::Parameter("time.selection_policy", "auto_device_or_host"),
      rclcpp::Parameter("transport.mode", "replay"),
      rclcpp::Parameter("transport.replay_path", capture),
      rclcpp::Parameter("transport.replay_chunk_bytes", 131072),
      rclcpp::Parameter("transport.replay_chunk_delay_ms", 5),
      rclcpp::Parameter("time.calibration_samples", 32),
      rclcpp::Parameter("diagnostics.period_ms", 100),
      rclcpp::Parameter("queues.image_groups", 2),
      rclcpp::Parameter("queues.image_bytes", 33554432),
      rclcpp::Parameter("queues.imu_samples", 4096),
      rclcpp::Parameter("qos.sensor_depth", 2048),
      rclcpp::Parameter("cameras.rotation_degrees",
                        std::vector<std::int64_t>{90, 90, 90, 90}),
  });
  auto bridge = std::make_shared<orbvi::usb::ros2::OrbviUsbNode>(bridge_options);
  executor.add_node(bridge);

  const auto complete = [&] {
    std::lock_guard<std::mutex> lock(evidence_mutex);
    return std::all_of(evidence.images.begin(), evidence.images.end(),
                       [](std::uint64_t value) { return value >= 20; }) &&
           evidence.imus >= 1878 && evidence.replay_complete &&
           evidence.image_groups_published >= 20 &&
           evidence.imu_published >= 1878;
  };
  const auto deadline = std::chrono::steady_clock::now() + 20s;
  while (std::chrono::steady_clock::now() < deadline && !complete()) {
    std::this_thread::sleep_for(20ms);
  }

  executor.remove_node(bridge);
  bridge.reset();
  executor.cancel();
  spin_thread.join();
  executor.remove_node(observer);
  observer.reset();
  rclcpp::shutdown();

  std::lock_guard<std::mutex> lock(evidence_mutex);
  for (std::size_t camera = 0; camera < 4; ++camera) {
    EXPECT_EQ(evidence.images[camera], 20U) << "camera" << camera;
    EXPECT_TRUE(evidence.image_layout_valid[camera]) << "camera" << camera;
    EXPECT_TRUE(evidence.image_frame_valid[camera]) << "camera" << camera;
    EXPECT_TRUE(evidence.image_stamp_valid[camera]) << "camera" << camera;
    EXPECT_TRUE(evidence.image_signal_seen[camera]) << "camera" << camera;
  }
  EXPECT_EQ(evidence.imus, 1878U);
  EXPECT_TRUE(evidence.imu_orientation_unavailable);
  EXPECT_TRUE(evidence.imu_finite);
  EXPECT_TRUE(evidence.imu_stamp_valid);
  EXPECT_GT(evidence.diagnostics, 0U);
  EXPECT_TRUE(evidence.replay_diagnostic);
  EXPECT_TRUE(evidence.replay_is_warn);
  EXPECT_TRUE(evidence.replay_evidence_limit);
  EXPECT_TRUE(evidence.replay_complete);
  EXPECT_FALSE(evidence.usb_diagnostic_seen);
  EXPECT_EQ(evidence.image_groups_received, 20U);
  EXPECT_EQ(evidence.image_groups_published, 20U);
  EXPECT_EQ(evidence.image_groups_crc_dropped, 0U);
  EXPECT_EQ(evidence.image_groups_queue_dropped, 0U);
  EXPECT_EQ(evidence.image_groups_stale_dropped, 0U);
  EXPECT_EQ(evidence.image_groups_mapping_dropped, 0U);
  EXPECT_EQ(evidence.image_groups_transform_dropped, 0U);
  EXPECT_EQ(evidence.image_prepare_worker_threads, 4U);
  EXPECT_EQ(evidence.image_prepare_batches, 20U);
  EXPECT_GT(evidence.image_crc_worker_ns_total, 0U);
  EXPECT_GT(evidence.image_transform_worker_ns_total, 0U);
  EXPECT_GT(evidence.image_prepare_group_wall_ns_total, 0U);
  EXPECT_GT(evidence.image_prepare_group_wall_ns_max, 0U);
  EXPECT_GT(evidence.image_publish_group_wall_ns_total, 0U);
  EXPECT_GT(evidence.image_pipeline_group_wall_ns_total, 0U);
  EXPECT_EQ(evidence.imu_received, 1878U);
  EXPECT_EQ(evidence.imu_published, 1878U);
  EXPECT_EQ(evidence.imu_queue_dropped, 0U);
  EXPECT_EQ(evidence.imu_stale_dropped, 0U);
  EXPECT_EQ(evidence.imu_mapping_dropped, 0U);
  EXPECT_EQ(evidence.imu_decode_dropped, 0U);
  EXPECT_EQ(evidence.unsupported_messages, 0U);
  EXPECT_EQ(evidence.parser_errors, 0U);

  (void)image_subscriptions;
  (void)imu_subscription;
  (void)diagnostic_subscription;
}

TEST(ReplayTopics, MapperWarmupWaitIsCancelledByDestruction) {
  const auto session = synthetic_waiting_session(
      synthetic_session_id(0x21), 1, 1000000000ULL, 0);
  TemporaryReplay replay("mapper-destruction", session);

  int argc = 1;
  const char* program = "test_mapper_destruction";
  char* argv[] = {const_cast<char*>(program), nullptr};
  rclcpp::init(argc, argv);

  std::atomic<bool> waiting_work_observed{false};
  rclcpp::NodeOptions observer_options;
  observer_options.use_intra_process_comms(true);
  auto observer = std::make_shared<rclcpp::Node>(
      "mapper_destruction_observer", observer_options);
  auto diagnostic_subscription =
      observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/orbvi/diagnostics", rclcpp::QoS(10).reliable(),
          [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
            bool replay_complete = false;
            std::uint64_t received = 0;
            std::uint64_t published = ~0ULL;
            std::uint64_t queued = ~0ULL;
            std::uint64_t mapping_dropped = ~0ULL;
            for (const auto& status : message->status) {
              for (const auto& value : status.values) {
                try {
                  if (status.name == "orbvi_4p_driver/replay" &&
                      value.key == "complete") {
                    replay_complete = value.value == "1";
                  } else if (status.name == "orbvi_4p_driver/x5us" &&
                             value.key == "imu_received") {
                    received = std::stoull(value.value);
                  } else if (status.name == "orbvi_4p_driver/x5us" &&
                             value.key == "imu_published") {
                    published = std::stoull(value.value);
                  } else if (status.name == "orbvi_4p_driver/x5us" &&
                             value.key == "imu_queue_samples") {
                    queued = std::stoull(value.value);
                  } else if (status.name == "orbvi_4p_driver/x5us" &&
                             value.key == "imu_mapping_dropped") {
                    mapping_dropped = std::stoull(value.value);
                  }
                } catch (const std::exception&) {
                }
              }
            }
            if (replay_complete && received == 1 && published == 0 &&
                queued == 0 && mapping_dropped == 0) {
              waiting_work_observed.store(true);
            }
          });

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
  executor.add_node(observer);
  std::thread spin_thread([&] { executor.spin(); });

  rclcpp::NodeOptions bridge_options;
  bridge_options.use_intra_process_comms(true);
  bridge_options.parameter_overrides({
      rclcpp::Parameter("transport.mode", "replay"),
      rclcpp::Parameter("transport.replay_path", replay.path()),
      rclcpp::Parameter("time.selection_policy", "legacy_monotonic_map"),
      rclcpp::Parameter("time.calibration_samples", 32),
      rclcpp::Parameter("diagnostics.period_ms", 100),
  });
  auto bridge = std::make_shared<orbvi::usb::ros2::OrbviUsbNode>(bridge_options);
  executor.add_node(bridge);

  const auto evidence_deadline = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < evidence_deadline &&
         !waiting_work_observed.load()) {
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_TRUE(waiting_work_observed.load());

  executor.remove_node(bridge);
  const auto destruction_start = std::chrono::steady_clock::now();
  bridge.reset();
  const auto destruction_time =
      std::chrono::steady_clock::now() - destruction_start;
  EXPECT_LT(destruction_time, 1s);

  executor.cancel();
  spin_thread.join();
  executor.remove_node(observer);
  observer.reset();
  rclcpp::shutdown();
  (void)diagnostic_subscription;
}

TEST(ReplayTopics, SessionChangeWakesWarmupAndNextSessionPublishesAll) {
  const auto first = synthetic_waiting_session(
      synthetic_session_id(0x31), 1, 1000000000ULL, 64);
  const auto second = synthetic_ready_session(
      synthetic_session_id(0x71), 2, 2000000000ULL, 40);
  ASSERT_LE(second.size(), first.size());
  auto wire = first;
  append_bytes(wire, second);
  TemporaryReplay replay("mapper-session-change", wire);

  int argc = 1;
  const char* program = "test_mapper_session_change";
  char* argv[] = {const_cast<char*>(program), nullptr};
  rclcpp::init(argc, argv);

  std::atomic<std::uint64_t> imus{0};
  std::atomic<bool> complete{false};
  std::atomic<std::uint64_t> diagnosed_published{0};
  std::atomic<std::uint64_t> diagnosed_stale{0};
  std::atomic<std::uint64_t> diagnosed_mapping_dropped{~0ULL};
  rclcpp::NodeOptions observer_options;
  observer_options.use_intra_process_comms(true);
  auto observer = std::make_shared<rclcpp::Node>(
      "mapper_session_observer", observer_options);
  auto sensor_qos = rclcpp::SensorDataQoS();
  sensor_qos.keep_last(128);
  auto imu_subscription = observer->create_subscription<sensor_msgs::msg::Imu>(
      "/orbvi/imu0", rclcpp::QoS(sensor_qos).reliable(),
      [&](sensor_msgs::msg::Imu::ConstSharedPtr) { ++imus; });
  auto diagnostic_subscription =
      observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/orbvi/diagnostics", rclcpp::QoS(10).reliable(),
          [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
            for (const auto& status : message->status) {
              for (const auto& value : status.values) {
                try {
                  if (status.name == "orbvi_4p_driver/replay" &&
                      value.key == "complete") {
                    complete.store(value.value == "1");
                  } else if (status.name == "orbvi_4p_driver/x5us" &&
                             value.key == "imu_published") {
                    diagnosed_published.store(std::stoull(value.value));
                  } else if (status.name == "orbvi_4p_driver/x5us" &&
                             value.key == "imu_stale_dropped") {
                    diagnosed_stale.store(std::stoull(value.value));
                  } else if (status.name == "orbvi_4p_driver/x5us" &&
                             value.key == "imu_mapping_dropped") {
                    diagnosed_mapping_dropped.store(
                        std::stoull(value.value));
                  }
                } catch (const std::exception&) {
                }
              }
            }
          });

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 3);
  executor.add_node(observer);
  std::thread spin_thread([&] { executor.spin(); });

  rclcpp::NodeOptions bridge_options;
  bridge_options.use_intra_process_comms(true);
  bridge_options.parameter_overrides({
      rclcpp::Parameter("transport.mode", "replay"),
      rclcpp::Parameter("transport.replay_path", replay.path()),
      rclcpp::Parameter("transport.replay_chunk_bytes",
                        static_cast<std::int64_t>(first.size())),
      rclcpp::Parameter("transport.replay_chunk_delay_ms", 1000),
      rclcpp::Parameter("time.selection_policy", "legacy_monotonic_map"),
      rclcpp::Parameter("time.calibration_samples", 32),
      rclcpp::Parameter("diagnostics.period_ms", 100),
      rclcpp::Parameter("queues.imu_samples", 128),
      rclcpp::Parameter("qos.sensor_depth", 128),
  });
  auto bridge = std::make_shared<orbvi::usb::ros2::OrbviUsbNode>(bridge_options);
  executor.add_node(bridge);

  const auto deadline = std::chrono::steady_clock::now() + 6s;
  while (std::chrono::steady_clock::now() < deadline &&
         (!complete.load() || diagnosed_published.load() < 40 ||
          imus.load() < 40)) {
    std::this_thread::sleep_for(10ms);
  }

  executor.remove_node(bridge);
  bridge.reset();
  executor.cancel();
  spin_thread.join();
  executor.remove_node(observer);
  observer.reset();
  rclcpp::shutdown();

  EXPECT_TRUE(complete.load());
  EXPECT_EQ(imus.load(), 40U);
  EXPECT_EQ(diagnosed_published.load(), 40U);
  EXPECT_GE(diagnosed_stale.load(), 1U);
  EXPECT_EQ(diagnosed_mapping_dropped.load(), 0U);
  (void)imu_subscription;
  (void)diagnostic_subscription;
}

// Strict-mode integration checks are registered but require ROS 2 to execute.
TEST(ReplayTopics, StrictPolicyRejectsLegacyImuWithoutHostFallback) {
  TemporaryReplay replay("strict-no-fallback", synthetic_ready_session(
      synthetic_session_id(0x63), 1, 1000000000ULL, 40));
  int argc = 1; char name[] = "strict_no_fallback"; char* argv[] = {name, nullptr};
  rclcpp::init(argc, argv);
  auto observer = std::make_shared<rclcpp::Node>("strict_no_fallback_observer");
  std::atomic<unsigned> imus{0};
  std::atomic<std::uint64_t> rejected{0};
  std::atomic<bool> complete{false};
  auto imu_sub = observer->create_subscription<sensor_msgs::msg::Imu>(
      "/orbvi/imu0", rclcpp::SensorDataQoS().reliable(),
      [&](sensor_msgs::msg::Imu::ConstSharedPtr) { ++imus; });
  auto diag_sub = observer->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/orbvi/diagnostics", 10,
      [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr message) {
        for (const auto& status : message->status) {
          for (const auto& value : status.values) {
            if (status.name == "orbvi_4p_driver/timestamp_selection" && value.key == "strict_rejected")
              rejected.store(std::stoull(value.value));
            if (status.name == "orbvi_4p_driver/replay" && value.key == "complete")
              complete.store(value.value == "1");
          }
        }
      });
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      rclcpp::Parameter("time.selection_policy", "require_device_sync"),
      rclcpp::Parameter("transport.mode", "replay"),
      rclcpp::Parameter("transport.replay_path", replay.path()),
      rclcpp::Parameter("diagnostics.period_ms", 100)});
  auto bridge = std::make_shared<orbvi::usb::ros2::OrbviUsbNode>(options);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer); executor.add_node(bridge);
  const auto deadline = std::chrono::steady_clock::now() + 4s;
  while (std::chrono::steady_clock::now() < deadline &&
         (!complete.load() || rejected.load() != 40)) {
    executor.spin_some(); std::this_thread::sleep_for(10ms);
  }
  EXPECT_TRUE(complete.load()); EXPECT_EQ(rejected.load(), 40U);
  EXPECT_EQ(imus.load(), 0U);
  executor.remove_node(bridge); bridge.reset();
  executor.remove_node(observer); observer.reset();
  rclcpp::shutdown();
  (void)imu_sub; (void)diag_sub;
}

TEST(ReplayTopics, DefaultPolicyRejectsSimulationClockAtStartup) {
  int argc = 1; char name[] = "strict_sim_rejection"; char* argv[] = {name, nullptr};
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  EXPECT_THROW(std::make_shared<orbvi::usb::ros2::OrbviUsbNode>(options), std::invalid_argument);
  rclcpp::shutdown();
}

}  // namespace

