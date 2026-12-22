// 손에 든 RealSense 하나로 SLAM: 시뮬레이터와 같은 엔진 (engine/) 에 장치를 넣는다. 장치를 만드는 것은 main.cpp (실기) · real_app_test.cpp (가짜 카메라).
//   켜면 카메라만 보여 주며 기다린다. 서비스 handheld/start (웹 Viz "테스트" 패널의 시작) → 5 초 세고 그 자리에서 SLAM 과 기록을 새로 시작, handheld/stop (끝) → 기록을 닫는다 (지도는 남는다).
//   기록 (--records 폴더 / 시각.mcap) 에는 원본 깊이 · 색 영상, 렌즈 값, 폰의 IMU, 구름, 빌드 · 설정이 담긴다 → --replay 가 원본에서 구름부터 다시 만든다. 상태는 토픽 handheld/session (JSON, latched)
#include "real_app.hpp"

#include <signal.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <filesystem>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "build_info.hpp"
#include "camera_calibration_json.hpp"
#include "engine/engine.hpp"
#include "engine/engine_options_json.hpp"
#include "floor_pose.hpp"
#include "phone_align_collector.hpp"
#include "iphone_srf/nodes/sensor_stream/sensor_stream_node.hpp"
#include "realsense_srf/realsense_camera.hpp"
#include "srf/bag/mcap.hpp"
#include "srf/bag/recorder.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
constexpr const char* kPhoneTopic = "imu/data";  // SensorStreamNode 의 기본 이름
constexpr const char* kDiagnosticsTopic = "diagnostics";
constexpr const char* kOdomTopic = "odom";
constexpr const char* kPhoneAlignTopic = "handheld/phone_align";
constexpr double kAlignTime = 60.0;    // s: SLAM 을 시작하고 이만큼 안에 돌린다. 넘으면 그때까지의 답으로 끝낸다 (걷기 내내 모으지 않는다)
constexpr double kAlignTurned = 150.0; // 도: 한 축을 ±25° 로 세 번 돌리면 300
constexpr double kCountdown = 5.0;  // s: 누르고 카메라를 들 시간

struct DepthFov {
  double h = 0.0, v = 0.0;  // 도
};
double fov_deg(int pixels, double focal) { return 2.0 * std::atan(pixels / 2.0 / focal) * 180.0 / std::numbers::pi; }

std::string degrees(double radians) {
  char text[16];
  std::snprintf(text, sizeof(text), "%.0f°", radians * 180.0 / std::numbers::pi);
  return text;
}

// 설정 파일과 그것이 가리키는 yaml (목록 · extends) 의 전문: 경로 → 글
void add_configs(const std::filesystem::path& path, srf_engine::Json& out) {
  if (out.contains(path.string())) return;
  std::ifstream in(path);
  if (!in) return;
  std::stringstream text;
  text << in.rdbuf();
  out[path.string()] = text.str();
  static const std::regex yaml(R"(^[^#]*:\s*([^\s#]+\.yaml))");
  for (std::string line; std::getline(text, line);)
    if (std::smatch found; std::regex_search(line, found, yaml)) add_configs((path.parent_path() / found[1].str()).lexically_normal(), out);
}

// --replay 의 카메라: 렌즈 값만 준다. 영상은 기록의 것을 영상 토픽으로 낸다 (RealSenseNode 는 그 토픽으로 구름을 만든다)
class RecordedCamera final : public realsense_srf::RealSenseCamera {
 public:
  explicit RecordedCamera(realsense_srf::CameraCalibration calibration) : calibration_(std::move(calibration)) {}
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_color() override { return std::nullopt; }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_depth() override { return std::nullopt; }
  [[nodiscard]] realsense_srf::RealSenseStats stats() const override { return {}; }
  [[nodiscard]] std::optional<realsense_srf::CameraCalibration> calibration() const override { return calibration_; }

 private:
  realsense_srf::CameraCalibration calibration_;
};

// 폰이 묶인 각도 (phone_align.hpp) 의 지금 답 → 화면 · 기록의 토픽 handheld/phone_align (JSON, latched). TF 로는 내지 않는다.
//   state: turning (돌리는 중) | found | failed
srf_engine::Json phone_align_json(const rgbd_slam::PhoneAlignment& a, double seconds) {
  using srf_engine::Json;
  const auto& turned = a.turned_axes_deg;
  const bool all = std::all_of(turned.begin(), turned.end(), [](double t) { return t >= kAlignTurned; });
  const bool found = a.doubt.empty() && (all || seconds >= kAlignTime);
  auto json = Json::object();
  json["state"] = found ? "found" : seconds >= kAlignTime ? "failed" : "turning";
  json["turned"] = Json::object();
  json["turned"]["yaw"] = std::round(turned[2]), json["turned"]["pitch"] = std::round(turned[1]), json["turned"]["roll"] = std::round(turned[0]);
  json["enough"] = kAlignTurned;
  char text[96];
  std::snprintf(text, sizeof(text), "각도 찾음 ✓ (오차 %.1f°, %.0f ms)", std::max(a.sigma_deg, a.spread_deg), 1e3 * a.phone_late);
  json["text"] = found ? std::string(text) : all || seconds >= kAlignTime ? a.doubt : std::string();
  if (a.used == 0) return json;
  const auto& q = a.base_from_phone;
  const auto rpy = srf_engine::math::to_rpy(q);
  json["base_from_phone"] = Json::object();  // base_link → imu_link
  json["base_from_phone"]["x"] = q.x, json["base_from_phone"]["y"] = q.y, json["base_from_phone"]["z"] = q.z, json["base_from_phone"]["w"] = q.w;
  json["rpy"] = Json::array();
  for (const double angle : {rpy.roll, rpy.pitch, rpy.yaw}) json["rpy"].push(angle);
  json["phone_late"] = a.phone_late, json["sigma_deg"] = a.sigma_deg, json["spread_deg"] = a.spread_deg, json["residual"] = a.residual;
  return json;
}

// 웹 Viz 의 시작 · 끝을 받고, 지금 보이는 바닥을 재 둔다
class SessionNode final : public srf_engine::Node {
 public:
  SessionNode(srf_engine::Context& context, const std::string& depth_topic, const std::string& cloud_topic) : Node(context, "handheld_session") {
    using namespace srf_engine;
    subscribe<msgs::PointCloud2>(cloud_topic, [this](const msgs::PointCloud2& cloud) {
      ++clouds_;
      if (!keep_cloud_) return;
      std::lock_guard<std::mutex> lock(mutex_);
      made_.push_back(cloud);
      if (made_.size() > 8) made_.pop_front();  // 기록된 구름은 다음 깊이 장보다 늦게 오기도 한다
    }, QOS_SENSOR_DATA);
    subscribe<msgs::PoseStamped>("icp_odometry/leveled", [this](const msgs::PoseStamped& m) {
      const auto& q = m.pose.orientation;
      report("running", "SLAM 중 · 바닥을 봤다: 지도를 " + degrees(std::acos(std::clamp(1.0 - 2.0 * (q.x * q.x + q.y * q.y), -1.0, 1.0))) + " 바로 세우고 새로 시작한다");
    });
    subscribe<msgs::Odometry>(kOdomTopic, [this](const msgs::Odometry&) { ++odoms_; }, QOS_SENSOR_DATA);
    subscribe<msgs::Imu>(kPhoneTopic, [this](const msgs::Imu&) { ++imus_; }, QOS_SENSOR_DATA);
    create_service<msgs::TriggerRequest, msgs::TriggerResponse>("handheld/start", [this](const msgs::TriggerRequest&) {
      start_ = true;
      return msgs::TriggerResponse{true, "5 초 뒤 시작"};
    });
    create_service<msgs::TriggerRequest, msgs::TriggerResponse>("handheld/stop", [this](const msgs::TriggerRequest&) {
      stop_ = true;
      return msgs::TriggerResponse{true, "끝"};
    });
    subscribe<msgs::Image>(depth_topic, [this](const msgs::Image& image) {
      if (image.encoding != "16UC1" || !measuring_ || ++images_ % 5 != 0) return;
      std::vector<std::uint16_t> depth(image.data.size() / 2);
      std::memcpy(depth.data(), image.data.data(), depth.size() * 2);
      std::unique_lock<std::mutex> lock(mutex_);
      const auto fov = fov_;
      lock.unlock();
      const auto now_seen = rgbd_slam::measure_floor(depth, static_cast<int>(image.width), static_cast<int>(image.height), fov.h, fov.v);
      lock.lock();
      if (now_seen) floor_ = now_seen, floor_at_ = now();
    }, QOS_SENSOR_DATA);
  }
  ~SessionNode() override { shutdown(); }
  // 1 초마다: 카메라 · 구름 · ICP 가 실제로 내는 초당 장수 — 돌기를 놓치는 첫째 까닭이 느린 장수다. 기록 중이면 쌓인 크기와 버린 수도
  void report_rates(std::uint64_t camera_frames, double seconds, const std::optional<srf::bag::Recorder::Stats>& record) {
    const auto rate = [seconds](std::uint64_t now, std::uint64_t& last) {
      const double r = static_cast<double>(now - std::min(last, now)) / seconds;
      last = now;
      return std::round(r);
    };
    auto json = srf_engine::Json::object();
    json["camera"] = rate(camera_frames, last_[0]), json["cloud"] = rate(clouds_, last_[1]), json["icp"] = rate(odoms_, last_[2]);
    if (phone_) json["phone"] = rate(imus_, last_[3]);
    if (record) {
      json["record_mb"] = std::round(static_cast<double>(record->bytes) * 1e-6), json["record_dropped"] = static_cast<std::int64_t>(record->dropped);
      json["record_mb_s"] = std::round(static_cast<double>(record->bytes - std::min(recorded_, record->bytes)) * 1e-6 / seconds);
      recorded_ = record->bytes;
    }
    publish("handheld/rates", srf_engine::msgs::String{json.dump()}, srf_engine::QOS_DEFAULT);
    if (++reports_ % 5 == 0) std::printf("[rgbd_slam_real] fps %s\n", json.dump().c_str()), std::fflush(stdout);
  }
  bool take_start() { return start_.exchange(false); }
  bool take_stop() { return stop_.exchange(false); }
  void measure(bool on) { measuring_ = on; }
  void expect_phone() { phone_ = true; }
  void set_fov(const DepthFov& fov) {
    std::lock_guard<std::mutex> lock(mutex_);
    fov_ = fov;
  }
  // --replay: 원본에서 만든 구름이 나왔는지 (stamp) · 기록된 구름과 같은지
  void keep_cloud() { keep_cloud_ = true; }
  // --replay: 엔진 뒤에 부른다 — 같은 토픽에서 ICP · 재구성 다음 차례라, 이 장이 여기 오면 그 둘은 받은 것을 다 했다 (inline 실행기)
  void watch_chain(const std::string& cloud_topic) {
    subscribe<srf_engine::msgs::PointCloud2>(cloud_topic, [this](const srf_engine::msgs::PointCloud2& cloud) { chained_ = cloud.header.stamp; }, srf_engine::QOS_SENSOR_DATA);
  }
  bool chained(double stamp) const { return chained_ == stamp; }
  bool made_cloud(double stamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    return !made_.empty() && made_.back().header.stamp == stamp;
  }
  bool same_cloud(const srf_engine::msgs::PointCloud2& other) {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::any_of(made_.begin(), made_.end(), [&other](const auto& cloud) { return cloud.header.stamp == other.header.stamp && cloud.data == other.data; });
  }
  // 마지막 1 초 안에 본 바닥
  std::optional<rgbd_slam::FloorPose> floor() {
    std::lock_guard<std::mutex> lock(mutex_);
    return floor_ && now() - floor_at_ < 1.0 ? floor_ : std::nullopt;
  }
  void report(const std::string& state, const std::string& text, int seconds = 0) {
    auto json = srf_engine::Json::object();
    json["state"] = state, json["text"] = text, json["seconds"] = static_cast<std::int64_t>(seconds);
    publish("handheld/session", srf_engine::msgs::String{json.dump()}, srf_engine::QOS_LATCHED);
    std::printf("[rgbd_slam_real] %s\n", text.c_str());
    std::fflush(stdout);
  }

 private:
  DepthFov fov_;
  std::atomic<bool> start_{false}, stop_{false}, measuring_{true}, phone_{false}, keep_cloud_{false};
  std::atomic<std::uint64_t> clouds_{0}, odoms_{0}, imus_{0};
  std::atomic<double> chained_{-1.0};
  std::array<std::uint64_t, 4> last_{};
  std::uint64_t images_ = 0, reports_ = 0, recorded_ = 0;
  std::mutex mutex_;
  std::deque<srf_engine::msgs::PointCloud2> made_;
  std::optional<rgbd_slam::FloorPose> floor_;
  double floor_at_ = 0.0;
};

}  // namespace

int rgbd_slam::run_real(const srf_engine::Args& args, realsense_srf::RealSenseCamera& camera, int fps, const std::string& usbmuxd_socket) {
  using namespace srf_engine;
  const std::string config_path = args.get("--config", std::string());
  if (config_path.empty()) {
    std::fprintf(stderr, "--config 가 없다 (예: configs/real.yaml)\n");
    return 1;
  }
  sigset_t stop_signals;
  sigemptyset(&stop_signals);
  sigaddset(&stop_signals, SIGINT);
  sigaddset(&stop_signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);  // 스레드를 만들기 전에 막아 둔다: 아래 sigwait 가 받는다

  Context::Options options;
  options.name = "rgbd_slam_real";
  options.network.name = options.name;
  options.executor_threads = 6;  // 기본 0 은 모든 콜백을 낸 스레드 하나에서 차례로 돈다: 구름 · ICP · 지도가 한 줄로 서서 움직일 때 30 → 8 fps 로 떨어졌다
  options.network.compression_level = 0;  // 같은 PC 의 Viz 로만 간다: 구름을 30 Hz 로 압축하면 구름 만드는 쪽이 밀린다
  options.network.host = "127.0.0.1";  // 집 · 사무실 카메라 영상이라 이 PC 밖으로 열지 않는다
  options.network.port = static_cast<std::uint16_t>(args.get("--port", 9000));
  const auto app_config = AppConfig::load(config_path);
  options.network.token = net::token_argument(args);
  app_config.add_network(options.network);  // network 절: 토큰 파일 (명령줄이 이긴다)
  if (const auto cartographer = app_config.config("cartographer")) options.parameters["cartographer_node"] = to_parameters(*cartographer);
  if (const auto icp = app_config.config("icp_odometry")) options.parameters["icp_odometry"] = to_parameters(*icp);
  if (const auto reconstruction = app_config.config("point_cloud_reconstruction")) options.parameters["point_cloud_reconstruction"] = to_parameters(*reconstruction);
  if (const auto realsense = app_config.config("realsense")) options.parameters["realsense"] = to_parameters(*realsense);

  rgbd_slam::EngineOptions engine_options;
  engine_options.camera_depth_frame = "camera_depth_optical_frame";
  engine_options.camera_depth_period = 0.5 / fps;  // 오는 장마다: 빨리 돌면 (150 °/s) 10 Hz 로는 한 장에 36° 를 돌아 ICP 가 놓친다
  engine_options.maps_directory = args.get("--maps", std::string(RGBD_SLAM_MAPS_DIR));

  std::ifstream urdf(std::string(RGBD_SLAM_DESCRIPTION_DIR) + "/handheld_d435.urdf");
  std::stringstream text;
  text << urdf.rdbuf();
  const std::string description = text.str(), tilt = "rpy=\"0 0.1745 0\"";
  const auto tilt_at = description.find(tilt);
  if (tilt_at == std::string::npos) {
    std::fprintf(stderr, "handheld_d435.urdf 를 읽지 못했거나 camera_joint 의 %s 가 없다\n", tilt.c_str());
    return 1;
  }
  const auto stand = [&](const rgbd_slam::FloorPose& pose) {
    engine_options.hold_height = pose.height;
    engine_options.robot_description = description;
    engine_options.robot_description.replace(tilt_at, tilt.size(), "rpy=\"" + std::to_string(pose.roll) + " " + std::to_string(pose.pitch) + " 0\"");
  };
  const std::filesystem::path records = args.get("--records", std::string(RGBD_SLAM_RECORDS_DIR));
  std::filesystem::create_directories(records);

  if (!usbmuxd_socket.empty()) options.parameters["sensor_stream"]["usbmuxd_socket"] = usbmuxd_socket;
  options.parameters["realsense"]["period"] = 0.2 / fps;  // 새 장을 보는 간격: 카메라보다 잦아야 거르지 않는다

  // 한 판 = App 하나: 시작할 때마다 통째로 새로 만든다 (지난 지도 · odom · tf 가 남지 않게). Viz 는 1 초쯤 뒤 다시 붙는다
  struct Stage {
    App app;
    SessionNode session;
    std::unique_ptr<srf::bag::Recorder> recorder;
    bool closed = false;
    std::unique_ptr<iphone_srf::SensorStreamNode> phone;
    std::unique_ptr<rgbd_slam::PhoneAlignCollector> align;  // --phone 의 걷기를 시작하고 각도를 찾을 때까지
    std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();
    std::unique_ptr<rgbd_slam::Engine> engine;
    Stage(const Context::Options& options, const rgbd_slam::EngineOptions& o) : app(nullptr, options), session(app.context(), o.camera_depth_topic, o.camera_points_topic) {}
    ~Stage() {
      close_record();
      align.reset();
      engine.reset();
      phone.reset();
    }
    std::string close_record() {
      if (!recorder || closed) return {};
      closed = true;
      recorder->shutdown();  // 지우는 것은 App 과 함께: 다른 스레드의 발행이 아직 이 기록기를 부르고 있을 수 있다 (지웠더니 죽었다)
      const auto s = recorder->stats();
      return " · 기록 " + std::to_string(s.bytes / 1000000) + " MB (버림 " + std::to_string(s.dropped) + ")";
    }
  };
  std::unique_ptr<Stage> stage;
  const bool with_phone = args.flag("--phone");
  const std::string label = args.get("--label", std::string());  // 설정이 다른 두 걸음을 가른다: 화면과 녹화 이름에 붙는다 (run-real.sh --variant)
  const auto run = [&](bool slam, const std::string& record_path) {
    stage.reset();
    engine_options.slam = slam;
    camera.start();  // 화각을 먼저 읽는다 (노드가 다시 켜도 그대로 돈다). 카메라가 없으면 그대로 지나가고 watch 가 다시 켠다
    const auto lenses = camera.calibration();
    if (lenses) {  // 이 기기의 공장 보정값 (해상도마다 다르다)
      engine_options.camera_color_hfov_deg = fov_deg(lenses->color.width, lenses->color.fx);
      engine_options.camera_depth_hfov_deg = fov_deg(lenses->depth.width, lenses->depth.fx);
      engine_options.camera_depth_vfov_deg = fov_deg(lenses->depth.height, lenses->depth.fy);
    }
    stage = std::make_unique<Stage>(options, engine_options);
    stage->session.set_fov({engine_options.camera_depth_hfov_deg, engine_options.camera_depth_vfov_deg});
    Context& context = stage->app.context();
    if (!record_path.empty()) {  // 엔진보다 먼저: latched 토픽도 담긴다
      srf::bag::RecorderOptions record;
      record.path = record_path;
      record.compress = true;
      record.max_queue = 3000;  // 약 10 초 (구름 하나 1.6 MB): 디스크가 밀리면 메모리를 다 먹기 전에 버리고 화면에 센다
      record.topics = {srf_tf::TF_STATIC_TOPIC_NAME, ROBOT_DESCRIPTION_TOPIC_NAME, rgbd_slam::ENGINE_OPTIONS_TOPIC, engine_options.camera_points_topic,
                       engine_options.camera_depth_topic, engine_options.camera_color_topic, kDiagnosticsTopic,  // diagnostics: 폰 시계와의 차이 (clock_offset) · 카메라 상태
                       srf_tf::TF_TOPIC_NAME, kOdomTopic};  // 그날 실시간으로 돈 SLAM 의 결과: 다른 도구로 보기용, --replay 는 다시 내지 않고 새로 셈한다
      if (with_phone) record.topics.insert(record.topics.end(), {kPhoneTopic, kPhoneAlignTopic});
      stage->recorder = std::make_unique<srf::bag::Recorder>(record);
      stage->recorder->start(context);
    }
    if (slam) {  // 엔진보다 먼저: 재생은 이것을 읽은 뒤부터라, 늦으면 첫 장을 빠뜨린다
      auto info = rgbd_slam::to_json(engine_options);
      info["body"] = "handheld";
      info["world"] = "real";
      if (lenses) info["camera_calibration"] = rgbd_slam::to_json(*lenses);
      info["color_encoding"] = args.get("--color-encoding", std::string(rgbd_slam::kColorEncoding));
      if (info["color_encoding"].as_string() == "jpeg") info["jpeg_quality"] = static_cast<std::int64_t>(args.get("--jpeg-quality", rgbd_slam::kJpegQuality));
      info["build"] = rgbd_slam::BUILD_INFO;
      auto configs = Json::object();
      add_configs(config_path, configs);
      info["configs"] = configs;
      context.topics().publish(rgbd_slam::ENGINE_OPTIONS_TOPIC, msgs::String{info.dump()}, QOS_LATCHED);
    }
    if (with_phone && slam) stage->align = std::make_unique<rgbd_slam::PhoneAlignCollector>(context);
    if (with_phone) stage->phone = std::make_unique<iphone_srf::SensorStreamNode>(context), stage->session.expect_phone();
    stage->engine = std::make_unique<rgbd_slam::Engine>(context, engine_options, std::vector<realsense_srf::RealSenseCamera*>{&camera});
    (void)stage->engine->start();
    if (!slam) return;
    for (const auto& unused : context.parameters().unused_overrides()) std::fprintf(stderr, "[rgbd_slam_real] 쓰이지 않은 파라미터: %s\n", unused.c_str());
  };
  // --replay FILE: 카메라 대신 기록한 걸음을 — 고친 것을 화면까지 그대로 본다. 원본 (깊이 · 색 · 렌즈 값) 이 있으면 구름부터 RealSenseNode 로 다시 만들고, 옛 녹화면 기록된 구름을 넣는다.
  //   시계는 기록의 것이고, 한 장이 ICP → points → cartographer → loop 까지 끝나야 다음 장을 준다 (rgbd_slam_replay 처럼 inline 실행기 + loop.synchronous):
  //   실제 시계로 흘려보내거나 ICP 까지만 기다렸더니 PC 가 바쁠 때 장 · loop 를 빼먹어 같은 녹화의 끝 오차가 0.4 m 에서 9 m 가 됐다. 3D 지도 (TSDF) 는 안 기다린다
  if (const std::string bag = args.get("--replay", std::string()); !bag.empty()) {
    srf::bag::Reader reader(bag);
    srf::bag::Message message;
    std::shared_ptr<SimulatedTimeSource> clock;
    auto due = std::chrono::steady_clock::now();  // 이 장을 줄 때 (제 빠르기보다 빨리 가지 않는다)
    double last = 0.0;
    options.executor_threads = 0;
    options.parameters["cartographer_node"]["loop.synchronous"] = true;
    srf_point_cloud_reconstruction::PointCloudReconstructionNode* reconstruction = nullptr;
    int clouds = 0, compared = 0, same = 0;
    std::vector<msgs::PointCloud2> early;    // 아직 만들지 않은 장의 기록된 구름
    std::optional<RecordedCamera> recorded;  // 원본이 있는 녹화
    std::deque<double> colors;               // 요즘 색 영상의 시각 (RealSenseNode 가 들고 있는 만큼)
    std::unique_ptr<srf_tf::Buffer> tf;
    std::unique_ptr<srf_tf::TransformListener> listener;
    const timespec none{0, 0};
    bool quit = false;
    // 이 장을 줄 때까지 기다리고 시계를 맞춘다
    const auto pace = [&](double stamp) {
      if (last > 0.0) due += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(stamp - last));
      due = std::max(due, std::chrono::steady_clock::now());
      std::this_thread::sleep_until(due);
      last = stamp;
      clock->set(std::max(stamp, clock->now()));
    };
    const auto wait = [](int seconds, const auto& done) {
      const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(seconds);
      while (!done()) {
        if (std::chrono::steady_clock::now() >= give_up) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      return true;
    };
    // 이 장이 사슬 끝까지 갈 때까지
    const auto follow = [&](const std::string& frame, double stamp) {
      const bool done = wait(60, [&] { return stage->session.chained(stamp); }) && (!reconstruction || reconstruction->wait_points(60.0));
      if (!done) std::printf("[replay] LATE %d\n", clouds + 1);
      if (++clouds % 30 == 0) try {  // 1 초마다 카메라의 map 자세: 녹화의 정답 (특징점) 과 견준다
          const auto at = tf->lookup_transform("map", frame).transform;
          std::printf("[replay] POSE %d %.4f %.4f %.4f %.6f %.6f %.6f %.6f\n", clouds, at.translation.x, at.translation.y, at.translation.z, at.rotation.x, at.rotation.y, at.rotation.z, at.rotation.w);
          std::fflush(stdout);
        } catch (const std::exception&) {  // 아직 지도가 없다
        }
    };
    constexpr double kSyncSlop = 0.02;                     // s: RealSenseNode 가 깊이와 색을 짝짓는 폭
    std::optional<std::pair<double, std::string>> alone;  // 아직 짝인 색이 안 온 깊이 (시각, 좌표계)
    // 원본의 한 장: 구름이 나와 사슬 끝까지 갈 때까지, 그리고 기록된 구름과 견준다
    const auto finish = [&](double stamp, const std::string& frame) {
      if (wait(10, [&] { return stage->session.made_cloud(stamp); })) follow(frame, stamp);
      else std::printf("[replay] 구름이 안 나왔다 %.3f\n", stamp);
      for (const auto& cloud : early) same += cloud.header.stamp == stamp && stage->session.same_cloud(cloud);
      std::erase_if(early, [&](const auto& cloud) { return cloud.header.stamp <= stamp; });
    };
    while (!quit && reader.next(message)) {
      const auto* codec = net::find_topic_type(message.channel->type);
      const auto decoded = codec ? codec->decode(message.data.data(), message.data.size()) : nullptr;
      if (!decoded) continue;
      if (message.channel->topic == rgbd_slam::ENGINE_OPTIONS_TOPIC && !stage) {
        const auto json = Json::parse(static_cast<const msgs::String*>(decoded.get())->data);
        if (!json) break;
        engine_options = rgbd_slam::engine_options_from_json(*json);
        engine_options.drivers = false, engine_options.slam = true;
        options.time_source = clock = std::make_shared<SimulatedTimeSource>(static_cast<double>(message.log_time) * 1e-9);
        stage = std::make_unique<Stage>(options, engine_options);
        stage->session.measure(false);
        if (const auto lenses = rgbd_slam::calibration_from_json((*json)["camera_calibration"])) recorded.emplace(*lenses), stage->session.keep_cloud();
        stage->engine = std::make_unique<rgbd_slam::Engine>(stage->app.context(), engine_options, recorded ? std::vector<realsense_srf::RealSenseCamera*>{&*recorded} : std::vector<realsense_srf::RealSenseCamera*>{});
        (void)stage->engine->start();
        stage->session.watch_chain(engine_options.camera_points_topic);
        reconstruction = stage->engine->find<srf_point_cloud_reconstruction::PointCloudReconstructionNode>();
        tf = std::make_unique<srf_tf::Buffer>(10.0);
        listener = std::make_unique<srf_tf::TransformListener>(*tf, stage->session);
        stage->session.report("running", "녹화를 다시 돌린다" + std::string(recorded ? " (원본에서): " : " (구름만 있는 옛 녹화): ") + std::filesystem::path(bag).filename().string());
      } else if (!stage) {
        continue;
      } else if (message.channel->topic == engine_options.camera_points_topic && recorded) {
        const auto& cloud = *static_cast<const msgs::PointCloud2*>(decoded.get());
        ++compared;
        if (stage->session.same_cloud(cloud)) ++same;
        else early.push_back(cloud);  // 구름이 깊이보다 먼저 적혔을 수 있다: 그 장을 만든 뒤 다시 견준다
      } else if (message.channel->topic == engine_options.camera_points_topic) {
        auto cloud = *static_cast<const msgs::PointCloud2*>(decoded.get());
        const auto [stamp, frame] = std::pair(cloud.header.stamp, cloud.header.frame_id);
        pace(stamp);
        stage->app.context().topics().publish(engine_options.camera_points_topic, std::move(cloud), QOS_SENSOR_DATA);
        follow(frame, stamp);
      } else if (message.channel->topic == engine_options.camera_color_topic && recorded) {
        auto image = *static_cast<const msgs::Image*>(decoded.get());
        colors.push_back(image.header.stamp);
        if (colors.size() > 8) colors.pop_front();
        stage->app.context().topics().publish(engine_options.camera_color_topic, std::move(image), QOS_SENSOR_DATA);
        if (alone && std::abs(colors.back() - alone->first) <= kSyncSlop) finish(alone->first, alone->second), alone.reset();
      } else if (message.channel->topic == engine_options.camera_depth_topic && recorded) {
        auto image = *static_cast<const msgs::Image*>(decoded.get());
        const auto [stamp, frame] = std::pair(image.header.stamp, image.header.frame_id);
        pace(stamp);
        stage->app.context().topics().publish(engine_options.camera_depth_topic, std::move(image), QOS_SENSOR_DATA);
        alone.reset();
        if (std::any_of(colors.begin(), colors.end(), [&](double color) { return std::abs(color - stamp) <= kSyncSlop; })) finish(stamp, frame);
        else alone.emplace(stamp, frame);  // 짝인 색이 바로 뒤에 적혔을 수 있다. 끝내 없으면 RealSenseNode 도 버린다
      } else if (message.channel->topic == kPhoneTopic) {
        auto imu = *static_cast<const msgs::Imu*>(decoded.get());
        clock->set(std::max(imu.header.stamp, clock->now()));
        stage->app.context().topics().publish(kPhoneTopic, std::move(imu), QOS_SENSOR_DATA);
      }
      quit = sigtimedwait(&stop_signals, nullptr, &none) > 0;
    }
    if (!stage) {
      std::fprintf(stderr, "[rgbd_slam_real] %s 를 못 돌린다 (%s 가 없다)\n", bag.c_str(), rgbd_slam::ENGINE_OPTIONS_TOPIC);
      return 1;
    }
    listener.reset();
    if (const auto* slam = stage->engine->find<srf_cartographer::CartographerNode>()) {
      const auto s = slam->loop_stats();
      std::printf("[replay] COUNT 넣은 장 %d · cartographer 가 본 구름 %zu (자세가 없어 버림 %zu) · keyframe %zu (영상 특징 %zu) · loop 찾기 %zu · 닫음 %zu\n", clouds, s.clouds, s.clouds_without_pose,
                  s.keyframes, s.visual_keyframes, s.attempts, s.closed);
    }
    stage->session.report("stopped", "다시 돌리기 끝 — 지도는 남아 있다" + (recorded ? " · 원본에서 만든 구름 " + std::to_string(clouds) + " 장, 기록된 " + std::to_string(compared) + " 장 가운데 똑같은 것 " + std::to_string(same) : ""));
    int signal = 0;
    if (!quit) sigwait(&stop_signals, &signal);
    stage.reset();
    return 0;
  }
  stand({1.3, 0.0, 0.0, 0.0});
  run(false, "");
  stage->session.report("wait", "카메라를 켜는 중");

  // 깊이가 오는지 지켜본다: 3 초 안 오면 까닭을 화면에 적고 카메라를 다시 켠다 — 꽂으면 스스로 살아난다
  constexpr double kLost = 3.0;
  std::uint64_t frames = 0;
  double silent = 0.0;
  bool alive = false, finished = false;  // finished: 끝을 눌렀다 (카메라를 멈춰 둔다)
  const auto watch = [&](double dt) {
    const auto stats = camera.stats();
    if (stats.depth_frames != frames) {
      frames = stats.depth_frames, silent = 0.0;
      if (!alive && engine_options.slam) alive = true, stage->session.report("running", "SLAM 중 · 카메라가 다시 온다 (USB " + stats.usb + ") — 끊긴 동안 움직였으면 끝을 누르고 다시 시작한다");
      if (!alive) alive = true, stage->session.report("idle", (label.empty() ? "" : "[" + label + "] ") + "준비됐다 — 시작을 누르면 5 초 뒤 시작한다 (USB " + stats.usb + ")");
      return;
    }
    if ((silent += dt) < kLost) return;
    silent = 0.0, alive = false;
    const bool usb2 = stats.usb.rfind("2", 0) == 0;
    stage->session.report("error", stats.usb.empty() ? "카메라가 안 보인다 — USB 를 꽂는다"
                                   : usb2            ? "깊이 영상이 안 온다 — USB 2 (" + stats.usb + ") 로 꽂혔다. 연장선을 빼고 USB 3 포트에 바로 꽂는다"
                                                     : "깊이 영상이 안 온다 (USB " + stats.usb + ") — 뽑았다 다시 꽂는다");
    camera.stop();
    camera.start();
  };

  double countdown = -1.0;  // 시작할 시각까지 남은 초 (음수 = 안 센다)
  int shown = 0;
  const timespec tick{0, 50'000'000};
  auto rated = std::chrono::steady_clock::now();
  while (sigtimedwait(&stop_signals, nullptr, &tick) <= 0) {
    if (const double since = std::chrono::duration<double>(std::chrono::steady_clock::now() - rated).count(); since >= 1.0) {
      stage->session.report_rates(camera.stats().depth_frames, since, stage->recorder && !stage->closed ? std::optional(stage->recorder->stats()) : std::nullopt);
      rated = std::chrono::steady_clock::now();
      if (stage->align) {
        const auto [camera_turns, phone_turns, truth] = stage->align->data();
        const auto json = phone_align_json(rgbd_slam::align_phone(camera_turns, phone_turns), std::chrono::duration<double>(rated - stage->started).count());
        stage->app.context().topics().publish(kPhoneAlignTopic, msgs::String{json.dump()}, QOS_LATCHED);
        if (json["state"].as_string() != "turning") std::printf("[rgbd_slam_real] 폰: %s\n", json["text"].as_string().c_str()), std::fflush(stdout), stage->align.reset();
      }
    }
    if (countdown < 0.0 && !finished) watch(0.05);
    if (stage->session.take_start() && countdown < 0.0 && alive) {  // 깊이가 안 오면 안 센다: 까닭은 화면에 적혀 있다
      finished = false;
      if (engine_options.slam) run(false, "");  // 지난 SLAM 은 끈다: 드는 동안의 움직임이 섞이지 않게
      countdown = kCountdown, shown = 0;
    }
    if (stage->session.take_stop()) {
      countdown = -1.0;
      stage->align.reset();
      const bool was_slam = engine_options.slam && !finished;
      if (was_slam) stage->engine->stop(), finished = true;  // 카메라를 멈춘다: 내려놓은 뒤의 구름으로 ICP 가 혼자 떠돌지 않게. 지도는 남는다
      stage->session.report(was_slam || finished ? "stopped" : "idle", (was_slam || finished ? "끝 — 지도는 남아 있다. 시작을 누르면 새로 한다" : "취소") + stage->close_record());
    }
    if (countdown < 0.0) continue;
    countdown -= 0.05;
    if (countdown > 0.0) {
      const int left = static_cast<int>(std::ceil(countdown));
      if (left != shown) stage->session.report("countdown", std::to_string(left) + " 초 뒤 시작 — 카메라를 들고 가만히", left), shown = left;
      continue;
    }
    countdown = -1.0;
    const auto floor = stage->session.floor();
    const rgbd_slam::FloorPose pose = floor.value_or(rgbd_slam::FloorPose{1.3, 0.0, 0.0, 0.0});
    stand(pose);
    const std::time_t clock = std::time(nullptr);
    char time[32], height[16];
    std::strftime(time, sizeof(time), "%Y%m%d-%H%M%S", std::localtime(&clock));
    const std::string name = time + (label.empty() ? "" : "-" + label) + ".mcap";
    std::snprintf(height, sizeof(height), "%.2f m", pose.height);
    run(true, (records / name).string());
    stage->session.measure(false);
    frames = 0, silent = 0.0;
    stage->session.report("running", floor ? "SLAM 중 · 바닥을 봤다: 높이 " + std::string(height) + " · 아래로 " + degrees(pose.pitch) + " · 옆으로 " + degrees(pose.roll) + " · 기록 " + name
                                           : "SLAM 중 · 바닥이 안 보여 높이 1.3 m · 수평으로 본다 (보이면 바로 세운다) · 기록 " + name);
  }
  stage.reset();
  return 0;
}
