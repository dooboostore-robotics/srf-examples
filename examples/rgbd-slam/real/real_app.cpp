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
#include <map>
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
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf/bag/mcap.hpp"
#include "srf/bag/recorder.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/net/topic_detail.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_localization/nodes/icp_odometry_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {

// sigtimedwait 은 맥에 없고, 맥의 sigpending 은 다른 스레드로 온 신호를 못 본다: 신호는 스레드 하나가 받아 센다. seconds 안에 멈추라는 신호가 오면 true
bool stop_asked(const sigset_t& signals, double seconds) {
  static std::atomic<int> asked{0};
  static const bool listening = (std::thread([signals] {
                                   for (int got = 0; sigwait(&signals, &got) == 0;) ++asked;
                                 }).detach(), true);
  (void)listening;
  const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (asked == 0) {
    const std::chrono::duration<double> left = until - std::chrono::steady_clock::now();
    if (left.count() <= 0.0) return false;
    std::this_thread::sleep_for(std::min<std::chrono::duration<double>>(left, std::chrono::milliseconds(10)));
  }
  --asked;
  return true;
}
constexpr const char* kPhoneTopic = "imu/data";  // SensorStreamNode 의 기본 이름
constexpr const char* kDiagnosticsTopic = "diagnostics";
constexpr const char* kOdomTopic = "odom";
constexpr const char* kPhoneAlignTopic = "handheld/phone_align";
constexpr double kAlignTime = 60.0;    // s: SLAM 을 시작하고 이만큼 안에 돌린다. 넘으면 그때까지의 답으로 끝낸다 (걷기 내내 모으지 않는다)
constexpr double kAlignGyro = 30.0;    // s: 자이로를 쓰는 설정은 이만큼마다 새로 모은다 (ICP 가 한 번 무너진 구간이 끝까지 남지 않게)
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
class RecordedCamera final : public realsense_srf::RealSenseBaseHardware {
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

// 폰이 묶인 각도 (phone_align.hpp) 의 지금 답 → 화면 · 기록의 토픽 handheld/phone_align (JSON, latched)
//   state: turning (돌리는 중) | found | failed. gyro: ICP 가 자이로를 쓴다 → 세 축을 다 돌리기를 기다리지 않고 믿을 만한 첫 답에서 found.
//   늦게 믿으면 안 된다: ICP 가 무너진 뒤의 회전까지 맞추면 각도 · 시각이 틀어진다 (2026-12-23 실물 두 걸음: 34 – 40 초에 무너지며 시각이 0 – 8 → +17 · -14 ms)
srf_engine::Json phone_align_json(const rgbd_slam::PhoneAlignment& a, double seconds, bool gyro) {
  using srf_engine::Json;
  const auto& turned = a.turned_axes_deg;
  const bool all = std::all_of(turned.begin(), turned.end(), [](double t) { return t >= kAlignTurned; });
  // 자이로에는 5° 까지 틀려도 결과가 거의 같다 (ICP 가 남은 각을 스스로 고친다): 좌우로만 돌려도 10 초쯤이면 넘는다. 다르게 움직인 것 (residual) 만 엄하게
  const bool enough_for_gyro = a.used >= 25 && a.sigma_deg < 3.0 && a.spread_deg < 3.0 && a.residual < 0.12;
  const bool found = gyro ? enough_for_gyro : a.doubt.empty() && (all || seconds >= kAlignTime);
  auto json = Json::object();
  json["state"] = found ? "found" : seconds >= (gyro ? kAlignGyro : kAlignTime) ? "failed" : "turning";
  json["turned"] = Json::object();
  json["turned"]["yaw"] = std::round(turned[2]), json["turned"]["pitch"] = std::round(turned[1]), json["turned"]["roll"] = std::round(turned[0]);
  json["enough"] = kAlignTurned, json["gyro"] = gyro;
  char text[96];
  std::snprintf(text, sizeof(text), "각도 찾음 ✓ (오차 %.1f°, %.0f ms)", std::max(a.sigma_deg, a.spread_deg), 1e3 * a.phone_late);
  json["text"] = found ? std::string(text) : all || seconds >= (gyro ? kAlignGyro : kAlignTime) ? a.doubt : std::string();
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

// 화면에서 고르는 값: 판 (Stage) 을 새로 만들어도 앱이 쥐고 있다가 새 노드에 넣는다. 설정 파일은 안 고친다
constexpr std::array<std::pair<const char*, const char*>, 4> kChosen{{{"cartographer_node", "fill_holes_2d"}, {"cartographer_node", "fill_holes_3d"}, {"point_cloud_reconstruction", "fill_holes"}, {"gaussian_splatting", "fill_holes"}}};

// 시작 전의 SLAM: [시작] 이 띄울 노드들을 같은 설정으로 (네트워크 · 카메라 없이 따로) 만들어 두고, 그 이름의 파라미터 서비스를 이 판에서 대신 답한다.
//   진짜 노드라 화면은 도는 때와 똑같이 읽고, 값의 검증도 그 노드가 한다. 바꿀 수 있는 것은 kChosen 뿐 (mode 를 켜 봐야 여기서는 아무것도 안 돈다)
class PlannedSlam {
 public:
  PlannedSlam(srf_engine::Context& stage, srf_engine::Context::Options options, rgbd_slam::EngineOptions engine_options)
      : nodes_(std::make_shared<Nodes>(alone(std::move(options)), with_slam(std::move(engine_options)))) {
    using namespace srf_engine;
    const auto here = stage.node_names();
    auto& context = nodes_->context;
    auto endpoints = context.topics().endpoints();
    endpoints.push_back({kOdomTopic, std::string(msgs::message_type_name<msgs::Odometry>()), "icp_odometry", "srf_localization::IcpOdometryNode", true, {}});  // 첫 구름을 푼 뒤에야 발행자로 적힌다
    std::erase_if(endpoints, [&](const TopicEndpoint& e) { return e.node.empty() || std::find(here.begin(), here.end(), e.node) != here.end(); });
    auto plan = Json::object();
    plan["endpoints"] = net::endpoints_json(endpoints);
    plan["services"] = Json::array();
    for (const auto& node : context.node_names()) {
      if (std::find(here.begin(), here.end(), node) != here.end()) continue;
      answer<msgs::rcl_interfaces::ListParametersRequest, msgs::rcl_interfaces::ListParametersResponse>(stage, node + "/list_parameters");
      answer<msgs::rcl_interfaces::GetParametersRequest, msgs::rcl_interfaces::GetParametersResponse>(stage, node + "/get_parameters");
      answer<msgs::rcl_interfaces::DescribeParametersRequest, msgs::rcl_interfaces::DescribeParametersResponse>(stage, node + "/describe_parameters");
      if (const std::string plugins = node + "/list_plugins"; context.services().has_service(plugins)) answer<msgs::String, msgs::String>(stage, plugins), plan["services"].push(plugins);
      using Set = msgs::rcl_interfaces::SetParametersRequest;
      using SetResult = msgs::rcl_interfaces::SetParametersResponse;
      services_.push_back(stage.services().create_service<Set, SetResult>(node + "/set_parameters", [nodes = nodes_, node](const Set& request) {
        for (const auto& parameter : request.parameters)
          if (std::none_of(kChosen.begin(), kChosen.end(), [&](const auto& one) { return node == one.first && parameter.name == one.second; })) {
            SetResult refused;
            refused.results.resize(request.parameters.size());
            for (auto& result : refused.results) result.successful = false, result.reason = "아직 시작 전이다 — " + parameter.name + " 은 [시작] 을 누른 뒤에 바꾼다";
            return refused;
          }
        return nodes->context.services().call<Set, SetResult>(node + "/set_parameters", request);
      }, srf_engine::ServiceIntrospection::Metadata));  // 진짜 노드의 것과 같이: 값은 이벤트에 싣지 않는다
    }
    services_.push_back(stage.services().create_service<msgs::Empty, msgs::String>("planned_nodes", [text = plan.dump()](const msgs::Empty&) { return msgs::String{text}; }));  // 화면이 읽는다 (srf-nav slam_config.hpp)
  }
  ~PlannedSlam() {
    for (auto& service : services_) service.destroy();
  }
  srf_engine::ParameterManager& parameters() { return nodes_->context.parameters(); }

 private:
  struct Nodes {  // 처리기들도 쥔다: destroy() 는 돌고 있는 처리기를 기다리지 않아, 먼저 지우면 [시작] 때 죽는다
    Nodes(const srf_engine::Context::Options& options, const rgbd_slam::EngineOptions& engine_options) : context(options), engine(context, engine_options, {}) {}
    srf_engine::Context context;
    rgbd_slam::Engine engine;
  };
  static srf_engine::Context::Options alone(srf_engine::Context::Options options) {
    options.network = {};
    options.executor_threads = 1;
    return options;
  }
  static rgbd_slam::EngineOptions with_slam(rgbd_slam::EngineOptions options) {
    options.slam = true, options.drivers = false;
    options.maps_directory += "/.planned";  // 없는 폴더: 지도 목록은 판의 map_catalog 가 본다
    return options;
  }
  template <class Request, class Response>
  void answer(srf_engine::Context& stage, const std::string& name) {
    services_.push_back(stage.services().create_service<Request, Response>(name, [nodes = nodes_, name](const Request& request) { return nodes->context.services().call<Request, Response>(name, request); }, srf_engine::ServiceIntrospection::Metadata));
  }
  std::shared_ptr<Nodes> nodes_;
  std::vector<srf_engine::ServiceServer> services_;
};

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
  void report_rates(std::uint64_t camera_frames, double seconds, bool phone_used, const std::string& phone_note, bool aligning, const std::optional<srf::bag::Recorder::Stats>& record) {
    const auto rate = [seconds](std::uint64_t now, std::uint64_t& last) {
      const double r = static_cast<double>(now - std::min(last, now)) / seconds;
      last = now;
      return std::round(r);
    };
    auto json = srf_engine::Json::object();
    json["camera"] = rate(camera_frames, last_[0]), json["cloud"] = rate(clouds_, last_[1]), json["icp"] = rate(odoms_, last_[2]);
    if (phone_) json["phone"] = rate(imus_, last_[3]), json["phone_used"] = phone_used, json["phone_note"] = phone_note, json["phone_gyro"] = gyro_.load();
    if (record) {
      json["record_mb"] = std::round(static_cast<double>(record->bytes) * 1e-6), json["record_dropped"] = static_cast<std::int64_t>(record->dropped);
      json["record_mb_s"] = std::round(static_cast<double>(record->bytes - std::min(recorded_, record->bytes)) * 1e-6 / seconds);
      recorded_ = record->bytes;
    }
    publish("handheld/rates", srf_engine::msgs::String{json.dump()}, srf_engine::QOS_DEFAULT);
    if (gyro_ && json["icp"].as_double() > 0.0) {  // icp_odometry 가 받는 폰의 값을 지금 쓰고 있나: 화면이 그 토픽 곁에 적는다
      srf_engine::msgs::DiagnosticStatus status;
      status.level = phone_used ? 0 : 1, status.name = std::string("icp_odometry: ") + kPhoneTopic, status.hardware_id = context().name();
      status.message = json["phone"].as_double() <= 0.0 ? "안 온다 — 폰의 앱에서 Start Streaming" : !phone_used && aligning ? "받지만 아직 안 쓴다 — 각도 찾는 중" : phone_note;
      srf_engine::msgs::DiagnosticArray array;
      array.header.stamp = now(), array.status.push_back(std::move(status));
      publish(kDiagnosticsTopic, std::move(array));
    }
    if (++reports_ % 5 == 0) std::printf("[rgbd_slam_real] fps %s\n", json.dump().c_str()), std::fflush(stdout);
  }
  bool take_start() { return start_.exchange(false); }
  bool take_stop() { return stop_.exchange(false); }
  void measure(bool on) { measuring_ = on; }
  void expect_phone(bool gyro) { gyro_ = gyro, phone_ = true; }  // gyro: 회전에 쓰는 설정이다 (아니면 녹화만)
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
  std::atomic<bool> start_{false}, stop_{false}, measuring_{true}, phone_{false}, gyro_{false}, keep_cloud_{false};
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

int rgbd_slam::run_real(const srf_engine::Args& args, realsense_srf::RealSenseBaseHardware& camera, int fps, const std::string& usbmuxd_socket) {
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
  options.network.secret_key = net::secret_key_argument(args);
  app_config.add_network(options.network);  // network 절: 열쇠 · 받는 App 의 목록 (명령줄이 이긴다)
  if (const auto cartographer = app_config.config("cartographer")) options.parameters["cartographer_node"] = to_parameters(*cartographer);
  if (const auto icp = app_config.config("icp_odometry")) options.parameters["icp_odometry"] = to_parameters(*icp);
  if (const auto reconstruction = app_config.config("point_cloud_reconstruction")) options.parameters["point_cloud_reconstruction"] = to_parameters(*reconstruction);
  if (const auto realsense = app_config.config("realsense")) options.parameters["realsense"] = to_parameters(*realsense);

  // 스플랫: 파라미터 파일을 주면 켠다 (설정의 configs.gaussian_splatting, 또는 --splats FILE)
  const std::string splats_path = args.get("--splats", std::string());
  std::optional<std::map<std::string, ParamValue>> splatting;
  if (!splats_path.empty()) splatting = load_parameters(splats_path);
  else if (const auto listed = app_config.config("gaussian_splatting")) splatting = to_parameters(*listed);
  if (splatting) options.parameters["gaussian_splatting"] = *splatting;

  const auto& icp_parameters = options.parameters["icp_odometry"];
  const auto fusion = icp_parameters.find("enable_imu_fusion");
  const bool gyro = fusion != icp_parameters.end() && std::get<bool>(fusion->second);

  rgbd_slam::EngineOptions engine_options;
  engine_options.camera_depth_frame = "camera_depth_optical_frame";
  engine_options.camera_depth_period = 0.5 / fps;  // 오는 장마다: 빨리 돌면 (150 °/s) 10 Hz 로는 한 장에 36° 를 돌아 ICP 가 놓친다
  engine_options.splats = splatting.has_value();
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
    std::unique_ptr<srf_tf::StaticTransformBroadcaster> phone_tf;
    bool phone_failed = false;  // 각도를 한 번 못 찾았다 (찾을 때까지 화면에 남긴다)
    std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();
    std::unique_ptr<rgbd_slam::Engine> engine;
    std::unique_ptr<PlannedSlam> planned;  // 시작 전에만
    srf_engine::ParameterManager& slam_parameters() { return planned ? planned->parameters() : app.context().parameters(); }
    Stage(const Context::Options& options, const rgbd_slam::EngineOptions& o) : app(nullptr, options), session(app.context(), o.camera_depth_topic, o.camera_points_topic) {}
    ~Stage() {
      close_record();
      align.reset();
      phone_tf.reset();
      planned.reset();
      engine.reset();
      phone.reset();
    }
    [[nodiscard]] bool phone_used() const {
      const auto* icp = engine ? engine->find<srf_localization::IcpOdometryNode>() : nullptr;
      return icp != nullptr && icp->gyro_used();
    }
    [[nodiscard]] std::string phone_note() const {  // icp_odometry 가 자이로를 쓰나, 안 쓰면 까닭
      const auto* icp = engine ? engine->find<srf_localization::IcpOdometryNode>() : nullptr;
      return icp != nullptr ? icp->gyro_note() : "";
    }
    // 1 초마다: 폰이 묶인 각도의 지금 답을 낸다. gyro 면 찾은 때 base_link → imu_link 를 고정 TF 로 — icp_odometry 가 그때부터 자이로를 쓴다.
    // 시각 차는 넘기지 않는다: 답이 ±15 ms 흔들리고, 드라이버가 맞춘 시각의 남은 몇 ms 는 icp_odometry 가 스스로 찾는다
    void align_phone(bool gyro) {
      if (!align) return;
      const auto [camera_turns, phone_turns, truth] = align->data();
      const double seconds = camera_turns.empty() || phone_turns.empty() ? 0.0 : camera_turns.back().time - std::max(camera_turns.front().time, phone_turns.front().time);  // 폰을 늦게 켜도 그때부터 센다
      const auto a = rgbd_slam::align_phone(camera_turns, phone_turns);
      auto json = phone_align_json(a, seconds, gyro);
      if (gyro && json["state"].as_string() != "found") {  // 확실하지 않으면 자이로 없이 간다. 못 찾은 때의 것은 버리고 처음부터 다시 모은다
        if (json["state"].as_string() == "failed") {
          std::printf("[rgbd_slam_real] 폰: %s\n", json["text"].as_string().c_str()), std::fflush(stdout);
          phone_failed = true;
          align->clear();
        }
        if (phone_failed) json["state"] = "failed", json["text"] = "아이폰을 못 쓴다: 각도를 못 찾았다 — 다시 흔들기";
        app.context().topics().publish(kPhoneAlignTopic, srf_engine::msgs::String{json.dump()}, srf_engine::QOS_LATCHED);
        return;
      }
      app.context().topics().publish(kPhoneAlignTopic, srf_engine::msgs::String{json.dump()}, srf_engine::QOS_LATCHED);
      if (json["state"].as_string() == "turning") return;
      if (gyro && json["state"].as_string() == "found") {
        srf_engine::msgs::TransformStamped mount;
        mount.header = {session.now(), "base_link"}, mount.child_frame_id = "imu_link";
        mount.transform.rotation = a.base_from_phone;
        phone_tf = std::make_unique<srf_tf::StaticTransformBroadcaster>(session);
        phone_tf->send_transform(mount);
      }
      std::printf("[rgbd_slam_real] 폰: %s\n", json["text"].as_string().c_str()), std::fflush(stdout);
      align.reset();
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
  std::map<std::pair<std::string, std::string>, ParamValue> chosen;  // kChosen 의 지금 값
  const auto keep_chosen = [&] {
    for (const auto& [node, name] : kChosen) try {
        chosen[{node, name}] = stage->slam_parameters().get(node, name);
      } catch (const ParameterNotDeclaredError&) {
      }
  };
  // 노드가 생긴 뒤에 넣는다: 시작 값으로 넣으면 설정 파일 값 (…_initial) 이 바뀌고, 거절되면 앱이 죽는다.
  // 두 번: 2D 의 surface 와 3D 의 none 은 서로를 막아, 첫 번에 거절된 것이 다른 것을 넣은 뒤에는 된다
  const auto apply_chosen = [&] {
    for (const bool last : {false, true})
      for (const auto& [node, name] : kChosen)
        if (const auto value = chosen.find({node, name}); value != chosen.end()) try {
            if (stage->slam_parameters().get(node, name) != value->second) stage->slam_parameters().set(node, name, value->second);
          } catch (const std::exception& error) {
            if (last) std::fprintf(stderr, "[rgbd_slam_real] 고른 값을 못 넣었다: %s\n", error.what());
          }
  };
  const auto run = [&](bool slam, const std::string& record_path) {
    if (stage) keep_chosen();
    stage.reset();
    engine_options.slam = slam;
    camera.start();  // 화각을 먼저 읽는다 (노드가 다시 켜도 그대로 돈다). 카메라가 없으면 그대로 지나가고 드라이버가 1 초마다 다시 찾는다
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
      info["depth_decimation"] = "median";  // 없으면 옛 녹화: 네 화소 중 왼쪽 위 하나였다 (--replay 가 렌즈 가운데를 그만큼 옮긴다)
      info["color_encoding"] = args.get("--color-encoding", std::string(rgbd_slam::kColorEncoding));
      if (info["color_encoding"].as_string() == "jpeg") info["jpeg_quality"] = static_cast<std::int64_t>(args.get("--jpeg-quality", rgbd_slam::kJpegQuality));
      info["build"] = rgbd_slam::BUILD_INFO;
      auto configs = Json::object();
      add_configs(config_path, configs);
      if (!splats_path.empty()) add_configs(splats_path, configs);
      info["configs"] = configs;
      context.topics().publish(rgbd_slam::ENGINE_OPTIONS_TOPIC, msgs::String{info.dump()}, QOS_LATCHED);
    }
    if (with_phone && slam) stage->align = std::make_unique<rgbd_slam::PhoneAlignCollector>(context);
    if (with_phone) stage->phone = std::make_unique<iphone_srf::SensorStreamNode>(context), stage->session.expect_phone(gyro);
    stage->engine = std::make_unique<rgbd_slam::Engine>(context, engine_options, std::vector<realsense_srf::RealSenseBaseHardware*>{&camera});
    (void)stage->engine->start();
    if (!slam) stage->planned = std::make_unique<PlannedSlam>(context, options, engine_options);
    apply_chosen();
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
    bool old_decimation = false;
    std::vector<msgs::PointCloud2> early;    // 아직 만들지 않은 장의 기록된 구름
    std::optional<RecordedCamera> recorded;  // 원본이 있는 녹화
    std::deque<double> colors;               // 요즘 색 영상의 시각 (RealSenseNode 가 들고 있는 만큼)
    std::unique_ptr<srf_tf::Buffer> tf;
    std::unique_ptr<srf_tf::TransformListener> listener;
    bool quit = false;
    // 폰의 IMU 는 미리 읽어 두고 장보다 먼저 준다: icp_odometry 가 그 시각까지의 표본을 기다리는데, 기록에는 구름 뒤에 적혀 있기도 하다
    std::deque<msgs::Imu> phone;
    {
      srf::bag::Reader imus(bag);
      for (srf::bag::Message m; imus.next(m);)
        if (m.channel->topic == kPhoneTopic)
          if (const auto* codec = net::find_topic_type(m.channel->type))
            if (const auto imu = codec->decode(m.data.data(), m.data.size())) phone.push_back(*static_cast<const msgs::Imu*>(imu.get()));
    }
    const bool with_imu = !phone.empty();
    double aligned = 0.0, rated_at = 0.0;
    int gyro_frames = 0;
    // 이 장을 줄 때까지 기다리고 시계를 맞춘다
    const auto pace = [&](double stamp) {
      if (last > 0.0) due += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(stamp - last));
      due = std::max(due, std::chrono::steady_clock::now());
      std::this_thread::sleep_until(due);
      last = stamp;
      clock->set(std::max(stamp, clock->now()));
      for (; !phone.empty() && phone.front().header.stamp < stamp + 0.06; phone.pop_front()) stage->app.context().topics().publish(kPhoneTopic, std::move(phone.front()), QOS_SENSOR_DATA);
      gyro_frames += stage->phone_used();
      if (stamp - aligned >= 1.0) aligned = stamp, stage->align_phone(gyro);  // 기록의 1 초마다, 실시간과 같이
      if (stamp - rated_at >= 1.0) stage->session.report_rates(0, rated_at > 0.0 ? stamp - rated_at : 1.0, stage->phone_used(), stage->phone_note(), stage->align != nullptr, std::nullopt), rated_at = stamp;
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
        const auto maps = engine_options.maps_directory;  // 지도 폴더 · 스플랫은 녹화가 아니라 명령줄 · 설정이 정한다
        const bool splats = engine_options.splats;
        engine_options = rgbd_slam::engine_options_from_json(*json);
        engine_options.maps_directory = maps, engine_options.splats = splats, engine_options.drivers = false, engine_options.slam = true;
        options.time_source = clock = std::make_shared<SimulatedTimeSource>(static_cast<double>(message.log_time) * 1e-9);
        stage = std::make_unique<Stage>(options, engine_options);
        stage->session.measure(false);
        if (auto lenses = rgbd_slam::calibration_from_json((*json)["camera_calibration"])) {
          old_decimation = (*json)["depth_decimation"].as_string() != "median";
          if (old_decimation) lenses->depth.cx += 0.5, lenses->depth.cy += 0.5;  // 2×2 (옛 녹화는 모두) 의 왼쪽 위 화소는 칸의 가운데보다 반 화소 왼쪽 위다: scaled() 뒤에 cx/2 가 된다
          recorded.emplace(*lenses), stage->session.keep_cloud();
        }
        stage->engine = std::make_unique<rgbd_slam::Engine>(stage->app.context(), engine_options, recorded ? std::vector<realsense_srf::RealSenseBaseHardware*>{&*recorded} : std::vector<realsense_srf::RealSenseBaseHardware*>{});
        if (with_imu) stage->align = std::make_unique<rgbd_slam::PhoneAlignCollector>(stage->app.context()), stage->session.expect_phone(gyro);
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
      }
      quit = stop_asked(stop_signals, 0.0);
    }
    if (!stage) {
      std::fprintf(stderr, "[rgbd_slam_real] %s 를 못 돌린다 (%s 가 없다)\n", bag.c_str(), rgbd_slam::ENGINE_OPTIONS_TOPIC);
      return 1;
    }
    listener.reset();
    if (gyro) std::printf("[replay] 자이로로 푼 장 %d / %d\n", gyro_frames, clouds);
    if (const auto* slam = stage->engine->find<srf_cartographer::CartographerNode>()) {
      const auto s = slam->loop_stats();
      std::printf("[replay] COUNT 넣은 장 %d · cartographer 가 본 구름 %zu (자세가 없어 버림 %zu) · keyframe %zu (영상 특징 %zu) · loop 찾기 %zu · 닫음 %zu\n", clouds, s.clouds, s.clouds_without_pose,
                  s.keyframes, s.visual_keyframes, s.attempts, s.closed);
    }
    stage->session.report("stopped", "다시 돌리기 끝 — 지도는 남아 있다" + (old_decimation ? " · 깊이를 옛 방식으로 줄인 녹화 (렌즈 가운데를 고쳐 기록된 구름과 다르다)" : recorded ? " · 원본에서 만든 구름 " + std::to_string(clouds) + " 장, 기록된 " + std::to_string(compared) + " 장 가운데 똑같은 것 " + std::to_string(same) : ""));
    while (!quit && !stop_asked(stop_signals, 0.1)) if (clock) clock->advance(0.1);  // 기록은 끝났어도 시계는 간다: 서 있으면 모든 노드의 타이머가 멈춰 불러온 지도 · 진단이 화면에 안 온다
    stage.reset();
    return 0;
  }
  stand({1.3, 0.0, 0.0, 0.0});
  run(false, "");
  stage->session.report("wait", "카메라를 켜는 중");

  // 깊이가 오는지 지켜본다: 3 초 안 오면 까닭을 화면에 적는다. 다시 붙는 것은 드라이버가 한다 — 꽂으면 스스로 살아난다
  constexpr double kLost = 3.0;
  std::uint64_t frames = 0;
  double silent = 0.0;
  bool alive = false, finished = false;  // finished: 끝을 눌렀다 (ICP 만 멈췄고 카메라는 계속 보인다)
  const auto watch = [&](double dt) {
    const auto stats = camera.stats();
    if (stats.depth_frames != frames) {
      frames = stats.depth_frames, silent = 0.0;
      if (!alive && finished) alive = true, stage->session.report("stopped", "끝 — 지도는 남아 있다. 시작을 누르면 새로 한다 · 카메라가 다시 온다 (USB " + stats.usb + ")");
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
  };

  double countdown = -1.0;  // 시작할 시각까지 남은 초 (음수 = 안 센다)
  int shown = 0;
  auto rated = std::chrono::steady_clock::now();
  while (!stop_asked(stop_signals, 0.05)) {
    if (const double since = std::chrono::duration<double>(std::chrono::steady_clock::now() - rated).count(); since >= 1.0) {
      stage->session.report_rates(camera.stats().depth_frames, since, stage->phone_used(), stage->phone_note(), stage->align != nullptr, stage->recorder && !stage->closed ? std::optional(stage->recorder->stats()) : std::nullopt);
      rated = std::chrono::steady_clock::now();
      stage->align_phone(gyro);
    }
    if (countdown < 0.0) watch(0.05);
    if (stage->session.take_start() && countdown < 0.0 && alive) {  // 깊이가 안 오면 안 센다: 까닭은 화면에 적혀 있다
      finished = false;
      if (engine_options.slam) run(false, "");  // 지난 SLAM 은 끈다: 드는 동안의 움직임이 섞이지 않게
      countdown = kCountdown, shown = 0;
    }
    if (stage->session.take_stop()) {
      countdown = -1.0;
      stage->align.reset();
      const bool was_slam = engine_options.slam && !finished;
      if (was_slam) {  // ICP 만 멈춘다: 내려놓은 뒤의 구름으로 혼자 떠돌지 않게. 자세가 없는 구름은 지도도 안 쌓는다. 카메라 화면은 계속 온다
        if (auto* icp = stage->engine->find<srf_localization::IcpOdometryNode>()) icp->shutdown();
        finished = true;
      }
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
    stage->session.report("running", floor ? "SLAM 중 · 바닥을 봤다: 높이 " + std::string(height) + " · 아래로 " + degrees(pose.pitch) + " · 기울기 " + degrees(pose.roll) + " · 기록 " + name
                                           : "SLAM 중 · 바닥이 안 보여 높이 1.3 m · 수평으로 본다 (보이면 바로 세운다) · 기록 " + name);
  }
  stage.reset();
  return 0;
}
