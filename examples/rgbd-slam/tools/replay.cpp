// rgbd_slam_replay: 시뮬레이터 --record 로 담은 mcap 을 엔진과 같은 SLAM 스택 (rgbd_slam::Engine, 드라이버 없이) 에 기록 순서대로 넣어 오차를 잰다 — 같은 파일 · 같은 파라미터면 같은 결과.
//   rgbd_slam_replay --bag FILE.mcap --params-file configs/cartographer.yaml [--label NAME] [--csv OUT.csv] [--trajectory OUT.csv] [--icp-params configs/icp_odometry.yaml] [--icp-threads 4] [--seconds S]
//   결정적으로 돌리는 법:
//     - inline 실행기 (executor_threads 0) · 시계 = 기록 시각 (SimulatedTimeSource) — 타이머도 이 시계로 이 스레드에서 돈다
//     - 메시지 하나를 끝까지 처리한 뒤 다음: cartographer 는 loop.synchronous (loop 찾기를 매칭 스레드에서), 재구성 노드는 자기 일하는 스레드가
//       points 를 내고 cartographer 가 그것을 다 맞출 때까지 기다린다 (재구성 입력을 다른 토픽으로 돌려, 다른 구독자가 끝난 뒤 넣는다)
//     - icp_odometry 의 일꾼 수를 고정 (--icp-threads: 더하는 차례가 일꾼 수에 따라 달라진다)
//   srf::bag::Player 대신 Reader 를 직접 돈다 (Player::run 과 같은 꼴) — 메시지마다 처리 시간을 재고, 재구성 입력을 끼워 넣으려고.
//   잰 것: 지도 오차 (map → base_footprint vs 진실, 출발 자세 원점) · odom 만의 밀림 (odom → base_footprint) · 처음 1 m 넘은 시각 · 최대 회전 속도 ·
//          제자리 360° 회전 구간 (sim/truth 의 spin) 의 yaw 오차 · 구름마다 처리 시간.
//   맨 끝 한 줄 RESULT: 첫 '|' 와 둘째 '|' 사이 = 결정적인 값 (두 번 돌려 같아야 한다), 셋째 칸 = 시간 · CPU (매번 다르다).
#include <sys/resource.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "engine/engine.hpp"
#include "engine/engine_options_json.hpp"
#include "srf/bag/mcap.hpp"
#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_map/codecs.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;
using Clock = std::chrono::steady_clock;
constexpr const char* kReconstructionInput = "rgbd_slam_replay/cloud";  // 재구성 노드의 cloud_topic (원래는 카메라 구름)

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

struct Sample {  // 진실이 올 때마다 (10 Hz)
  double t, tx, ty, tyaw, mx, my, myaw, err, yaw_err, ox, oy, oz, oyaw, odom_err;
  bool spin;
};

// 진실 · TF 를 보고, 재구성 입력을 늦춰 넣고, 재구성 노드가 낸 points 를 기다린다. 엔진 노드 다음에 만들어 같은 토픽에서 그들 뒤에 불린다
class ReplayNode final : public Node {
 public:
  // cloud_topic: 재구성 노드의 원래 입력 ("" = 재구성이 없다 — 3D 라이다 몸은 cartographer 가 라이다 구름을 바로 받는다)
  ReplayNode(Context& context, const std::string& cloud_topic) : Node(context, "rgbd_slam_replay"), listener_(buffer_, *this) {
    if (!cloud_topic.empty()) subscribe<msgs::PointCloud2>(cloud_topic, [this](const msgs::PointCloud2& m) { forward_.push_back(m); }, QOS_SENSOR_DATA);
    subscribe<msgs::PointCloud2>(POINTS_TOPIC_NAME, [this](const msgs::PointCloud2& m) {  // 재구성의 일하는 스레드 — cartographer 가 이 장을 다 맞춘 뒤
      std::lock_guard<std::mutex> lock(mutex_);
      points_stamp_ = m.header.stamp;
      cv_.notify_all();
    }, QOS_SENSOR_DATA);
    subscribe<msgs::String>("slam_status", [this](const msgs::String& m) { idle = m.data == "idle"; }, QOS_LATCHED);
    subscribe<msgs::String>("sim/truth", [this](const msgs::String& m) { on_truth(m); });
  }
  ~ReplayNode() override { shutdown(); }  // 타이머·구독 콜백이 멤버를 만지기 전에 멈춘다

  std::vector<msgs::PointCloud2> forward_;  // 이번 메시지 동안 나온 재구성 입력 (카메라 하나면 그 구름, 둘이면 point_cloud_merge 가 합친 것)

  std::atomic<bool> idle{false};  // SLAM 이 쉰다 (level_to_floor 가 지도를 다시 시작하는 0.5 s): 재구성이 장을 버린다

  bool wait_points(double stamp, double seconds) {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, std::chrono::duration<double>(seconds), [&] { return points_stamp_ == stamp; });
  }

  std::vector<Sample> samples;
  int missing = 0;
  double path = 0.0, max_rate = 0.0;  // 진실 길이 (m) · 최대 회전 속도 (rad/s)

 private:
  std::optional<msgs::Transform> lookup(const std::string& target, double time) {
    try {
      return buffer_.lookup_transform(target, "base_footprint", time).transform;
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }

  // 진실 t 의 추정은 kEvalDelay 뒤에 그 시각 (t) 으로 본다: 추정 (ICP 10 Hz · 렌더 지연) 이 진실보다 늦게 오니 "지금 마지막 TF" 와 견주면 빨리 돌 때 yaw 오차가 부풀려진다
  static constexpr double kEvalDelay = 0.3;
  struct Truth {
    double t, x, y, yaw;
    bool spin;
  };
  std::deque<Truth> waiting_;

  void on_truth(const msgs::String& m) {
    const auto json = Json::parse(m.data);
    if (!json) return;
    const auto& r = (*json)["robot"];
    waiting_.push_back({(*json)["t"].as_double(), r["x"].as_double(), r["y"].as_double(), r["yaw"].as_double(), (*json)["walk"]["spin"].as_bool(false)});
    while (!waiting_.empty() && waiting_.front().t <= waiting_.back().t - kEvalDelay) {
      evaluate(waiting_.front());
      waiting_.pop_front();
    }
  }

  void evaluate(const Truth& truth) {
    const double t = truth.t, x = truth.x, y = truth.y, yaw = truth.yaw;
    const bool spin = truth.spin;
    if (!origin_) origin_ = std::array<double, 3>{x, y, yaw};
    if (last_) {
      path += std::hypot(x - (*last_)[0], y - (*last_)[1]);
      if (t > (*last_)[3]) max_rate = std::max(max_rate, std::abs(wrap(yaw - (*last_)[2])) / (t - (*last_)[3]));
    }
    last_ = std::array<double, 4>{x, y, yaw, t};
    // 진실 → 출발 자세 원점 (map · odom 의 원점 = 출발 자세)
    const auto [x0, y0, yaw0] = *origin_;
    const double c = std::cos(yaw0), s = std::sin(yaw0), dx = x - x0, dy = y - y0;
    const double rx = c * dx + s * dy, ry = -s * dx + c * dy, ryaw = wrap(yaw - yaw0);
    const auto map = lookup("map", t);
    const auto odom = lookup("odom", t);
    if (!map || !odom) {
      ++missing;
      return;
    }
    Sample a{t, rx, ry, ryaw, map->translation.x, map->translation.y, math::yaw_of(map->rotation), 0, 0,
             odom->translation.x, odom->translation.y, odom->translation.z, math::yaw_of(odom->rotation), 0, spin};
    a.err = std::hypot(a.mx - rx, a.my - ry);
    a.yaw_err = wrap(a.myaw - ryaw) * 180.0 / M_PI;
    a.odom_err = std::hypot(a.ox - rx, a.oy - ry);
    samples.push_back(a);
  }

  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
  std::mutex mutex_;
  std::condition_variable cv_;
  double points_stamp_ = -1.0;
  std::optional<std::array<double, 3>> origin_;
  std::optional<std::array<double, 4>> last_;
};

std::optional<Json> read_engine_options(const std::string& bag) {
  srf::bag::Reader reader(bag);
  srf::bag::Message message;
  while (reader.next(message)) {
    if (message.channel->topic != rgbd_slam::ENGINE_OPTIONS_TOPIC) continue;
    const auto* codec = net::find_topic_type(message.channel->type);
    if (codec == nullptr) break;
    const auto decoded = codec->decode(message.data.data(), message.data.size());
    if (!decoded) break;
    return Json::parse(static_cast<const msgs::String*>(decoded.get())->data);
  }
  return std::nullopt;
}

double percentile(std::vector<double> v, double p) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size() - 1) + 0.5))];
}

std::string param_text(Context& context, const std::string& node, const std::string& name) {
  try {
    return param_to_string(context.parameters().get(node, name));
  } catch (const std::exception&) {
    return "-";
  }
}
}  // namespace

int main(int argc, char** argv) {
  const Args args(argc, argv);
  const std::string bag = args.get("--bag", std::string()), params_file = args.get("--params-file", std::string());
  const std::string icp_params_file = args.get("--icp-params", std::string());
  if (args.help() || bag.empty() || params_file.empty()) {
    std::printf("usage: rgbd_slam_replay --bag FILE.mcap --params-file configs/cartographer.yaml [--label NAME] [--csv OUT.csv] [--trajectory OUT.csv] [--icp-params configs/icp_odometry.yaml] [--icp-threads 4] [--seconds S]\n");
    return bag.empty() || params_file.empty() ? 2 : 0;
  }
  const std::string label = args.get("--label", std::filesystem::path(params_file).stem().string());
  const auto icp_threads = static_cast<std::int64_t>(args.get("--icp-threads", 4));
  const double seconds = args.get("--seconds", 0.0);
  srf_map::register_codecs();

  const auto info = read_engine_options(bag);
  if (!info) {
    std::fprintf(stderr, "[replay] %s 에 %s 가 없다 (rgbd_slam_simulator --record 로 담은 파일인가?)\n", bag.c_str(), rgbd_slam::ENGINE_OPTIONS_TOPIC);
    return 1;
  }
  rgbd_slam::EngineOptions engine_options = rgbd_slam::engine_options_from_json(*info);
  engine_options.drivers = false;
  engine_options.slam = true;
  const auto maps = std::filesystem::temp_directory_path() / "rgbd_slam_replay_maps";  // 지도 노드가 볼 폴더 (재생은 저장하지 않는다)
  std::filesystem::create_directories(maps);
  engine_options.maps_directory = maps.string();

  Context::Options options;
  auto clock = std::make_shared<SimulatedTimeSource>();
  options.time_source = clock;
  options.executor_threads = 0;
  options.name = "rgbd_slam_replay";
  auto cartographer = load_parameters(params_file);
  cartographer["loop.synchronous"] = true;
  options.parameters["cartographer_node"] = cartographer;
  if (!engine_options.lidar) options.parameters["point_cloud_reconstruction"] = {{"cloud_topic", std::string(kReconstructionInput)}};
  if (!engine_options.wheel_odom) {
    // --icp-params: 몸에 맞는 파일 (RealSense = configs/icp_odometry.yaml, handheld_lidar = configs/icp_odometry_lidar.yaml), 없으면 노드 기본값
    auto icp = icp_params_file.empty() ? decltype(cartographer){} : load_parameters(icp_params_file);
    icp["threads"] = icp_threads;  // 일꾼 수는 늘 고정 (더하는 차례 → 결정적)
    options.parameters["icp_odometry"] = icp;
  }
  Context context(options);
  double integrate_period = 0.2;
  int clouds = 0;
  double first_cloud = -1.0, last_cloud = -1.0;  // 기록 시각 — 구름 Hz (렌더가 느린 월드는 낮다)
  std::vector<double> cloud_ms;
  const auto wall_start = Clock::now();
  std::unique_ptr<ReplayNode> replay;
  int matched = 0, rejected = 0;
  std::size_t loops = 0;
  std::string tsdf_device = "-";
  {
    rgbd_slam::Engine engine(context, engine_options, {});
    replay = std::make_unique<ReplayNode>(context, engine_options.lidar ? std::string() : engine_options.camera_points_topic);
    if (const auto unused = context.parameters().unused_overrides(); !unused.empty()) {  // --params-file 의 오타 (선언되지 않은 키)
      for (const auto& name : unused) std::fprintf(stderr, "[replay] 쓰이지 않은 파라미터: %s\n", name.c_str());
      return 1;
    }
    if (!engine_options.lidar) integrate_period = std::get<double>(context.parameters().get("point_cloud_reconstruction", "integrate_period"));

    std::set<std::string> camera_topics;
    if (engine_options.cameras.empty()) camera_topics.insert(engine_options.camera_points_topic);
    for (const auto& c : engine_options.cameras) camera_topics.insert(c + "/depth/color/points");
    // tf_static · robot_description 은 엔진 (robot_state_publisher · 손 높이) 이 다시 낸다 — tf 는 바퀴 odom (터틀봇) 만 쓴다. 실기 기록의 tf 는 그날 돈 SLAM 의 결과라 안 낸다
    std::set<std::string> played{"sim/truth"};
    if (engine_options.wheel_odom) played.insert(srf_tf::TF_TOPIC_NAME);
    double last_integrated = -1.0;
    srf::bag::Reader reader(bag);
    srf::bag::Message message;
    std::optional<std::uint64_t> first;
    while (reader.next(message)) {
      const auto& channel = *message.channel;
      const bool camera = camera_topics.count(channel.topic) != 0;
      if (!camera && played.count(channel.topic) == 0) continue;
      if (!first) first = message.log_time;
      if (seconds > 0.0 && static_cast<double>(message.log_time - *first) * 1e-9 > seconds) break;
      const auto* codec = net::find_topic_type(channel.type);
      if (codec == nullptr || channel.message_encoding != "srf") continue;
      auto decoded = codec->decode(message.data.data(), message.data.size());
      if (!decoded) continue;
      const auto t0 = Clock::now();
      clock->set(static_cast<double>(message.log_time) * 1e-9);  // 타이머 (tf 내기 · 지도 내기 · 합치기 timeout) 가 여기서 돈다
      codec->publish(context.topics(), channel.topic, std::move(decoded), camera ? QOS_SENSOR_DATA : (channel.topic == srf_tf::TF_TOPIC_NAME ? QOS_TF : QOS_DEFAULT));
      // 재구성 입력: 다른 구독자 (ICP · 시각 오도메트리 · 합치기) 가 이 메시지를 다 처리한 뒤 넣고, 쌓을 장이면 points → cartographer 까지 기다린다
      auto pending = std::move(replay->forward_);
      replay->forward_.clear();
      for (auto& cloud : pending) {
        const double stamp = cloud.header.stamp;
        const bool integrate = !replay->idle && !(last_integrated >= 0.0 && stamp >= last_integrated && stamp - last_integrated < integrate_period);  // 재구성 노드의 on_cloud 와 같은 솎기
        if (integrate) last_integrated = stamp;
        context.topics().publish(kReconstructionInput, std::move(cloud), QOS_SENSOR_DATA);
        if (integrate && !replay->wait_points(stamp, 120.0)) {
          std::fprintf(stderr, "[replay] t=%.3f 재구성 노드가 points 를 내지 않았다 (120 s)\n", stamp);
          return 1;
        }
      }
      if (camera) {
        ++clouds;
        last_cloud = static_cast<double>(message.log_time) * 1e-9;
        if (first_cloud < 0.0) first_cloud = last_cloud;
        cloud_ms.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
      }
    }
    if (const auto* slam = engine.find<srf_cartographer::CartographerNode>()) matched = slam->scans(), rejected = slam->rejected(), loops = slam->loop_closures();
    if (const auto* surface = engine.find<srf_point_cloud_reconstruction::PointCloudReconstructionNode>()) tsdf_device = surface->stats().device;
  }  // 엔진을 지운다 (재구성의 일하는 스레드까지 끝난다)
  const double wall = std::chrono::duration<double>(Clock::now() - wall_start).count();
  rusage usage{};
  getrusage(RUSAGE_SELF, &usage);
  const double cpu = static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec) + 1e-6 * static_cast<double>(usage.ru_utime.tv_usec + usage.ru_stime.tv_usec);

  const auto& s = replay->samples;
  if (s.empty()) {
    std::fprintf(stderr, "[replay] 표본이 없다 (map → base_footprint TF 가 안 나왔다)\n");
    return 1;
  }
  double sum = 0, worst = 0, yaw_sum = 0, yaw_worst = 0, z_max = 0, diverge = -1, spin_sum = 0, spin_worst = 0;
  int spins = 0;
  for (const auto& a : s) {
    sum += a.err, worst = std::max(worst, a.err), yaw_sum += std::abs(a.yaw_err), yaw_worst = std::max(yaw_worst, std::abs(a.yaw_err));
    z_max = std::max(z_max, std::abs(a.oz));
    if (diverge < 0 && a.err > 1.0) diverge = a.t - s.front().t;
    if (a.spin) spin_sum += std::abs(a.yaw_err), spin_worst = std::max(spin_worst, std::abs(a.yaw_err)), ++spins;
  }
  const auto& end = s.back();
  const double n = static_cast<double>(s.size());
  const double drift = replay->path > 0 ? 100.0 * end.odom_err / replay->path : 0.0;
  const double cloud_hz = last_cloud > first_cloud ? (clouds - 1) / (last_cloud - first_cloud) : 0.0;
  const double rot_max = replay->max_rate * 180.0 / M_PI, spin_mean = spins > 0 ? spin_sum / spins : 0.0;
  const std::string body = (*info)["body"].as_string("?"), world = (*info)["world"].as_string("office");
  char deterministic[640];
  std::snprintf(deterministic, sizeof(deterministic),
                "map_mean=%.4f map_max=%.4f map_final=%.4f yaw_mean=%.3f yaw_max=%.3f diverge_t=%.1f odom_drift_pct=%.3f odom_final=%.4f odom_z_max=%.4f odom_z_final=%.4f "
                "rot_max_dps=%.1f spin_yaw_mean=%.3f spin_yaw_max=%.3f spin_samples=%d path=%.2f samples=%zu missing=%d cloud_hz=%.2f matched=%d rejected=%d loops=%zu",
                sum / n, worst, end.err, yaw_sum / n, yaw_worst, diverge, drift, end.odom_err, z_max, std::abs(end.oz), rot_max, spin_mean, spin_worst, spins, replay->path, s.size(),
                replay->missing, cloud_hz, matched, rejected, loops);
  double mean_ms = 0;
  for (double v : cloud_ms) mean_ms += v;
  mean_ms = cloud_ms.empty() ? 0 : mean_ms / static_cast<double>(cloud_ms.size());
  const double p95 = percentile(cloud_ms, 0.95), cpu_pct = wall > 0 ? 100.0 * cpu / wall : 0.0;
  const std::string plugins = param_text(context, "cartographer_node", "sampler.plugin") + "," + param_text(context, "cartographer_node", "submap.plugin") + "," +
                              param_text(context, "cartographer_node", "matcher.plugin") + "," + param_text(context, "cartographer_node", "loop.plugin") + ",refiner=" +
                              param_text(context, "cartographer_node", "refiner.plugins") + ",reloc=" + param_text(context, "cartographer_node", "relocalize_after_rejects");
  const std::string devices = "matcher=" + param_text(context, "cartographer_node", "matcher.tracking_device") + "/" +
                              param_text(context, "cartographer_node", "matcher.relocalization_device") + " tsdf=" + param_text(context, "point_cloud_reconstruction", "device") + "→" + tsdf_device +
                              (engine_options.wheel_odom ? std::string(" odom=wheel") : " icp=cpu*" + std::to_string(icp_threads) + " icp_params=" + (icp_params_file.empty() ? std::string("-") : std::filesystem::path(icp_params_file).filename().string()));
  const std::string bag_name = std::filesystem::path(bag).filename().string();
  std::printf("RESULT label=%s bag=%s world=%s body=%s | %s | ms_mean=%.1f ms_p95=%.1f clouds=%d wall=%.1f cpu=%.0f%% devices=[%s] plugins=[%s]\n", label.c_str(), bag_name.c_str(),
              world.c_str(), body.c_str(), deterministic, mean_ms, p95, clouds, wall, cpu_pct, devices.c_str(), plugins.c_str());
  if (const auto csv = args.value("--csv")) {
    const bool fresh = !std::filesystem::exists(*csv);
    std::ofstream out(*csv, std::ios::app);
    if (fresh)
      out << "label,bag,world,body,map_mean,map_max,map_final,yaw_mean,yaw_max,diverge_t,odom_drift_pct,odom_final,odom_z_max,odom_z_final,rot_max_dps,spin_yaw_mean,spin_yaw_max,"
             "spin_samples,path,samples,missing,cloud_hz,matched,rejected,loops,ms_mean,ms_p95,clouds,wall,cpu_pct\n";
    char row[1024];
    std::snprintf(row, sizeof(row), "%s,%s,%s,%s,%.4f,%.4f,%.4f,%.3f,%.3f,%.1f,%.3f,%.4f,%.4f,%.4f,%.1f,%.3f,%.3f,%d,%.2f,%zu,%d,%.2f,%d,%d,%zu,%.1f,%.1f,%d,%.1f,%.0f\n", label.c_str(),
                  bag_name.c_str(), world.c_str(), body.c_str(), sum / n, worst, end.err, yaw_sum / n, yaw_worst, diverge, drift, end.odom_err, z_max, std::abs(end.oz), rot_max,
                  spin_mean, spin_worst, spins, replay->path, s.size(), replay->missing, cloud_hz, matched, rejected, loops, mean_ms, p95, clouds, wall, cpu_pct);
    out << row;
  }
  if (const auto path = args.value("--trajectory")) {  // 표본마다 (시간 칸 없음 — 두 번 돌려 파일이 같아야 한다)
    std::ofstream out(*path);
    out << "t,truth_x,truth_y,truth_yaw,map_x,map_y,map_yaw,err,yaw_err_deg,odom_x,odom_y,odom_z,odom_yaw,odom_err,spin\n";
    char row[512];
    for (const auto& a : s) {
      std::snprintf(row, sizeof(row), "%.4f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f,%.6f,%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%d\n", a.t, a.tx, a.ty, a.tyaw, a.mx, a.my, a.myaw, a.err, a.yaw_err,
                    a.ox, a.oy, a.oz, a.oyaw, a.odom_err, a.spin ? 1 : 0);
      out << row;
    }
  }
  return 0;
}
