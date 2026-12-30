// 시뮬레이터 (실기처럼: 로봇 프로세스) 에 다른 프로세스로 붙어, 사람이 걷는 동안 SLAM 이 얼마나 맞는지 잰다 — sim.sh 가 띄운다.
//   진실 (sim/truth, 월드 좌표) 을 출발 자리를 원점으로 옮겨 map → base_footprint (SLAM 추정) 와 비교한다: 오차 (m) 의 평균 · 최대 · 마지막, yaw 오차.
//   --seconds N  재는 시간 (벽시계, 기본 120)   --stats 1 초마다 한 줄    --start X,Y  시뮬레이터의 출발 자리 (기본 0.02,0.02)
//   끝에 오차가 --max-err (m, 기본 1.0) 안인지로 성공 · 실패를 낸다.
//   --cloud TOPIC  그 점구름이 실제로 몇 Hz · 몇 점으로 오나 (시뮬레이션 시각 기준) 를 요약에 낸다 (예: livox/lidar · merged/pointcloud)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/app.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_map/codecs.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;

struct Pose {
  double x = 0.0, y = 0.0, yaw = 0.0;
};
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

class Checker final : public Node {
 public:
  Checker(Context& context, const std::string& cloud_topic) : Node(context, "rgbd_slam_walk_check"), listener_(buffer_, *this) {
    if (!cloud_topic.empty())
      subscribe<msgs::PointCloud2>(cloud_topic, [this](const msgs::PointCloud2& m) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (clouds == 0) first_cloud = m.header.stamp;
        last_cloud = m.header.stamp, ++clouds, cloud_points += m.width;
      }, QOS_SENSOR_DATA);
    subscribe<msgs::String>("sim/truth", [this](const msgs::String& m) {
      const auto json = Json::parse(m.data);
      if (!json) return;
      std::lock_guard<std::mutex> lock(mutex_);
      truth = Pose{(*json)["robot"]["x"].as_double(), (*json)["robot"]["y"].as_double(), (*json)["robot"]["yaw"].as_double()};
      laps = static_cast<int>((*json)["walk"]["laps"].as_double());
    });
  }
  [[nodiscard]] std::optional<Pose> in_map() { return in("map"); }
  [[nodiscard]] std::optional<Pose> in_odom() { return in("odom"); }  // odometry (ICP · 바퀴) 만의 추정 — 흐름 (drift) 을 잰다
  [[nodiscard]] std::optional<Pose> in(const std::string& frame) {
    try {
      const auto t = buffer_.lookup_transform(frame, "base_footprint").transform;
      return Pose{t.translation.x, t.translation.y, math::yaw_of(t.rotation)};
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }
  std::mutex mutex_;
  std::optional<Pose> truth;
  int laps = 0;
  std::uint64_t clouds = 0, cloud_points = 0;
  double first_cloud = 0.0, last_cloud = 0.0;

 private:
  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
};
}  // namespace

int main(int argc, char** argv) {
  Args args(argc, argv);
  if (args.help()) return std::printf("usage: rgbd_slam_walk_check [--server HOST:PORT] …   붙을 App, 안 주면 127.0.0.1:9000. 나머지 옵션은 이 소스의 맨 위 주석\n"), 0;
  const std::string robot = args.get("--server", std::string("127.0.0.1:9000"));
  const double seconds = args.get("--seconds", 120.0), max_err = args.get("--max-err", 1.0);
  const std::string cloud_topic = args.get("--cloud", std::string());
  double sx = 0.02, sy = 0.02;
  if (const auto start = args.value("--start")) std::sscanf(start->c_str(), "%lf,%lf", &sx, &sy);
  srf_map::register_codecs();
  net::PeerNetworkOptions network;
  network.name = "rgbd_slam_walk_check";
  network.servers = {robot};
  network.security = false;  // 붙는 앱 (개발 중) 이 끈 것과 같게
  Checker* checker = nullptr;
  App app([&checker, &cloud_topic](Context& context) {
    std::vector<std::unique_ptr<Node>> nodes;
    auto node = std::make_unique<Checker>(context, cloud_topic);
    checker = node.get();
    nodes.push_back(std::move(node));
    return nodes;
  }, network);
  auto& c = *checker;
  const auto now = [] { return std::chrono::steady_clock::now(); };
  const auto limit = now() + std::chrono::seconds(60);
  const auto have_truth = [&c] {
    std::lock_guard<std::mutex> lock(c.mutex_);
    return c.truth.has_value();
  };
  while (now() < limit && !have_truth()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!have_truth()) {
    std::printf("[FAIL] 시뮬레이터에 붙지 못했다 (sim/truth 가 안 온다)\n");
    return 1;
  }
  std::printf("%6s %6s | %-19s | %-19s | %6s %6s | %6s\n", "t(s)", "lap", "truth x y yaw", "map   x y yaw", "err m", "yaw°", "odom m");
  double sum = 0.0, worst = 0.0, last = 0.0, odom_sum = 0.0, odom_worst = 0.0, odom_last = 0.0;
  int odom_count = 0;
  int count = 0, missing = 0;
  const auto begin = now();
  for (int second = 1; now() - begin < std::chrono::duration<double>(seconds); ++second) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    std::optional<Pose> truth;
    int laps = 0;
    {
      std::lock_guard<std::mutex> lock(c.mutex_);
      truth = c.truth, laps = c.laps;
    }
    const auto estimate = c.in_map();
    if (!truth || !estimate) {
      ++missing;
      continue;
    }
    // 진실 → 출발 자리 원점 (map 의 원점 = 출발 자세)
    const double dx = truth->x - sx, dy = truth->y - sy, rx = dx * std::cos(0.0) + dy * std::sin(0.0), ry = -dx * std::sin(0.0) + dy * std::cos(0.0);
    const double err = std::hypot(estimate->x - rx, estimate->y - ry), yaw_err = wrap(estimate->yaw - truth->yaw) * 180.0 / M_PI;
    sum += err, worst = std::max(worst, err), last = err, ++count;
    const auto odom = c.in_odom();  // odom 원점도 출발 자세 (ICP 는 첫 장에서 시작)
    const double odom_err = odom ? std::hypot(odom->x - rx, odom->y - ry) : -1.0;
    if (odom) odom_sum += odom_err, odom_worst = std::max(odom_worst, odom_err), odom_last = odom_err, ++odom_count;
    std::printf("%6d %6d | %6.2f %6.2f %6.1f° | %6.2f %6.2f %6.1f° | %6.2f %6.1f | %6.2f\n", second, laps, rx, ry, truth->yaw * 180.0 / M_PI, estimate->x, estimate->y, estimate->yaw * 180.0 / M_PI, err,
                yaw_err, odom_err);
    std::fflush(stdout);
  }
  if (count == 0) {
    std::printf("[FAIL] map → base_footprint TF 가 안 온다 (cartographer 가 안 떴다?)\n");
    return 1;
  }
  std::printf("요약: 표본 %d (TF 없음 %d) · 위치 오차 평균 %.2f m · 최대 %.2f m · 마지막 %.2f m\n", count, missing, sum / count, worst, last);
  {
    std::lock_guard<std::mutex> lock(c.mutex_);
    if (c.clouds > 1)
      std::printf("구름 %s: %llu 장 · %.2f Hz (시뮬레이션 시각) · 장마다 점 평균 %.0f\n", cloud_topic.c_str(), static_cast<unsigned long long>(c.clouds),
                  static_cast<double>(c.clouds - 1) / std::max(1e-9, c.last_cloud - c.first_cloud), static_cast<double>(c.cloud_points) / static_cast<double>(c.clouds));
  }
  if (odom_count > 0) std::printf("odom (SLAM 보정 없이) 오차: 평균 %.2f m · 최대 %.2f m · 마지막 %.2f m\n", odom_sum / odom_count, odom_worst, odom_last);
  const bool ok = worst < max_err;
  std::printf("%s 최대 오차 %.2f m < %.2f m\n", ok ? "[ OK ]" : "[FAIL]", worst, max_err);
  return ok ? 0 : 1;
}
