// SLAM 시험: 떠 있는 시뮬레이터 (--slam) 에 붙어 진실값을 보며 텔레옵 (cmd_vel_teleop) 으로 방을 돌고, map 자세가 진실에서 얼마나 벗어나나 · 지도가 어떻게 나왔나 적는다.
//   srf_recycling_ws_slam_trial --server 127.0.0.1:9000 --out DIR [--laps 2] [--turns N (고리 대신: 세 자리에서 제자리로 N 바퀴씩, 방향을 바꿔 가며 — 설 때마다 오차)] [--params 이름=값,이름=값 (cartographer 의 double 파라미터를 먼저 바꾼다)]
//   DIR/pose.csv (t, 진실 x y yaw, map 에서 본 x y yaw — 둘 다 출발 자리 기준) · DIR/map.txt (머리줄 + 칸 값) — 세는 것은 slam_trial_report.py
// 센서 조합은 시뮬레이터를 띄울 때 정한다 (SRF_RECYCLING_WS_SLAM_SENSORS=lidar|camera|lidar+camera)
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/app.hpp"
#include "srf_map/codecs.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;

struct Pose {
  double x = 0.0, y = 0.0, yaw = 0.0;
};
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
Pose relative(const Pose& from, const Pose& to) {  // from 좌표에서 본 to
  const double dx = to.x - from.x, dy = to.y - from.y, cs = std::cos(from.yaw), sn = std::sin(from.yaw);
  return Pose{cs * dx + sn * dy, -sn * dx + cs * dy, wrap(to.yaw - from.yaw)};
}

class Trial final : public Node {
 public:
  explicit Trial(Context& context) : Node(context, "slam_trial"), listener_(buffer_, *this) {
    subscribe<msgs::OccupancyGrid>("map", [this](const msgs::OccupancyGrid& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      map = m;
    }, QOS_LATCHED);
    subscribe<msgs::PoseStamped>("recycling/truth_pose", [this](const msgs::PoseStamped& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      stamped_.push_back({m.header.stamp, Pose{m.pose.position.x, m.pose.position.y, math::yaw_of(m.pose.orientation)}});
      while (stamped_.size() > 1 && stamped_.front().first < m.header.stamp - 2.0) stamped_.pop_front();
    });
    subscribe<msgs::String>("recycling/truth", [this](const msgs::String& m) {
      const auto json = Json::parse(m.data);
      if (!json) return;
      std::lock_guard<std::mutex> lock(mutex_);
      truth_ = Pose{(*json)["robot"]["x"].as_double(), (*json)["robot"]["y"].as_double(), (*json)["robot"]["yaw"].as_double()};
    });
  }
  [[nodiscard]] std::optional<Pose> truth() {
    std::lock_guard<std::mutex> lock(mutex_);
    return truth_;
  }
  // 같은 시각의 (진실, map 자세): 0.3 s 전의 진실값 (TF 가 그 시각까지 와 있게) 과 그때의 TF
  [[nodiscard]] std::optional<std::pair<Pose, Pose>> at_same_time() {
    std::pair<double, Pose> sample;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = stamped_.rbegin();
      // 도장은 시뮬 시각이라 이 프로세스의 now() (벽시계) 와 못 견준다: 가장 새 표본보다 0.3 s 앞의 것
      while (it != stamped_.rend() && it->first > stamped_.back().first - 0.3) ++it;
      if (it == stamped_.rend()) return std::nullopt;
      sample = *it;
    }
    try {
      // map → odom 은 cartographer 가 갱신할 때만 나와 지난 시각 조회가 자주 실패한다: 가장 최근 보정 ∘ 그 시각의 odom 자세
      const auto c = buffer_.lookup_transform("map", "odom").transform;
      const auto t = buffer_.lookup_transform("odom", "base_footprint", sample.first).transform;
      const double yaw = math::yaw_of(c.rotation), cs = std::cos(yaw), sn = std::sin(yaw);
      return std::pair{sample.second, Pose{c.translation.x + cs * t.translation.x - sn * t.translation.y, c.translation.y + sn * t.translation.x + cs * t.translation.y,
                                           wrap(yaw + math::yaw_of(t.rotation))}};
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }
  [[nodiscard]] std::optional<Pose> in_map() {
    try {
      const auto t = buffer_.lookup_transform("map", "base_footprint").transform;
      return Pose{t.translation.x, t.translation.y, math::yaw_of(t.rotation)};
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }
  // 팔 자세 (joint1 ~ 4, rad): 손 조작 입력으로 낸다 (joint_state_mux 에서 가장 높은 우선순위)
  void arm(const std::vector<double>& joints) {
    msgs::JointState state;
    state.name = {"joint1", "joint2", "joint3", "joint4"};
    state.position = joints;
    publish(arm_topic, state, QOS_COMMAND);
  }
  std::string arm_topic = "arm_joint_command_teleop";
  void command(double linear, double angular) {
    msgs::Twist twist;
    twist.linear.x = linear, twist.angular.z = angular;
    publish("cmd_vel_teleop", twist, QOS_COMMAND);
  }
  std::mutex mutex_;
  msgs::OccupancyGrid map;

 private:
  std::optional<Pose> truth_;
  std::deque<std::pair<double, Pose>> stamped_;
  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
};
}  // namespace

int main(int argc, char** argv) {
  Args args(argc, argv);
  if (args.help()) return std::printf("usage: srf_recycling_ws_slam_trial [--server HOST:PORT] …   붙을 App, 안 주면 127.0.0.1:9000. 나머지 옵션은 이 소스의 맨 위 주석\n"), 0;
  srf_map::register_codecs();
  srf_nav::register_codecs();  // save_map 서비스 · navigate_to_pose 액션을 로봇으로 보낸다
  const std::string robot = args.get("--server", std::string("127.0.0.1:9000"));
  const std::filesystem::path out = args.get("--out", std::string("."));
  const int laps = args.get("--laps", 2);
  std::filesystem::create_directories(out);
  net::PeerNetworkOptions network;
  network.name = "slam_trial";
  network.servers = {robot};
  network.security = false;  // 붙는 앱 (개발 중) 이 끈 것과 같게
  Trial* trial = nullptr;
  App app([&trial](Context& context) {
    std::vector<std::unique_ptr<Node>> nodes;
    auto node = std::make_unique<Trial>(context);
    trial = node.get();
    nodes.push_back(std::move(node));
    return nodes;
  }, network);
  auto& c = *trial;
  for (int i = 0; i < 600 && !(c.in_map() && c.truth()); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  if (!c.in_map() || !c.truth()) {
    std::fprintf(stderr, "map → base_footprint TF 나 진실값 (recycling/truth) 이 안 온다\n");
    return 1;
  }
  if (const std::string params = args.get("--params", std::string()); !params.empty()) {
    using namespace msgs::rcl_interfaces;
    SetParametersRequest request;
    for (std::size_t from = 0; from < params.size();) {
      const std::size_t to = std::min(params.find(',', from), params.size()), eq = params.find('=', from);
      if (eq < to) {
        msgs::rcl_interfaces::Parameter parameter;
        parameter.name = params.substr(from, eq - from);
        parameter.value = srf_engine::parameter_value_message(ParamValue{std::stod(params.substr(eq + 1, to - eq - 1))});
        request.parameters.push_back(std::move(parameter));
      }
      from = to + 1;
    }
    (void)c.call_service<SetParametersRequest, SetParametersResponse>("cartographer_node/set_parameters", request);
  }
  const Pose map0 = *c.in_map(), truth0 = *c.truth();
  // --load NAME: 저장한 지도를 불러와 위치 잡기 (localization) 만 하며 같은 고리를 돈다. 새로 켠 시뮬레이터 (같은 출발 자리) 에서 —
  //   map0 를 불러오기 전에 잡았으므로 자세 오차는 그 지도의 원점 (SLAM 출발 자리) 기준의 절대 오차다
  if (const std::string load_name = args.get("--load", std::string()); !load_name.empty()) {
    try {
      const bool switched = c.call_service<msgs::String, msgs::Bool>("map_catalog/set_slam_mode", msgs::String{"localization"}).data;
      srf_map::LoadMapRequest load;
      load.map_url = load_name;
      const int loaded = c.call_service<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", load).result;
      std::printf("  위치 잡기 모드: %s · 지도 불러오기: %s\n", switched ? "됨" : "안 됨", loaded == srf_map::LoadMapResponse::RESULT_SUCCESS ? "됨" : "안 됨");
      if (!switched || loaded != srf_map::LoadMapResponse::RESULT_SUCCESS) return 1;
    } catch (const std::exception& error) {
      std::printf("  모드 · 지도: %s\n", error.what());
      return 1;
    }
    std::this_thread::sleep_for(std::chrono::seconds(3));
  }
  std::ofstream csv(out / "pose.csv");
  csv << "t,truth_x,truth_y,truth_yaw,map_x,map_y,map_yaw\n";
  const auto begin = std::chrono::steady_clock::now();
  const auto seconds = [&begin] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count(); };
  double worst = 0.0, worst_yaw = 0.0, last = 0.0, last_yaw = 0.0, next_log = 0.0, travelled = 0.0;
  Pose previous = truth0;
  const auto log = [&] {
    const auto m = c.in_map();
    const auto t = c.truth();
    if (!m || !t) return;
    travelled += std::hypot(t->x - previous.x, t->y - previous.y), previous = *t;
    if (seconds() < next_log) return;
    next_log = seconds() + 0.5;
    const auto pair = c.at_same_time();
    if (!pair) return;
    const Pose a = relative(map0, pair->second), b = relative(truth0, pair->first);
    last = std::hypot(a.x - b.x, a.y - b.y), last_yaw = std::abs(wrap(a.yaw - b.yaw));
    worst = std::max(worst, last), worst_yaw = std::max(worst_yaw, last_yaw);
    csv << seconds() << ',' << b.x << ',' << b.y << ',' << b.yaw << ',' << a.x << ',' << a.y << ',' << a.yaw << '\n';
  };
  const auto spin = [&](double duration) {  // 제자리에서 돈다 (0.5 rad/s)
    for (const double end = seconds() + duration; seconds() < end; std::this_thread::sleep_for(std::chrono::milliseconds(50))) c.command(0.0, 0.5), log();
  };
  int missed = 0;
  const auto go = [&](double x, double y) {  // 진실 자리를 보며 그 점으로: 방향이 틀리면 제자리에서 돌고, 맞으면 나아간다 (사람이 텔레옵 하듯)
    for (const double end = seconds() + 60.0; seconds() < end; std::this_thread::sleep_for(std::chrono::milliseconds(50))) {
      const Pose t = *c.truth();
      const double distance = std::hypot(x - t.x, y - t.y), error = wrap(std::atan2(y - t.y, x - t.x) - t.yaw);
      if (distance < 0.08) return;
      if (std::abs(error) > 0.25) c.command(0.0, error > 0 ? 0.6 : -0.6);
      else c.command(0.15, 1.5 * error);
      log();
    }
    ++missed;  // 막혔다 (collision_monitor · 벽)
  };
  // --arm q1,q2,q3,q4 [--hold 10]: 팔을 그 자세로 두고 서 있는다 (카메라에 자기 몸이 찍히는 자세에서 cartographer 가 뭘 빼나 — SRF_CARTOGRAPHER_EXCLUDE_DEBUG)
  if (const std::string pose = args.get("--arm", std::string()); !pose.empty()) {
    std::vector<double> joints;
    for (std::size_t at = 0; at < pose.size();) {
      const std::size_t end = std::min(pose.find(',', at), pose.size());
      joints.push_back(std::stod(pose.substr(at, end - at)));
      at = end + 1;
    }
    const double hold = args.get("--hold", 10.0);
    for (double t = 0.0; t < hold; t += 0.1) c.arm(joints), std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::printf("SLAM_TRIAL 팔 %s 로 %.0f s\n", pose.c_str(), hold);
    return 0;
  }
  // --pose q1,q2,q3,q4: 팔을 그 자세로 두고 (3 s) 시험한다 — 손목 카메라가 어디를 보느냐에 따라 SLAM 이 얼마나 달라지나
  if (const std::string pose = args.get("--pose", std::string()); !pose.empty()) {
    std::vector<double> joints;
    for (std::size_t at = 0; at < pose.size();) {
      const std::size_t end = std::min(pose.find(',', at), pose.size());
      joints.push_back(std::stod(pose.substr(at, end - at)));
      at = end + 1;
    }
    for (double t = 0.0; t < 3.0; t += 0.1) c.arm(joints), std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  const int turns = args.get("--turns", 0);
  if (turns > 0) {  // 제자리 회전 시험: 자리마다 왼쪽 N 바퀴 · 오른쪽 N 바퀴, 설 때마다 (2 s 뒤) 오차를 적는다 — 카메라만 쓸 때 돌면 틀어지나
    double worst_stop = 0.0, worst_stop_yaw = 0.0;
    const auto rotate = [&](double rate) {
      double turned = 0.0, before = c.truth()->yaw;
      for (const double end = seconds() + 120.0; seconds() < end && turned < turns * 2 * math::kPi; std::this_thread::sleep_for(std::chrono::milliseconds(50))) {
        c.command(0.0, rate), log();
        const double now = c.truth()->yaw;
        turned += std::abs(wrap(now - before)), before = now;
      }
      for (const double end = seconds() + 2.0; seconds() < end; std::this_thread::sleep_for(std::chrono::milliseconds(50))) c.command(0.0, 0.0);
      next_log = 0.0, log();
      worst_stop = std::max(worst_stop, last), worst_stop_yaw = std::max(worst_stop_yaw, last_yaw);
      std::printf("  선 뒤 (%+.1f rad/s × %d 바퀴): %.3f m · %.1f°\n", rate, turns, last, last_yaw * 180 / math::kPi);
    };
    const double rate = args.get("--rate", 0.6);
    for (const auto& [x, y] : std::vector<std::pair<double, double>>{{0.55, 0.55}, {1.10, 1.00}, {1.60, 1.40}}) go(x, y), rotate(rate), rotate(-rate);
    std::printf("SLAM_TRIAL 회전 %d 바퀴 × 6 · %.0f s · 선 뒤 오차 가장 큰 %.3f m · %.1f° / 끝 %.3f m · %.1f°\n", turns, seconds(), worst_stop, worst_stop_yaw * 180 / math::kPi, last, last_yaw * 180 / math::kPi);
  } else {
  spin(14.0);
  // 방 (recycling_facility: 0 ~ 2.3 × 0 ~ 2.0 m) 안, 벽에서 0.3 m 넘게 떨어진 곳만 지나는 고리
  const std::vector<std::pair<double, double>> loop{{0.55, 1.30}, {1.60, 1.40}, {1.70, 0.95}, {1.10, 0.90}, {0.60, 0.60}};
  for (int lap = 0; lap < laps; ++lap)
    for (const auto& [x, y] : loop) go(x, y);
  spin(14.0);
  for (const double end = seconds() + 3.0; seconds() < end; std::this_thread::sleep_for(std::chrono::milliseconds(50))) c.command(0.0, 0.0), log();  // 마지막 장 · 지도가 나오길
  }

  {
    std::lock_guard<std::mutex> lock(c.mutex_);
    const auto& m = c.map;
    std::ofstream file(out / "map.txt");
    // 머리줄: 폭 높이 해상도 원점 x y · 출발 자리 (map) x y yaw · 출발 자리 (진실) x y yaw
    file << m.info.width << ' ' << m.info.height << ' ' << m.info.resolution << ' ' << m.info.origin.position.x << ' ' << m.info.origin.position.y << ' ' << map0.x << ' ' << map0.y << ' '
         << map0.yaw << ' ' << truth0.x << ' ' << truth0.y << ' ' << truth0.yaw << '\n';
    for (const auto v : m.data) file << static_cast<int>(v) << ' ';
  }
  // --nav: 만든 지도를 저장하고 (--save 이름, 기본 trial) cartographer 를 localization 으로 바꾼 뒤, 방 안 네 곳을 navigate_to_pose 로 차례로 간다.
  //   도착은 진실값으로 잰다 (목표에서 얼마나 떨어져 섰나 · 그때 map 자세가 진실과 얼마나 다른가)
  if (!args.flag("--nav") && args.value("--save")) {  // 주행 시험 없이 지도만 저장
    srf_map::SaveMapRequest save;
    save.map_url = args.get("--save", std::string("trial"));
    bool saved = false;
    try {
      saved = c.call_service<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", save).result;
    } catch (const std::exception& error) {
      std::printf("  save_map: %s\n", error.what());
    }
    std::printf("  지도 저장 (%s): %s\n", save.map_url.c_str(), saved ? "됨" : "안 됨");
  }
  if (args.flag("--nav")) {
    srf_map::SaveMapRequest save;
    save.map_url = args.get("--save", std::string("trial"));
    if (!args.flag("--no-save")) {  // --no-save: 앞서 저장해 둔 지도를 새로 켠 로봇에서 불러와 본다 (--laps 0 과 같이)
      bool saved = false;
      try {
        saved = c.call_service<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", save).result;
      } catch (const std::exception& error) {
        std::printf("  save_map: %s\n", error.what());
      }
      std::printf("  지도 저장 (%s): %s\n", save.map_url.c_str(), saved ? "됨" : "안 됨");
    }
    // viz 의 stop SLAM → load 와 같은 순서: 위치 잡기 모드로 바꾸고 저장한 지도를 불러온다
    try {
      const bool switched = c.call_service<msgs::String, msgs::Bool>("map_catalog/set_slam_mode", msgs::String{"localization"}).data;
      srf_map::LoadMapRequest load;
      load.map_url = save.map_url;
      const int loaded = c.call_service<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", load).result;
      std::printf("  위치 잡기 모드: %s · 지도 불러오기: %s\n", switched ? "됨" : "안 됨", loaded == srf_map::LoadMapResponse::RESULT_SUCCESS ? "됨" : "안 됨");
    } catch (const std::exception& error) {
      std::printf("  모드 · 지도: %s\n", error.what());
    }
    std::this_thread::sleep_for(std::chrono::seconds(5));
    next_log = 0.0, log();
    std::printf("  불러온 뒤 map 자세 오차 %.3f m · %.1f°\n", last, last_yaw * 180 / math::kPi);
    ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> nav(c, srf_nav::NAVIGATE_TO_POSE_ACTION);
    int arrived = 0, sent = 0;
    for (const auto& [x, y] : std::vector<std::pair<double, double>>{{1.60, 1.40}, {0.60, 1.30}, {1.45, 0.90}, {0.60, 0.60}}) {  // 셋째는 (1.70, 0.90) 이었다: 거기서 넷째로 떠나는 호가 안쪽 기둥 (1.575, 0.455) 을 스쳐, 카메라만 쓸 때의 자세 오차 (5 ~ 13 cm) 면 절반쯤 닿아 멈췄다
      const Pose rel = relative(truth0, Pose{x, y, 0.0});  // 진실 좌표의 목표를 map 좌표로 (출발 자리를 기준으로)
      const double cs = std::cos(map0.yaw), sn = std::sin(map0.yaw);
      const double gx = map0.x + cs * rel.x - sn * rel.y, gy = map0.y + sn * rel.x + cs * rel.y;
      const Pose from = *c.in_map();
      srf_nav::NavigateToPoseGoal request;
      request.pose.header = msgs::Header{c.now(), "map"};
      request.pose.pose.position = {gx, gy, 0.0};
      request.pose.pose.orientation = math::from_yaw(std::atan2(gy - from.y, gx - from.x));
      const auto began = std::chrono::steady_clock::now();
      const auto handle = nav.send_goal(request);
      while (handle->status() == GoalStatus::Accepted && std::chrono::steady_clock::now() - began < std::chrono::seconds(90)) std::this_thread::sleep_for(std::chrono::milliseconds(100));
      GoalStatus status = handle->status();
      if (status == GoalStatus::Accepted) (void)handle->cancel();
      if (status == GoalStatus::Succeeded) {  // 끝났어도 결과의 error_code 가 0 이 아니면 실패다
        const auto result = handle->result(1.0);
        if (const auto* body = std::any_cast<srf_nav::NavigateToPoseResult>(&result.result); body && body->error_code != srf_nav::NavigateToPoseResult::NONE) {
          std::printf("  (결과 error_code %d %s)\n", body->error_code, body->error_msg.c_str());
          status = GoalStatus::Aborted;
        }
      }
      std::this_thread::sleep_for(std::chrono::seconds(2));
      next_log = 0.0, log();
      const Pose at = *c.truth();
      const double off = std::hypot(at.x - x, at.y - y);
      ++sent, arrived += status == GoalStatus::Succeeded && off < 0.3;
      std::printf("  목표 (%.2f, %.2f): %s · %.0f s · 목표에서 %.2f m (진실) · 그때 map 자세 오차 %.3f m · %.1f°\n", x, y,
                  status == GoalStatus::Succeeded ? "도착" : status == GoalStatus::Accepted ? "시간 넘김 (90 s)" : "실패", std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(), off, last, last_yaw * 180 / math::kPi);
    }
    std::printf("SLAM_TRIAL 네비게이션 %d / %d 도착 (목표에서 0.3 m 안)\n", arrived, sent);
  }
  if (turns == 0) std::printf("SLAM_TRIAL 주행 %.1f m · %.0f s · 못 간 점 %d · 자세 오차 가장 큰 %.3f m · %.1f° / 끝 %.3f m · %.1f°\n", travelled, seconds(), missed, worst, worst_yaw * 180 / math::kPi, last,
              last_yaw * 180 / math::kPi);
  return 0;
}
