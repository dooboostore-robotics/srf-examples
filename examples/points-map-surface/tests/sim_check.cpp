// 이 ws 의 시뮬레이터 (실기처럼: 로봇 프로세스) 에 다른 프로세스로 붙어 본다 — sim.sh 가 띄운다.
//   새 장소에서 지도를 만든다 (--slam): 제자리에서 한 바퀴 돌고 조금 나아간 뒤 지도를 저장한다.
//   확인: points · map_surface · map 이 흐른다 / 진실값 (sim/truth) 과 map 좌표의 움직임이 같다 / 저장한 폴더에 map.yaml · surface.ply 가 있다
//         / 주행 (8): SLAM 지도 위에서 navigate_to_pose 로 1 ~ 1.5 m 떨어진 빈 곳에 간다 (드론은 높이를 지킨다)
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/app.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_map/codecs.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;

struct Pose {
  double x = 0.0, y = 0.0, yaw = 0.0, z = 0.0;
};

class Checker final : public Node {
 public:
  explicit Checker(Context& context) : Node(context, "points_map_surface_check"), listener_(buffer_, *this) {
    subscribe<msgs::PointCloud2>(POINTS_TOPIC_NAME, [this](const msgs::PointCloud2& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++points_count, points_frame = m.header.frame_id, points_size = m.width * m.height;
    }, QOS_SENSOR_DATA);
    subscribe<msgs::PointCloud2>(MAP_SURFACE_TOPIC_NAME, [this](const msgs::PointCloud2& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++surface_count, surface_frame = m.header.frame_id, surface_size = m.width * m.height;
      std::vector<std::array<std::uint8_t, 3>> colors;
      if (!read_cloud(m, surface, colors)) surface.clear();
    }, QOS_SENSOR_DATA);
    subscribe<msgs::PointCloud2>("lidar/points", [this](const msgs::PointCloud2& m) {
      std::vector<std::array<std::uint8_t, 3>> colors;
      std::lock_guard<std::mutex> lock(mutex_);
      if (!read_cloud(m, lidar, colors)) lidar.clear();
    }, QOS_SENSOR_DATA);
    subscribe<msgs::OccupancyGrid>("map", [this](const msgs::OccupancyGrid& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++map_count, map_cells = 0, map_free = 0;
      for (const auto v : m.data) map_cells += v >= 0, map_free += v >= 0 && v < 35;
    }, QOS_LATCHED);
    subscribe<msgs::OccupancyGrid>("global_costmap/costmap", [this](const msgs::OccupancyGrid& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      costmap = m;
    }, QOS_LATCHED);
    subscribe<msgs::String>("sim/truth", [this](const msgs::String& m) {
      const auto json = Json::parse(m.data);
      if (!json) return;
      std::lock_guard<std::mutex> lock(mutex_);
      truth = Pose{(*json)["robot"]["x"].as_double(), (*json)["robot"]["y"].as_double(), (*json)["robot"]["yaw"].as_double(), (*json)["robot"]["z"].as_double()};
    });
  }

  [[nodiscard]] std::optional<Pose> in_map() {
    try {
      const auto t = buffer_.lookup_transform("map", "base_footprint").transform;
      return Pose{t.translation.x, t.translation.y, math::yaw_of(t.rotation)};
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }

  void drive(double linear, double angular, double seconds, double vertical = 0.0) {
    msgs::Twist twist;
    twist.linear.x = linear, twist.angular.z = angular, twist.linear.z = vertical;
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      publish("cmd_vel_teleop", twist, QOS_COMMAND);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    publish("cmd_vel_teleop", msgs::Twist{}, QOS_COMMAND);
  }

  std::mutex mutex_;
  std::size_t points_count = 0, surface_count = 0, map_count = 0, points_size = 0, surface_size = 0, map_cells = 0, map_free = 0;
  std::string points_frame, surface_frame;
  std::vector<std::array<float, 3>> surface;  // 마지막 map_surface 의 점
  std::vector<std::array<float, 3>> lidar;    // 마지막 lidar/points (센서 좌표)
  std::optional<Pose> truth;
  msgs::OccupancyGrid costmap;  // 마지막 global_costmap (0 빈 칸 · 1 ~ 100 비용 · -1 모름)

 private:
  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
};

int failures = 0;
void check(bool ok, const std::string& what) {
  std::printf("%s %s\n", ok ? "[ OK ]" : "[FAIL]", what.c_str());
  failures += !ok;
}
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
}  // namespace

int main(int argc, char** argv) {
  Args args(argc, argv);
  if (args.help()) return std::printf("usage: points_map_surface_sim_check [--server HOST:PORT] …   붙을 App, 안 주면 127.0.0.1:9000. 나머지 옵션은 이 소스의 맨 위 주석\n"), 0;
  const std::string robot = args.get("--server", std::string("127.0.0.1:9000"));
  const std::filesystem::path maps = args.get("--maps", std::string("."));
  const std::string name = "points_map_surface";
  srf_map::register_codecs();
  srf_nav::register_codecs();  // navigate_to_pose 액션을 로봇으로 보낸다
  net::PeerNetworkOptions network;
  network.name = "points_map_surface_check";
  network.servers = {robot};
  network.security = false;  // 붙는 앱 (개발 중) 이 끈 것과 같게
  Checker* checker = nullptr;
  App app([&checker](Context& context) {
    std::vector<std::unique_ptr<Node>> nodes;
    auto node = std::make_unique<Checker>(context);
    checker = node.get();
    nodes.push_back(std::move(node));
    return nodes;
  }, network);
  auto& c = *checker;
  const auto wait_for = [](double seconds, const auto& ready) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      if (ready()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    return ready();
  };
  const auto truth = [&c] { std::lock_guard<std::mutex> lock(c.mutex_); return c.truth; };

  // 1) 로봇이 떠서 위치를 잡았나 (map → base_footprint · 진실값)
  check(wait_for(60.0, [&] { return c.in_map().has_value() && truth().has_value(); }), "로봇에 붙었다: map → base_footprint TF 와 진실값이 온다");
  if (failures) return 1;
  const Pose map0 = *c.in_map(), truth0 = *truth();

  // --drift: 한 바퀴 돌고 네모로 돌아다니며 (시야 좁은 카메라가 벽 한 면만 볼 때가 많다) map 자세가 진실에서 얼마나 벗어나나 잰다 — 튜닝용, 다른 확인은 건너뛴다.
  //   --tw · --rw: cartographer 의 translation · rotation_delta_cost_weight 를 먼저 바꾼다
  if (args.flag("--drift")) {
    using namespace msgs::rcl_interfaces;
    SetParametersRequest request;
    for (const auto& [flag, name] : {std::pair{"--tw", "matcher.translation_delta_cost_weight"}, std::pair{"--rw", "matcher.rotation_delta_cost_weight"}}) {
      if (!args.value(flag)) continue;
      msgs::rcl_interfaces::Parameter parameter;
      parameter.name = name;
      parameter.value = srf_engine::parameter_value_message(ParamValue{args.get(flag, 0.0)});
      request.parameters.push_back(std::move(parameter));
    }
    if (args.value("--wall-lock")) {  // 벽 방향으로 방향 잡기 (wall_yaw_lock) 를 켜고 끈다: --wall-lock 1|0
      msgs::rcl_interfaces::Parameter parameter;
      parameter.name = "wall_yaw_lock";
      parameter.value = srf_engine::parameter_value_message(ParamValue{args.get("--wall-lock", 0) != 0});
      request.parameters.push_back(std::move(parameter));
    }
    if (!request.parameters.empty()) (void)c.call_service<SetParametersRequest, SetParametersResponse>("cartographer_node/set_parameters", request);
    const auto relative = [](const Pose& from, const Pose& to) {  // from 좌표에서 본 to
      const double dx = to.x - from.x, dy = to.y - from.y, cs = std::cos(from.yaw), sn = std::sin(from.yaw);
      return Pose{cs * dx + sn * dy, -sn * dx + cs * dy, wrap(to.yaw - from.yaw)};
    };
    double worst = 0.0, worst_yaw = 0.0, last = 0.0, last_yaw = 0.0;
    const auto leg = [&](double linear, double angular, double seconds) {
      for (double t = 0.0; t < seconds; t += 0.5) {
        c.drive(linear, angular, 0.5);
        const auto m = c.in_map();
        const auto tr = truth();
        if (!m || !tr) continue;
        const Pose a = relative(map0, *m), b = relative(truth0, *tr);
        last = std::hypot(a.x - b.x, a.y - b.y), last_yaw = std::abs(wrap(a.yaw - b.yaw));
        worst = std::max(worst, last), worst_yaw = std::max(worst_yaw, last_yaw);
      }
    };
    leg(0.0, 0.5, 14.0);
    for (int lap = 0; lap < 2; ++lap)
      for (int side = 0; side < 4; ++side) leg(0.15, 0.0, 5.0), leg(0.0, 0.6, math::kPi / 2 / 0.6);
    // 제자리에서 양쪽으로 두 바퀴씩 (--spins N 번): 돌수록 방향이 틀어지나 — 선 뒤 (2 s) 의 오차만 믿는다 (도는 중에는 진실값이 늦다)
    for (int spin = 0; spin < args.get("--spins", 0); ++spin)
      for (const double rate : {0.6, -0.6}) {
        leg(0.0, rate, 4 * math::kPi / 0.6);
        c.drive(0.0, 0.0, 2.0), leg(0.0, 0.0, 0.5);
        std::printf("  선 뒤 (%+.1f rad/s × 2 바퀴): %.3f m · %.1f°\n", rate, last, last_yaw * 180 / math::kPi);
      }
    c.drive(0.0, 0.0, 2.0), leg(0.0, 0.0, 0.5);
    std::printf("DRIFT 가장 큰 %.3f m · %.1f° / 끝 %.3f m · %.1f°\n", worst, worst_yaw * 180 / math::kPi, last, last_yaw * 180 / math::kPi);
    return 0;
  }

  // 2) 지도 만들기: 제자리에서 한 바퀴 남짓 (카메라가 둘레를 훑는다), 그리고 조금 앞으로
  c.drive(0.0, 0.5, 15.0);
  c.drive(0.08, 0.0, 4.0);
  std::this_thread::sleep_for(std::chrono::seconds(3));  // 멈추고 마지막 장 · 지도가 나오길

  {
    std::lock_guard<std::mutex> lock(c.mutex_);
    std::printf("       points %zu 장 (마지막 %zu 점, %s) · map_surface %zu 장 (마지막 %zu 점, %s) · map %zu 번 (아는 칸 %zu · 빈 칸 %zu)\n", c.points_count, c.points_size,
                c.points_frame.c_str(), c.surface_count, c.surface_size, c.surface_frame.c_str(), c.map_count, c.map_cells, c.map_free);
    check(c.points_count > 10 && c.points_size > 0, "points 가 흐른다");
    check(!c.points_frame.empty() && c.points_frame != "map", "points 는 센서 좌표다");
    check(c.surface_count > 10 && c.surface_size > 1000, "map_surface 가 쌓인다");
    check(c.surface_frame == "map", "map_surface 는 map 좌표다");
    check(c.map_count > 0 && c.map_cells > 200, "2D map 이 나온다");
    check(c.map_free > 200, "2D map 에 빈 칸이 있다 (라이다 없이도 — 클라우드 광선)");
  }

  // 3) 위치: 진실값이 움직인 만큼 map 좌표에서도 움직였나 (새 지도라 원점은 다르다 → 움직인 거리 · 돈 각도로 본다)
  const auto map1 = c.in_map();
  const auto truth1 = truth();
  check(map1.has_value() && truth1.has_value(), "움직인 뒤에도 위치가 나온다");
  if (map1 && truth1) {
    const double moved_map = std::hypot(map1->x - map0.x, map1->y - map0.y), moved_truth = std::hypot(truth1->x - truth0.x, truth1->y - truth0.y);
    const double turned_map = wrap(map1->yaw - map0.yaw), turned_truth = wrap(truth1->yaw - truth0.yaw);
    std::printf("       움직임: 진실 %.3f m · %.1f° / map %.3f m · %.1f°\n", moved_truth, turned_truth * 180 / math::kPi, moved_map, turned_map * 180 / math::kPi);
    check(moved_truth > 0.1, "로봇이 실제로 움직였다");
    check(std::abs(moved_map - moved_truth) < 0.05, "움직인 거리가 진실값과 5 cm 안");
    check(std::abs(wrap(turned_map - turned_truth)) < 3.0 * math::kPi / 180, "돈 각도가 진실값과 3° 안");
  }

  // 4) 저장: 2D 지도 옆에 3D 지도 (surface.ply)
  srf_map::SaveMapRequest save;
  save.map_url = name;
  bool saved = false;
  try {
    saved = c.call_service<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", save).result;
  } catch (const std::exception& error) {
    std::printf("       save_map: %s\n", error.what());
  }
  check(saved, "map_catalog/save_map 이 됐다");
  check(std::filesystem::exists(maps / name / "map.yaml") && std::filesystem::exists(maps / name / "map.pgm"), "map.yaml · map.pgm 이 저장됐다");
  const auto ply = maps / name / "surface.ply";
  const bool has_ply = std::filesystem::exists(ply);
  check(has_ply && std::filesystem::file_size(ply) > 10000, "surface.ply 가 저장됐다" + (has_ply ? " (" + std::to_string(std::filesystem::file_size(ply) / 1024) + " KB)" : std::string()));

  // 5) unload 하면 3D 지도도 사라지고, load 하면 surface.ply 에서 돌아온다
  const auto surface_points = [&c] {
    std::lock_guard<std::mutex> lock(c.mutex_);
    return c.surface_size;
  };
  try {
    c.call_service<srf_engine::msgs::Empty, srf_engine::msgs::Empty>("map_catalog/unload_map", srf_engine::msgs::Empty{});
    check(wait_for(10.0, [&] { return surface_points() == 0; }), "unload 하면 map_surface 가 빈다");
    const auto loaded = c.call_service<srf_map::LoadMapRequest, srf_map::LoadMapResponse>("map_catalog/load_map", srf_map::LoadMapRequest{name});
    check(loaded.result == srf_map::LoadMapResponse::RESULT_SUCCESS && wait_for(10.0, [&] { return surface_points() > 1000; }),
          "load 하면 map_surface 가 surface.ply 에서 돌아온다 (" + std::to_string(surface_points()) + " 점)");
  } catch (const std::exception& error) {
    std::printf("       unload · load: %s\n", error.what());
    check(false, "unload · load 서비스가 됐다");
  }

  // 6) 새 탐사는 빈 3D 지도에서 쌓고, SLAM 을 멈추면 3D 지도가 비고 멈춘 동안은 다시 쌓이지 않는다
  try {
    using srf_engine::msgs::Bool;
    using srf_engine::msgs::String;
    c.call_service<String, Bool>("map_catalog/set_slam_mode", String{"mapping"});
    check(wait_for(10.0, [&] { return surface_points() > 1000; }), "새 탐사에서 map_surface 가 다시 쌓인다");
    c.call_service<String, Bool>("map_catalog/set_slam_mode", String{"idle"});
    const bool emptied = wait_for(10.0, [&] { return surface_points() == 0; });
    std::this_thread::sleep_for(std::chrono::seconds(2));
    check(emptied && surface_points() == 0, "SLAM 을 멈추면 map_surface 가 비고, 멈춘 동안 다시 쌓이지 않는다");
  } catch (const std::exception& error) {
    std::printf("       set_slam_mode: %s\n", error.what());
    check(false, "set_slam_mode 서비스가 됐다");
  }

  // 8) 주행: SLAM 으로 지도를 다시 만들고 (제자리 한 바퀴) 1 ~ 1.5 m 떨어진 빈 곳을 navigate_to_pose 로 보낸다 — 도착하나, 드론은 높이를 지키나
  try {
    using srf_engine::msgs::Bool;
    using srf_engine::msgs::String;
    c.call_service<String, Bool>("map_catalog/set_slam_mode", String{"mapping"});
    c.drive(0.0, 0.5, 15.0);
    std::this_thread::sleep_for(std::chrono::seconds(3));
    const Pose from = *c.in_map(), truth_from = *truth();
    const bool flies = truth_from.z > 0.1;
    std::optional<std::array<double, 2>> goal;
    {  // 로봇 앞부터 30° 씩 좌우로: 둘레 0.2 m 가 global_costmap 에서 다 아는 칸이고 비용이 낮은 (< 50, 벽 팽창 꼬리까지만) 첫 자리
      std::lock_guard<std::mutex> lock(c.mutex_);
      const auto& g = c.costmap;
      const auto free_around = [&g](double x, double y) {
        if (g.info.resolution <= 0.0 || g.data.empty()) return false;
        const int r = static_cast<int>(std::ceil(0.2 / g.info.resolution));
        const int ci = static_cast<int>(std::floor((x - g.info.origin.position.x) / g.info.resolution));
        const int cj = static_cast<int>(std::floor((y - g.info.origin.position.y) / g.info.resolution));
        for (int j = cj - r; j <= cj + r; ++j)
          for (int i = ci - r; i <= ci + r; ++i)
            if (i < 0 || j < 0 || i >= static_cast<int>(g.info.width) || j >= static_cast<int>(g.info.height) || g.data[static_cast<std::size_t>(j) * g.info.width + i] < 0 ||
                g.data[static_cast<std::size_t>(j) * g.info.width + i] >= 50) return false;
        return true;
      };
      for (const double d : {1.5, 1.2, 1.0})
        for (int k = 0; k < 12 && !goal; ++k) {
          const double a = from.yaw + (k % 2 ? 1.0 : -1.0) * ((k + 1) / 2) * math::kPi / 6;
          if (free_around(from.x + d * std::cos(a), from.y + d * std::sin(a))) goal = std::array<double, 2>{from.x + d * std::cos(a), from.y + d * std::sin(a)};
        }
    }
    if (!goal) {
      std::lock_guard<std::mutex> lock(c.mutex_);
      std::size_t free = 0;
      for (const auto v : c.costmap.data) free += v == 0;
      std::printf("       global_costmap %u x %u (%.2f m 칸) · 빈 칸 %zu · 로봇 (map) (%.2f, %.2f)\n", c.costmap.info.width, c.costmap.info.height, c.costmap.info.resolution, free, from.x, from.y);
    }
    check(goal.has_value(), "global_costmap 에서 1 ~ 1.5 m 떨어진 빈 곳을 찾았다");
    if (goal) {
      ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> nav(c, srf_nav::NAVIGATE_TO_POSE_ACTION);
      srf_nav::NavigateToPoseGoal request;
      request.pose.header = msgs::Header{c.now(), "map"};
      request.pose.pose.position = {(*goal)[0], (*goal)[1], 0.0};  // Viz 처럼 높이 없는 2D 목표 (드론은 engine 이 지금 높이로 간다)
      request.pose.pose.orientation = math::from_yaw(std::atan2((*goal)[1] - from.y, (*goal)[0] - from.x));
      const auto began = std::chrono::steady_clock::now();
      const auto handle = nav.send_goal(request);
      double z_drift = 0.0;  // 가는 동안 높이가 가장 많이 바뀐 만큼 (진실값)
      while (handle->status() == GoalStatus::Accepted && std::chrono::steady_clock::now() - began < std::chrono::seconds(120)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (const auto t = truth()) z_drift = std::max(z_drift, std::abs(t->z - truth_from.z));
      }
      const GoalStatus status = handle->status();
      if (status == GoalStatus::Accepted) (void)handle->cancel();
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      const Pose at = *c.in_map(), truth_at = *truth();
      const double error = std::hypot(at.x - (*goal)[0], at.y - (*goal)[1]);
      std::printf("       목표 (map) (%.2f, %.2f) · 로봇에서 %.2f m · %.1f s · 상태 %d · 도착 오차 %.2f m · 진실 이동 %.2f m · 높이 %.2f → %.2f (가장 많이 %.2f)\n",
                  (*goal)[0], (*goal)[1], std::hypot((*goal)[0] - from.x, (*goal)[1] - from.y),
                  std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(), static_cast<int>(status), error,
                  std::hypot(truth_at.x - truth_from.x, truth_at.y - truth_from.y), truth_from.z, truth_at.z, z_drift);
      check(status == GoalStatus::Succeeded, "navigate_to_pose 가 성공했다");
      check(error < 0.3, "목표에 0.3 m 안으로 왔다");
      check(std::hypot(truth_at.x - truth_from.x, truth_at.y - truth_from.y) > 0.7, "진실값으로도 움직였다");
      if (flies) check(z_drift < 0.2, "드론이 가는 동안 높이를 지켰다 (20 cm 안)");
      if (flies) {  // 높이 있는 목표 (Viz 3D 탭에서 찍은 것): 온 자리로 0.5 m 낮춰 돌아간다
        request.pose.header.stamp = c.now();
        request.pose.pose.position = {from.x, from.y, truth_at.z - 0.5};
        const auto began3d = std::chrono::steady_clock::now();
        const auto back = nav.send_goal(request);
        while (back->status() == GoalStatus::Accepted && std::chrono::steady_clock::now() - began3d < std::chrono::seconds(120)) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (back->status() == GoalStatus::Accepted) (void)back->cancel();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        const Pose end = *c.in_map(), truth_end = *truth();
        std::printf("       3D 목표 (%.2f, %.2f, %.2f) · 상태 %d · 도착 오차 %.2f m · 높이 %.2f → %.2f\n", from.x, from.y, truth_at.z - 0.5, static_cast<int>(back->status()),
                    std::hypot(end.x - from.x, end.y - from.y), truth_at.z, truth_end.z);
        check(back->status() == GoalStatus::Succeeded && std::hypot(end.x - from.x, end.y - from.y) < 0.3, "높이 있는 목표에 도착했다");
        check(std::abs(truth_end.z - (truth_at.z - 0.5)) < 0.2, "목표 높이로 내려왔다 (20 cm 안)");
      }
    }
  } catch (const std::exception& error) {
    std::printf("       주행: %s\n", error.what());
    check(false, "주행 확인이 됐다");
  }

  app.shutdown();
  std::printf(failures ? "%d 개 실패\n" : "모두 통과\n", failures);
  return failures ? 1 : 0;
}
