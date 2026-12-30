// rgbd_slam_phone_align: 카메라에 묶은 폰의 각도 (base_link → imu_link) 와 시각 차이를 잰다 (계산은 phone_align.hpp).
//   녹화:   rgbd_slam_phone_align --bag F.mcap --config configs/real.yaml      기록의 카메라 구름을 ICP 에 다시 넣어 카메라의 회전을 얻는다
//   실시간: rgbd_slam_phone_align --server 127.0.0.1:9000 [--seconds 60]        SLAM 이 도는 앱 (rgbd_slam_real --phone 의 시작을 누른 뒤 · 시뮬레이터) 에 붙는다. 믿을 만하면 끝난다
//   하는 법: 폰을 단단히 묶고, 벽 · 가구가 1 – 4 m 앞에 보이는 곳에서 좌우 · 위아래 · 옆으로 서너 번씩 (한 번에 2 초, ±30°) 돌린다.
//   진실을 아는 곳 (시뮬레이터의 tf_static 에 imu_link 가 있다) 에서는 얼마나 빗나갔는지도 낸다. 끝 값: 0 = 믿는다, 2 = 못 믿는다
#include <chrono>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "engine/engine_options_json.hpp"
#include "phone_align_collector.hpp"
#include "srf/bag/mcap.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/net/keys.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_localization/nodes/icp_odometry_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;

// 답을 내고 믿을 만한지 준다
bool report(rgbd_slam::PhoneAlignCollector& collector) {
  const auto [camera, phone, truth] = collector.data();
  const auto a = rgbd_slam::align_phone(camera, phone);
  const auto rpy = math::to_rpy(a.base_from_phone);
  std::printf("[phone_align] 카메라 %zu 장 · 폰 %zu 개 · 돌린 양 %.0f°\n", camera.size(), phone.size(), a.turned_deg);
  if (a.used > 0) {
    std::printf("  base_link → imu_link  rpy=\"%.4f %.4f %.4f\"  (%.1f° %.1f° %.1f°)\n", rpy.roll, rpy.pitch, rpy.yaw, rpy.roll * rgbd_slam::align::kDeg, rpy.pitch * rgbd_slam::align::kDeg,
                rpy.yaw * rgbd_slam::align::kDeg);
    std::printf("  폰의 시각이 %.0f ms 늦다 · 각도 σ %.2f° · 토막마다 %.1f° · 안 맞는 회전 %.0f %%\n", 1e3 * a.phone_late, a.sigma_deg, a.spread_deg, 100.0 * a.residual);
  }
  if (truth && a.used > 0) std::printf("  참값에서 %.2f° 빗나갔다\n", rgbd_slam::align::angle_between(*truth, a.base_from_phone) * rgbd_slam::align::kDeg);
  std::printf("  %s\n", a.doubt.empty() ? "믿을 만하다" : ("못 믿는다 - " + a.doubt).c_str());
  std::fflush(stdout);
  return a.doubt.empty();
}

int from_bag(const std::string& path, const std::string& config, double seconds) {
  Context::Options options;
  const auto clock = std::make_shared<SimulatedTimeSource>();
  options.time_source = clock;
  if (!config.empty())
    if (const auto icp = AppConfig::load(config).config("icp_odometry")) options.parameters["icp_odometry"] = to_parameters(*icp);
  Context context(options);
  rgbd_slam::PhoneAlignCollector collector(context);
  srf::bag::Message message;
  std::optional<rgbd_slam::EngineOptions> engine;  // 구름 토픽 · 손 높이 (tf_static 보다 늦게 담길 수 있어 먼저 찾는다)
  for (srf::bag::Reader reader(path); !engine && reader.next(message);) {
    if (message.channel->topic != rgbd_slam::ENGINE_OPTIONS_TOPIC) continue;
    const auto text = net::find_topic_type(message.channel->type)->decode(message.data.data(), message.data.size());
    if (const auto json = text ? Json::parse(static_cast<const msgs::String*>(text.get())->data) : std::nullopt) engine = rgbd_slam::engine_options_from_json(*json);
  }
  if (!engine) {
    std::fprintf(stderr, "[phone_align] %s 에 %s 가 없다 — rgbd_slam_real · rgbd_slam_simulator 의 기록이 아니다\n", path.c_str(), rgbd_slam::ENGINE_OPTIONS_TOPIC);
    return 1;
  }
  const std::string points = engine->camera_points_topic;
  std::unique_ptr<srf_localization::IcpOdometryNode> icp;  // 바퀴 몸은 기록된 tf 를 쓴다
  if (!engine->wheel_odom)
    icp = std::make_unique<srf_localization::IcpOdometryNode>(
        context, "icp_odometry", std::map<std::string, ParamValue>{{"points_topic", points}, {"base_frame", std::string("base_link")}, {"start_height", engine->hold_height}});
  std::optional<double> first;
  srf::bag::Reader reader(path);
  while (reader.next(message)) {
    const auto& topic = message.channel->topic;
    const auto* codec = net::find_topic_type(message.channel->type);
    if (codec == nullptr) continue;
    const double at = static_cast<double>(message.log_time) * 1e-9;
    if (!first) first = at;
    if (seconds > 0.0 && at - *first > seconds) break;
    if (topic != "imu/data" && topic != srf_tf::TF_STATIC_TOPIC_NAME && topic != srf_tf::TF_TOPIC_NAME && topic != points) continue;
    if (topic == srf_tf::TF_TOPIC_NAME && icp) continue;  // 실기 기록의 tf 는 그날 돈 SLAM 의 결과다: 여기서 새로 셈하는 것과 섞이지 않게
    const auto decoded = codec->decode(message.data.data(), message.data.size());
    if (!decoded) continue;
    clock->set(std::max(clock->now(), at));
    if (topic == srf_tf::TF_STATIC_TOPIC_NAME && icp) {  // base_link 는 ICP 가 낸다: 기록할 때의 고정 높이는 뺀다
      auto fixed = *static_cast<const msgs::TFMessage*>(decoded.get());
      std::erase_if(fixed.transforms, [](const auto& t) { return t.child_frame_id == "base_link"; });
      context.topics().publish(topic, std::move(fixed), QOS_TF_STATIC);
    } else {
      codec->publish(context.topics(), topic, decoded, topic == srf_tf::TF_STATIC_TOPIC_NAME ? QOS_TF_STATIC : topic == points ? QOS_SENSOR_DATA : QOS_TF);
    }
  }
  return report(collector) ? 0 : 2;
}
}  // namespace

constexpr const char* kUsage =
    "usage: rgbd_slam_phone_align --bag F.mcap --config configs/real.yaml [--seconds S]\n"
    "       rgbd_slam_phone_align --server HOST:PORT [--seconds 60] [--secret-key-file FILE] [--server-public-key KEY]\n"
    "  카메라에 묶은 폰의 각도 (URDF 의 rpy) 와 시각 차이. 폰을 단단히 묶고 좌우 · 위아래 · 옆으로 서너 번씩 돌린다\n";

int main(int argc, char** argv) {
  const Args args(argc, argv);
  const std::string bag = args.get("--bag", std::string()), robot = args.get("--server", std::string());
  if (args.help() || bag.empty() == robot.empty()) {
    std::printf("%s", kUsage);
    return args.help() ? 0 : 1;
  }
  if (const auto unknown = args.not_in(kUsage); !unknown.empty()) {
    std::fprintf(stderr, "unknown option: %s (--help)\n", unknown.front().c_str());
    return 2;
  }
  if (!bag.empty()) return from_bag(bag, args.get("--config", std::string()), args.get("--seconds", 0.0));
  net::PeerNetworkOptions network;
  network.name = "rgbd_slam_phone_align";
  network.secret_key = net::secret_key_argument(args);
  network.servers.emplace_back(robot, args.get("--server-public-key", std::string()));
  AppConfig().add_tool_network(network, false);  // 열쇠를 줬으면 보안 켬, 안 줬으면 끔
  App app(nullptr, network);
  rgbd_slam::PhoneAlignCollector collector(app.context());
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(args.get("--seconds", 60.0));
  while (std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::seconds(3));
    if (report(collector)) return 0;
  }
  return 2;
}
