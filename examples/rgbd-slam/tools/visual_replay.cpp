// rgbd_slam_visual_replay: 녹화 (시뮬레이터 --record · rgbd_slam_real) 의 색 영상만으로 (또는 폰 IMU 와) srf-localization visual_odometry 를 돌려 자세를 적는다. 깊이는 쓰지 않는다.
//   rgbd_slam_visual_replay --bag F.mcap --odometry rgb|rgb-imu|icp --out OUT.csv [--truth TRUTH.csv] [--params-file X.yaml] [--seconds S] [--from S]
//                           [--stats STATS.csv] [--images DIR] [--imu-rpy r,p,y --imu-xyz x,y,z]   폰이 달린 자리 (라디안 · m, base_link 에서). 주면 녹화의 tf_static 의 imu_link 대신 쓴다. 안 주면 tf_static, 거기 없으면 handheld/phone_align (걷기 전에 흔들어 찾은 각도 · 시각 차이)
//   --stats: 영상마다 상태 · 점 수, --images: 색 영상 (JPEG) 을 그대로 꺼낸다
//   icp: 같은 녹화의 깊이 구름을 icp_odometry 에 — 견줄 자다 (실물에는 참값이 없다). 채점은 tools/visual_score.py
//   렌즈 값: 녹화의 camera/color/camera_info, 없으면 (2026-12-23 전의 rgbd_slam_real) rgbd_slam/engine_options 의 공장 보정값.
#include <algorithm>
#include <array>
#include <cstdio>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "engine/engine_options_json.hpp"
#include "real/camera_calibration_json.hpp"
#include "realsense_srf/depth_processing.hpp"
#include "srf/bag/mcap.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/topic_codec.hpp"
#include "srf_engine/time/simulated_time_source.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_localization/nodes/icp_odometry_node.hpp"
#include "srf_localization/nodes/visual_odometry_node.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;

// 토픽의 (last: 마지막 / 첫) 글 (JSON)
std::optional<Json> text_of(const std::string& bag, const std::string& topic, bool last) {
  std::optional<Json> found;
  srf::bag::Reader reader(bag);
  srf::bag::Message message;
  while (reader.next(message)) {
    if (message.channel->topic != topic) continue;
    const auto decoded = net::find_topic_type(message.channel->type)->decode(message.data.data(), message.data.size());
    if (decoded) found = Json::parse(static_cast<const msgs::String*>(decoded.get())->data);
    if (!last) break;
  }
  return found;
}
}  // namespace

int main(int argc, char** argv) {
  const Args args(argc, argv);
  const std::string bag = args.get("--bag", std::string()), kind = args.get("--odometry", std::string("rgb")), out = args.get("--out", std::string());
  if (args.help() || bag.empty() || out.empty() || (kind != "rgb" && kind != "rgb-imu" && kind != "icp")) {
    std::printf("usage: rgbd_slam_visual_replay --bag F.mcap --odometry rgb|rgb-imu|icp --out OUT.csv [--truth TRUTH.csv] [--params-file X.yaml] [--from S] [--seconds S] [--imu-rpy r,p,y --imu-xyz x,y,z] [--imu-more-gyro S --imu-more-accel S]\n");
    return args.help() ? 0 : 1;
  }
  const auto info = text_of(bag, rgbd_slam::ENGINE_OPTIONS_TOPIC, false);
  if (!info) {
    std::fprintf(stderr, "[visual_replay] %s 에 %s 가 없다\n", bag.c_str(), rgbd_slam::ENGINE_OPTIONS_TOPIC);
    return 1;
  }
  const auto engine = rgbd_slam::engine_options_from_json(*info);
  const auto lenses = rgbd_slam::calibration_from_json((*info)["camera_calibration"]);

  Context::Options options;
  const auto clock = std::make_shared<SimulatedTimeSource>();
  options.time_source = clock, options.executor_threads = 0, options.name = "visual_replay";
  const std::string node = kind == "icp" ? "icp_odometry" : "visual_odometry";
  if (const std::string params = args.get("--params-file", std::string()); !params.empty()) options.parameters[node] = load_parameters(params);
  // 폰이 묶인 각도 · 시각 차이: 실기 (rgbd_slam_real --phone) 는 걷기 전에 흔들어 찾은 답을 handheld/phone_align 에 남긴다 (자리의 cm 는 모른다 — --imu-xyz 로)
  std::optional<Json> aligned;
  if (kind == "rgb-imu") {
    aligned = text_of(bag, "handheld/phone_align", true);
    if (aligned && !(*aligned)["base_from_phone"].is_object()) aligned.reset();
    if (aligned) {
      const double late = (*aligned)["phone_late"].as_double();
      const auto& q = (*aligned)["base_from_phone"];
      const auto rpy = math::to_rpy({q["x"].as_double(), q["y"].as_double(), q["z"].as_double(), q["w"].as_double()});
      std::printf("[visual_replay] phone_align: %s · σ %.2f° · late=%.4f rpy=%.5f,%.5f,%.5f\n", (*aligned)["state"].as_string().c_str(), (*aligned)["sigma_deg"].as_double(), late, rpy.roll, rpy.pitch, rpy.yaw);
      if (options.parameters[node].count("imu_time_offset") == 0) options.parameters[node]["imu_time_offset"] = late;
    }
  }
  if (kind == "icp") options.parameters[node]["threads"] = std::int64_t{4};
  Context context(options);
  std::unique_ptr<srf_localization::IcpOdometryNode> icp;
  std::unique_ptr<srf_localization::VisualOdometryNode> visual;
  if (kind == "icp")
    icp = std::make_unique<srf_localization::IcpOdometryNode>(context, node, std::map<std::string, ParamValue>{{"points_topic", engine.camera_points_topic}, {"base_frame", std::string("base_link")}, {"start_height", engine.hold_height}});
  else
    visual = std::make_unique<srf_localization::VisualOdometryNode>(context, node, std::map<std::string, ParamValue>{{"enable_imu_fusion", kind == "rgb-imu"}});
  if (const auto unused = context.parameters().unused_overrides(); !unused.empty()) {
    for (const auto& name : unused) std::fprintf(stderr, "[visual_replay] 쓰이지 않은 파라미터: %s\n", name.c_str());
    return 1;
  }

  std::FILE* poses = std::fopen(out.c_str(), "w");
  if (poses == nullptr) {
    std::perror(out.c_str());
    return 1;
  }
  std::fprintf(poses, "t,x,y,z,qx,qy,qz,qw,metric\n");
  const auto subscription = context.topics().subscribe<msgs::Odometry>("odom", [&](const msgs::Odometry& m) {
    const auto& p = m.pose.pose.position;
    const auto& q = m.pose.pose.orientation;
    std::fprintf(poses, "%.6f,%.5f,%.5f,%.5f,%.7f,%.7f,%.7f,%.7f,%d\n", m.header.stamp, p.x, p.y, p.z, q.x, q.y, q.z, q.w, m.pose.covariance[0] < 1.0 ? 1 : 0);
  });
  std::FILE* truth = nullptr;
  if (const std::string path = args.get("--truth", std::string()); !path.empty() && (truth = std::fopen(path.c_str(), "w")) != nullptr) std::fprintf(truth, "t,x,y,z,roll,pitch,yaw\n");
  const std::string xyz = args.get("--imu-xyz", std::string("0,0,0"));
  std::array<double, 3> arm{};
  if (std::sscanf(xyz.c_str(), "%lf,%lf,%lf", &arm[0], &arm[1], &arm[2]) != 3) return 1;
  const auto mount = [&](const msgs::Quaternion& rotation) {
    msgs::TransformStamped t;
    t.header.frame_id = "base_link", t.child_frame_id = "imu_link";
    t.transform = {{arm[0], arm[1], arm[2]}, rotation};
    context.topics().publish(srf_tf::TF_STATIC_TOPIC_NAME, msgs::TFMessage{{t}}, QOS_TF_STATIC);
  };
  if (const std::string rpy = args.get("--imu-rpy", std::string()); !rpy.empty()) {
    std::array<double, 3> r{};
    if (std::sscanf(rpy.c_str(), "%lf,%lf,%lf", &r[0], &r[1], &r[2]) != 3) return 1;
    mount(math::from_rpy(r[0], r[1], r[2]));
  } else if (aligned) {
    const auto& q = (*aligned)["base_from_phone"];
    mount({q["x"].as_double(), q["y"].as_double(), q["z"].as_double(), q["w"].as_double()});
  }

  std::FILE* per_image = nullptr;
  if (const std::string path = args.get("--stats", std::string()); !path.empty() && (per_image = std::fopen(path.c_str(), "w")) != nullptr) std::fprintf(per_image, "t,state,metric,tracked,keyframes,lost,relocalized,restarts,scale_breaks,scale_sigma\n");
  const std::string pictures = args.get("--images", std::string());
  const double from = args.get("--from", 0.0), seconds = args.get("--seconds", 0.0);
  std::optional<double> first;
  srf::bag::Reader reader(bag);
  srf::bag::Message message;
  std::size_t images = 0;
  bool recorded_lens = false;
  std::vector<double> frame_ms;
  const double more_gyro = args.get("--imu-more-gyro", 0.0), more_accel = args.get("--imu-more-accel", 0.0);  // 표본마다 더하는 잡음 σ (rad/s, m/s²): 시뮬의 폰이 착한지 흔들어 본다
  std::mt19937 random(1);
  std::normal_distribution<double> normal;
  while (reader.next(message)) {
    const auto& topic = message.channel->topic;
    const double at = static_cast<double>(message.log_time) * 1e-9;
    if (!first) first = at;
    if (seconds > 0.0 && at - *first > from + seconds) break;
    const bool fixed = topic == srf_tf::TF_STATIC_TOPIC_NAME, image = topic == engine.camera_color_topic, lens = topic == "camera/color/camera_info", imu = topic == "imu/data";
    const bool cloud = topic == engine.camera_points_topic, reference = topic == "sim/truth";
    if (!fixed && !reference && at - *first < from) continue;
    if (!(fixed || (reference && truth != nullptr) || (kind == "icp" ? cloud : image || lens || (imu && kind == "rgb-imu")))) continue;
    const auto* codec = net::find_topic_type(message.channel->type);
    if (codec == nullptr) continue;
    const auto decoded = codec->decode(message.data.data(), message.data.size());
    if (!decoded) continue;
    clock->set(std::max(clock->now(), at));
    if (reference) {
      if (const auto json = Json::parse(static_cast<const msgs::String*>(decoded.get())->data)) {
        const auto& r = (*json)["robot"];
        std::fprintf(truth, "%.4f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f\n", (*json)["t"].as_double(), r["x"].as_double(), r["y"].as_double(), r["z"].as_double(), r["roll"].as_double(0.0), r["pitch"].as_double(0.0), r["yaw"].as_double());
      }
      continue;
    }
    recorded_lens |= lens;
    if (image && lenses && !recorded_lens) {  // 녹화에 camera_info 가 없다: 공장 보정값으로 만든다
      const auto& m = *static_cast<const msgs::Image*>(decoded.get());
      const auto k = realsense_srf::scaled(lenses->color, static_cast<int>(m.width), static_cast<int>(m.height));
      msgs::CameraInfo c;
      c.header = m.header, c.width = m.width, c.height = m.height, c.distortion_model = "plumb_bob";
      c.d.assign(std::begin(lenses->color_distortion.coeffs), std::end(lenses->color_distortion.coeffs));
      c.k = {k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1};
      context.topics().publish("camera/color/camera_info", c, QOS_SENSOR_DATA);
    }
    images += image;
    if (fixed && !args.get("--imu-rpy", std::string()).empty()) {  // 준 자리가 녹화의 것을 이긴다
      auto kept = *static_cast<const msgs::TFMessage*>(decoded.get());
      std::erase_if(kept.transforms, [](const auto& t) { return t.child_frame_id == "imu_link"; });
      context.topics().publish(topic, std::move(kept), QOS_TF_STATIC);
      continue;
    }
    if (imu && (more_gyro > 0.0 || more_accel > 0.0)) {
      auto m = *static_cast<const msgs::Imu*>(decoded.get());
      for (double* v : {&m.angular_velocity.x, &m.angular_velocity.y, &m.angular_velocity.z}) *v += more_gyro * normal(random);
      for (double* v : {&m.linear_acceleration.x, &m.linear_acceleration.y, &m.linear_acceleration.z}) *v += more_accel * normal(random);
      context.topics().publish(topic, std::move(m), QOS_SENSOR_DATA);
      continue;
    }
    const auto frames = visual ? visual->frames() : 0;
    codec->publish(context.topics(), topic, decoded, fixed ? QOS_TF_STATIC : QOS_SENSOR_DATA);
    if (visual && visual->frames() == frames + 1) frame_ms.push_back(visual->last_milliseconds());
    if (image && !pictures.empty()) {
      const auto& m = *static_cast<const msgs::Image*>(decoded.get());
      char name[64];
      std::snprintf(name, sizeof(name), "/%09.3f.jpg", m.header.stamp);
      if (std::FILE* f = std::fopen((pictures + name).c_str(), "wb")) std::fwrite(m.data.data(), 1, m.data.size(), f), std::fclose(f);
    }
    if (image && visual && per_image != nullptr) {
      const auto& o = visual->odometry();
      const auto& s = o.stats();
      std::fprintf(per_image, "%.3f,%d,%d,%d,%d,%d,%d,%d,%d,%.4f\n", static_cast<const msgs::Image*>(decoded.get())->header.stamp, static_cast<int>(o.state()), o.scale_known() ? 1 : 0, s.tracked, s.keyframes, s.lost, s.relocalized, s.restarts,
                   s.scale_breaks, s.scale_sigma);
    }
  }
  std::fclose(poses);
  if (truth != nullptr) std::fclose(truth);
  if (per_image != nullptr) std::fclose(per_image);
  if (visual) {
    const auto& s = visual->odometry().stats();
    std::sort(frame_ms.begin(), frame_ms.end());
    if (s.gravity_missing) std::printf("[visual_replay] IMU 의 가속도에 중력이 없다: imu_gravity_removed 를 켠다 (visual-real.sh: GRAVITY_REMOVED=true)\n");
    std::printf("RESULT odometry=%s images=%zu keyframes=%d lost=%d relocalized=%d restarts=%d scale_breaks=%d scale_sigma=%.4f residual=%.2f ms=%.1f ms_p95=%.1f metric=%d\n", kind.c_str(), images, s.keyframes, s.lost, s.relocalized, s.restarts, s.scale_breaks,
                s.scale_sigma, s.residual, visual->mean_milliseconds(), frame_ms.empty() ? 0.0 : frame_ms[frame_ms.size() * 95 / 100], visual->odometry().scale_known() ? 1 : 0);
  } else {
    std::printf("RESULT odometry=icp frames=%llu failures=%llu\n", static_cast<unsigned long long>(icp->frames()), static_cast<unsigned long long>(icp->failures()));
  }
  return 0;
}
