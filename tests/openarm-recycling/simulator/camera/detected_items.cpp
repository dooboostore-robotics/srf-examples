#include "camera/detected_items.hpp"

#include <QBuffer>
#include <QImage>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <future>
#include <memory>
#include <optional>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/util/http.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_simulator/render/gpu_renderer.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "srf_simulator/runner.hpp"

namespace openarm_recycling {

namespace render = srf_simulator::render;

namespace {

using Box = std::array<double, 4>;  // 그림의 왼쪽 · 위 · 오른쪽 · 아래 (0 – 1)

// 물건을 감싸는 상자가 그림에 앉는 자리. 카메라 뒤에 있으면 없다
std::optional<Box> box_of(const BeltItem& item, const render::Camera& camera) {
  const auto optical_from_world = camera.world_from_optical.inverse();
  Box box{1.0, 1.0, 0.0, 0.0};
  for (int corner = 0; corner < 8; ++corner) {
    const auto at = srf_engine::math::apply(item.center, srf_engine::msgs::Vector3{(corner & 1 ? 0.5 : -0.5) * item.size[0], (corner & 2 ? 0.5 : -0.5) * item.size[1], (corner & 4 ? 0.5 : -0.5) * item.size[2]});
    const auto p = optical_from_world.apply({at.x, at.y, at.z});
    if (p.z < camera.near) return std::nullopt;
    const double u = (camera.fx * p.x / p.z + camera.cx) / camera.width, v = (camera.fy * p.y / p.z + camera.cy) / camera.height;
    box[0] = std::min(box[0], u), box[1] = std::min(box[1], v), box[2] = std::max(box[2], u), box[3] = std::max(box[3], v);
  }
  for (auto& edge : box) edge = std::clamp(edge, 0.0, 1.0);
  return box;
}

double overlap(const Box& a, const Box& b) {  // 겹친 넓이 / 합친 넓이
  const auto area = [](const Box& box) { return std::max(0.0, box[2] - box[0]) * std::max(0.0, box[3] - box[1]); };
  const double both = area({std::max(a[0], b[0]), std::max(a[1], b[1]), std::min(a[2], b[2]), std::min(a[3], b[3])});
  return both > 0.0 ? both / (area(a) + area(b) - both) : 0.0;
}

std::string jpeg(const render::Frame& frame) {
  QByteArray bytes;
  QBuffer buffer(&bytes);
  buffer.open(QIODevice::WriteOnly);
  QImage(frame.rgb.data(), frame.width, frame.height, frame.width * 3, QImage::Format_RGB888).save(&buffer, "JPG", 90);
  return bytes.toStdString();
}

}  // namespace

DetectedItems::DetectedItems(srf_simulator::Simulator& simulator, const std::vector<std::unique_ptr<RobotStation>>& robots, RobotStation& robot, const RobotFigure& figure, LinkCamera camera, const ItemSource& known, Settings settings, const DetectedItems* upstream)
    : simulator_(simulator), robots_(robots), robot_(robot), figure_(figure), camera_(std::move(camera)), known_(known), settings_(std::move(settings)), seen_(robot.body().name, robot.base().t.x, settings_.grip, upstream != nullptr ? &upstream->seen_ : nullptr) {}

void DetectedItems::start() {
  thread_ = std::jthread([this](const std::stop_token& stop) { run(stop); });
}

void DetectedItems::stop() {
  thread_.request_stop();
  if (thread_.joinable()) thread_.join();
}

void DetectedItems::run(const std::stop_token& stop) {
  while (!stop.stop_requested()) {
    const auto next = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(kEvery));
    ask(look());
    std::this_thread::sleep_until(next);
  }
}

DetectedItems::Scene DetectedItems::look() {
  auto taken = std::make_shared<std::promise<Scene>>();
  auto scene = taken->get_future();
  simulator_.runner().post([this, taken](srf_simulator::World& world) {
    Scene now;
    render::add_basic_world_instances(world, now.instances);
    for (const auto& robot : robots_) figure_.add_instances(robot->base(), robot->body().joint_positions(), now.instances);
    now.camera = camera_.at(figure_.links(robot_.base(), robot_.body().joint_positions()).at(camera_.link()));
    now.items = known_.items();
    taken->set_value(std::move(now));
  });
  if (scene.wait_for(std::chrono::seconds(1)) != std::future_status::ready) return {};  // 시뮬레이션이 멈췄다
  return scene.get();
}

void DetectedItems::ask(const Scene& scene) {
  if (scene.instances.empty()) return;
  render::Frame frame;
  render::RenderOptions options;
  options.vignette = 0.0F;  // 학습 그림 (data-make) 과 같게
  render::render_camera(scene.camera, scene.instances, settings_.light, frame, options);
  const std::string body = "--x\r\nContent-Disposition: form-data; name=\"info\"\r\n\r\n{\"encoding\":\"jpeg\"}\r\n--x\r\nContent-Disposition: form-data; name=\"image\"\r\n\r\n" + jpeg(frame) + "\r\n--x--\r\n";
  const auto answer = srf_engine::http::post(settings_.url, "multipart/form-data; boundary=x", body, 2.0);
  ++asked_;
  if (!answer.ok) {
    if (++failed_ == 1) std::fprintf(stderr, "[detector] no answer: %s\n", answer.error.c_str());
    return;
  }
  for (const auto& item : scene.items) if (const auto box = box_of(item, scene.camera); box && (*box)[2] - (*box)[0] > 0.02 && (*box)[3] - (*box)[1] > 0.02) seen_.in_picture(item.name);
  std::vector<std::pair<double, std::pair<const BeltItem*, std::size_t>>> pairs;  // 겹친 만큼 → 물건, 답의 번호
  const auto parsed = srf_engine::Json::parse(answer.body);
  if (!parsed) return void(++failed_);
  const auto objects = (*parsed)["objects"].as_array();
  for (std::size_t i = 0; i < objects.size(); ++i) {
    if (objects[i]["score"].as_double() < settings_.look) continue;
    Box box;
    for (std::size_t k = 0; k < 4; ++k) box[k] = objects[i]["bbox"].as_array().at(k).as_double() / 1000.0;
    for (const auto& item : scene.items) if (const auto there = box_of(item, scene.camera)) if (const double both = overlap(box, *there); both > 0.3) pairs.push_back({both, {&item, i}});
  }
  std::sort(pairs.begin(), pairs.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
  std::vector<const void*> used;  // 물건 하나에 답 하나
  for (const auto& [both, pair] : pairs) {
    const auto& [item, i] = pair;
    if (std::find(used.begin(), used.end(), item) != used.end() || std::find(used.begin(), used.end(), &objects[i]) != used.end()) continue;
    used.push_back(item), used.push_back(&objects[i]);
    seen_.add(*item, objects[i]["category"].as_string(), objects[i]["score"].as_double());
  }
}

std::vector<BeltItem> DetectedItems::items() const { return seen_.items(known_.items(), robot_.context().now()); }

std::string DetectedItems::report() const {
  return "[detector] " + robot_.body().name + ": " + std::to_string(asked_) + " pictures, " + std::to_string(failed_) + " without an answer, " + seen_.report() + "\n";
}

}  // namespace openarm_recycling
