#include "scene_view_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <exception>
#include <optional>
#include <map>
#include <set>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_point_cloud_reconstruction/cloud_io.hpp"
#include "srf_simulator/render/surface_instance.hpp"

namespace srf_recycling_ws::sim {
namespace {

srf_simulator::render::Pose pose_of(const srf_engine::msgs::Transform& t) {
  srf_simulator::render::Pose pose;
  for (int col = 0; col < 3; ++col) {
    const auto v = srf_engine::math::rotate(t.rotation, {col == 0 ? 1.0 : 0.0, col == 1 ? 1.0 : 0.0, col == 2 ? 1.0 : 0.0});
    pose.r[0][col] = v.x, pose.r[1][col] = v.y, pose.r[2][col] = v.z;
  }
  pose.t = {t.translation.x, t.translation.y, t.translation.z};
  return pose;
}

// 한 장이 실제로 덮은 시야: 점들의 방향 (x/z, y/z) 범위와 거리 (98 백분위 — 튀는 점 몇 개에 끌려가지 않게) 로 사각뿔.
//   카메라 화각 설정이 아니라 들어온 depth 그대로 — 그리퍼 · 거리 거르기 · 구멍으로 줄어든 것까지 보인다. 모서리를 1 cm 간격 점으로
std::shared_ptr<srf_simulator::render::PointSet> fov_from(const std::vector<std::array<float, 3>>& points, const srf_engine::msgs::Transform& map_from_camera,
                                           double max_range) {
  double umin = 1e9, umax = -1e9, vmin = 1e9, vmax = -1e9;
  std::vector<float> depths;
  depths.reserve(points.size());
  for (const auto& p : points) {
    const double range = std::sqrt(double{p[0]} * p[0] + double{p[1]} * p[1] + double{p[2]} * p[2]);
    if (!std::isfinite(range) || p[2] <= 0.05F || range > max_range) continue;
    const double u = p[0] / p[2], v = p[1] / p[2];
    umin = std::min(umin, u), umax = std::max(umax, u), vmin = std::min(vmin, v), vmax = std::max(vmax, v);
    depths.push_back(p[2]);
  }
  auto set = std::make_shared<srf_simulator::render::PointSet>();
  if (depths.empty()) return set;
  auto at = depths.begin() + static_cast<std::ptrdiff_t>(depths.size() * 98 / 100);
  std::nth_element(depths.begin(), at, depths.end());
  const double z = *at;
  set->size = 0.006F;
  const srf_engine::msgs::Vector3 origin{0, 0, 0};
  const std::array<srf_engine::msgs::Vector3, 4> corners{{{umin * z, vmin * z, z}, {umax * z, vmin * z, z}, {umax * z, vmax * z, z}, {umin * z, vmax * z, z}}};
  const auto edge = [&](const srf_engine::msgs::Vector3& a, const srf_engine::msgs::Vector3& b) {
    const double length = std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z));
    const int n = std::max(2, static_cast<int>(length / 0.01));
    for (int i = 0; i <= n; ++i) {
      const double t = static_cast<double>(i) / n;
      const auto w = srf_engine::math::apply(map_from_camera, srf_engine::msgs::Vector3{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t});
      set->positions.push_back({static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z)});
      set->colors.push_back({78, 168, 255});  // 웹 뷰어 카메라 FOV 와 같은 파랑
    }
  };
  for (int i = 0; i < 4; ++i) {
    edge(origin, corners[static_cast<std::size_t>(i)]);
    edge(corners[static_cast<std::size_t>(i)], corners[static_cast<std::size_t>((i + 1) % 4)]);
  }
  return set;
}

// 색 (색상 h 0~360 도, 채도 · 밝기 1)
std::array<std::uint8_t, 3> hue_color(double h) {
  h = std::fmod(std::fmod(h, 360.0) + 360.0, 360.0) / 60.0;
  const double x = 1.0 - std::abs(std::fmod(h, 2.0) - 1.0);
  const int k = static_cast<int>(h);
  const double r = k == 0 || k == 5 ? 1.0 : k == 1 ? x : k == 4 ? x : 0.0;
  const double g = k == 0 ? x : k == 1 || k == 2 ? 1.0 : k == 3 ? x : 0.0;
  const double b = k == 2 ? x : k == 3 || k == 4 ? 1.0 : k == 5 ? x : 0.0;
  return {static_cast<std::uint8_t>(r * 255), static_cast<std::uint8_t>(g * 255), static_cast<std::uint8_t>(b * 255)};
}

// 바닥에서 높이 (m) → 색: 1 cm 넘게 꺼짐 파랑 · 바닥 ±1 cm 초록 · 15 cm 까지 초록 → 노랑 → 빨강 (캔 11 cm 는 주황) · 그 위 25 cm 까지 빨강 → 자홍
std::array<std::uint8_t, 3> height_color(double h) {
  if (h < -0.01) return {60, 120, 255};
  if (h < 0.01) return {40, 220, 90};
  if (h < 0.15) return hue_color(120.0 * (1.0 - (h - 0.01) / 0.14));
  return hue_color(360.0 - 60.0 * std::min(1.0, (h - 0.15) / 0.10));
}

// 3D 마커 (pose + scale) 의 상자 모서리 (노랑) 와 장축 (local x, 빨강 — 가운데를 지나) 을 점으로
void add_marker_box(const srf_engine::msgs::MapMarker& m, srf_simulator::render::PointSet& out) {
  const auto at = [&](double a, double b, double c) {
    const auto r = srf_engine::math::rotate(m.pose.orientation, {a * m.scale.x / 2, b * m.scale.y / 2, c * m.scale.z / 2});
    return std::array<double, 3>{m.pose.position.x + r.x, m.pose.position.y + r.y, m.pose.position.z + r.z};
  };
  const auto line = [&](const std::array<double, 3>& p, const std::array<double, 3>& q, double spacing, std::array<std::uint8_t, 3> color) {
    const double length = std::sqrt((q[0] - p[0]) * (q[0] - p[0]) + (q[1] - p[1]) * (q[1] - p[1]) + (q[2] - p[2]) * (q[2] - p[2]));
    const int n = std::max(1, static_cast<int>(length / spacing));
    for (int k = 0; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      out.positions.push_back({static_cast<float>(p[0] + (q[0] - p[0]) * t), static_cast<float>(p[1] + (q[1] - p[1]) * t),
                               static_cast<float>(p[2] + (q[2] - p[2]) * t)});
      out.colors.push_back(color);
    }
  };
  const auto corner = [&](int i) { return at(i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1); };
  for (int i = 0; i < 8; ++i)  // 12 모서리: 한 축만 다른 꼭짓점끼리
    for (int bit = 1; bit < 8; bit <<= 1)
      if ((i & bit) == 0) line(corner(i), corner(i | bit), 0.005, {255, 210, 40});
  line(at(-1, 0, 0), at(1, 0, 0), 0.003, {255, 60, 60});
}

}  // namespace

SceneViewNode::SceneViewNode(srf_engine::Context& context, std::string urdf_dir, std::string name,
                             std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), urdf_dir_(std::move(urdf_dir)) {
  const auto positive = [](const double& v) { return v > 0.0; };
  max_range_m_ = declare_parameter<double>("max_range_m", 3.0, positive);
  live_period_ = declare_parameter<double>("live_period", 0.2, positive);
  show_mesh_ = declare_parameter<bool>("show_mesh", true);
  show_mesh_height_ = declare_parameter<bool>("show_mesh_height", false);
  show_mesh_edges_ = declare_parameter<bool>("show_mesh_edges", false);
  show_surface_points_ = declare_parameter<bool>("show_surface_points", false);
  show_live_ = declare_parameter<bool>("show_live", true);
  show_depth_ = declare_parameter<bool>("show_depth", false);
  show_markers_ = declare_parameter<bool>("show_markers", true);
  // 장면 주기: 서비스로 바꾸면 타이머를 그 주기로 다시. 토픽 · 프레임 이름은 켤 때 연결을 정해 읽기 전용
  const double scene_period = declare_parameter<double>("scene_period", 0.05, positive, [this](const double& period) {
    scene_timer_.cancel();
    scene_timer_ = create_timer(period, [this] { update_scene(); });
  });
  const std::string description_topic = declare_parameter<std::string>("description_topic", srf_engine::ROBOT_DESCRIPTION_TOPIC_NAME, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const std::string joint_states_topic = declare_parameter<std::string>("joint_states_topic", srf_engine::JOINT_STATES_TOPIC_NAME, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const std::string map_topic = declare_parameter<std::string>("map_topic", "map", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const std::string cloud_topic = declare_parameter<std::string>("cloud_topic", "camera/depth/color/points", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const std::string scan_topic = declare_parameter<std::string>("scan_topic", "scan", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const std::string objects_topic = declare_parameter<std::string>("objects_topic", "point_cloud_reconstruction/objects", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const std::string floor_topic = declare_parameter<std::string>("floor_topic", "point_cloud_reconstruction/floor", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  const std::string surface_topic = declare_parameter<std::string>("surface_topic", srf_engine::MAP_SURFACE_TOPIC_NAME, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  map_frame_ = declare_parameter<std::string>("map_frame", "map", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  scan_frame_ = declare_parameter<std::string>("scan_frame", "base_scan", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});

  tf_listener_ = std::make_unique<srf_tf::TransformListener>(tf_buffer_, *this);
  description_subscription_ = subscribe<srf_engine::msgs::String>(
      description_topic, [this](const srf_engine::msgs::String& m) { on_robot_description(m); },
      srf_engine::QOS_LATCHED);
  joints_subscription_ = subscribe<srf_engine::msgs::JointState>(joint_states_topic, [this](const srf_engine::msgs::JointState& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) joints_[m.name[i]] = m.position[i];
  });
  map_subscription_ = subscribe<srf_engine::msgs::OccupancyGrid>(
      map_topic, [this](const srf_engine::msgs::OccupancyGrid& m) { on_map(m); }, srf_engine::QOS_LATCHED);
  cloud_subscription_ = subscribe<srf_engine::msgs::PointCloud2>(
      cloud_topic, [this](const srf_engine::msgs::PointCloud2& m) { on_cloud(m); }, srf_engine::QOS_SENSOR_DATA);
  scan_subscription_ = subscribe<srf_engine::msgs::LaserScan>(scan_topic, [this](const srf_engine::msgs::LaserScan& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ranges_ = m.ranges;
  }, srf_engine::QOS_SENSOR_DATA);
  objects_subscription_ = subscribe<srf_engine::msgs::MapMarkers>(objects_topic, [this](const srf_engine::msgs::MapMarkers& m) { on_objects(m); });
  surface_subscription_ = subscribe<srf_engine::msgs::PointCloud2>(
      surface_topic, [this](const srf_engine::msgs::PointCloud2& m) { on_surface(m); }, srf_engine::QOS_SENSOR_DATA);
  floor_subscription_ = subscribe<srf_engine::msgs::MapMarkers>(floor_topic, [this](const srf_engine::msgs::MapMarkers& m) { on_floor(m); });
  scene_timer_ = create_timer(scene_period, [this] { update_scene(); });
  logger().info("SceneViewNode: %s · %s · %s · %s · %s · %s · tf %s→%s", description_topic.c_str(), joint_states_topic.c_str(),
                map_topic.c_str(), cloud_topic.c_str(), objects_topic.c_str(), scan_topic.c_str(), map_frame_.c_str(),
                base_frame_.c_str());
}

SceneViewNode::Stats SceneViewNode::stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

void SceneViewNode::on_robot_description(const srf_engine::msgs::String& message) {
  try {
    auto mesh = std::make_unique<srf_simulator::render::RobotMesh>(message.data, urdf_dir_);
    mesh->hide_link("end_effector_link");  // URDF 표시용 빨간 상자 (진실 화면 · 카메라와 같게)
    std::lock_guard<std::mutex> lock(mutex_);
    robot_mesh_ = std::move(mesh);
    stats_.robot = true;
  } catch (const std::exception& error) {
    logger().warn("SceneViewNode: robot_description: %s", error.what());
  }
}

void SceneViewNode::on_map(const srf_engine::msgs::OccupancyGrid& map) {
  const int w = static_cast<int>(map.info.width), h = static_cast<int>(map.info.height);
  if (w <= 0 || h <= 0 || map.data.size() < static_cast<std::size_t>(w) * static_cast<std::size_t>(h)) return;
  auto texture = std::make_shared<srf_simulator::render::Texture>();
  texture->width = w, texture->height = h;
  texture->rgba.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 4);
  for (int gy = 0; gy < h; ++gy)
    for (int gx = 0; gx < w; ++gx) {
      const int value = map.data[static_cast<std::size_t>(gy) * static_cast<std::size_t>(w) + static_cast<std::size_t>(gx)];
      // 칸 (0 = 빈, 100 = 막힘, -1 = 모름) → 밝게 · 어둡게 · 중간 (viz 지도와 같은 느낌)
      const std::uint8_t c = value < 0 ? 150 : value >= 65 ? 40 : value <= 25 ? 228 : 150;
      // 텍스처 v=0 이 위 (y 큰 쪽) — 격자 행 0 은 y 가 가장 작다
      std::uint8_t* px = &texture->rgba[(static_cast<std::size_t>(h - 1 - gy) * static_cast<std::size_t>(w) + static_cast<std::size_t>(gx)) * 4];
      px[0] = px[1] = c, px[2] = static_cast<std::uint8_t>(std::min(255, c + 6)), px[3] = 255;
    }
  const double sx = w * map.info.resolution, sy = h * map.info.resolution;
  srf_simulator::render::Instance floor;
  floor.mesh = srf_simulator::render::make_quad(sx, sy);
  srf_engine::msgs::Transform origin;
  origin.translation = {map.info.origin.position.x, map.info.origin.position.y, map.info.origin.position.z};
  origin.rotation = map.info.origin.orientation;
  floor.pose = pose_of(origin) * srf_simulator::render::Pose::translation(sx / 2.0, sy / 2.0, -0.002);  // 복셀 바닥보다 살짝 아래
  floor.material.texture = std::move(texture);
  floor.material.specular = 0.0F;
  std::lock_guard<std::mutex> lock(mutex_);
  floor_ = {std::move(floor)};
  stats_.map = true;
}

void SceneViewNode::on_cloud(const srf_engine::msgs::PointCloud2& cloud) {
  {
    std::lock_guard<std::mutex> lock(mutex_);  // 지금 장 · 시야는 live_period 마다 (클라우드는 20 Hz 넘게 온다)
    const double stamp = cloud.header.stamp;
    if (last_live_ >= 0.0 && stamp >= last_live_ && stamp - last_live_ < live_period_.value()) return;
    last_live_ = stamp;
  }
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> colors;
  if (!srf_point_cloud_reconstruction::read_cloud(cloud, points, colors)) return;
  srf_engine::msgs::Transform map_from_camera;
  try {
    map_from_camera = tf_buffer_.lookup_transform(map_frame_, cloud.header.frame_id, cloud.header.stamp).transform;
  } catch (const std::exception&) {
    return;
  }
  const double max_range = max_range_m_.value();
  auto live = std::make_shared<srf_simulator::render::PointSet>();
  live->size = 0.004F;  // 픽셀 하나 (1 m 에서 약 2 mm 간격) 보다 조금 크게 — 빈틈 없이
  live->positions.reserve(points.size());
  auto depth = std::make_shared<srf_simulator::render::PointSet>();  // 같은 점을 카메라 깊이 색으로 (이 장의 2 ~ 98 % 거리를 가까움 빨강 → 멂 파랑)
  depth->size = live->size;
  double near = 0.2, far = max_range;
  {
    std::vector<float> z;
    z.reserve(points.size());
    for (const auto& p : points)
      if (p[2] > 0.05F && p[2] < max_range) z.push_back(p[2]);
    if (z.size() > 50) {
      std::nth_element(z.begin(), z.begin() + static_cast<std::ptrdiff_t>(z.size() / 50), z.end());
      near = z[z.size() / 50];
      std::nth_element(z.begin(), z.begin() + static_cast<std::ptrdiff_t>(z.size() * 49 / 50), z.end());
      far = std::max(near + 0.1, double{z[z.size() * 49 / 50]});
    }
  }
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& p = points[i];
    if (double{p[0]} * p[0] + double{p[1]} * p[1] + double{p[2]} * p[2] > max_range * max_range) continue;
    const auto w = srf_engine::math::apply(map_from_camera, srf_engine::msgs::Vector3{p[0], p[1], p[2]});
    live->positions.push_back({static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z)});
    live->colors.push_back(colors[i]);
    depth->colors.push_back(hue_color(240.0 * std::clamp((p[2] - near) / (far - near), 0.0, 1.0)));
  }
  depth->positions = live->positions;
  auto fov = fov_from(points, map_from_camera, max_range);
  std::lock_guard<std::mutex> lock(mutex_);
  live_points_ = std::move(live);
  depth_points_ = std::move(depth);
  fov_points_ = std::move(fov);
}

void SceneViewNode::set_mesh(const std::shared_ptr<const srf_point_cloud_reconstruction::TsdfMesh>& mesh) {
  // 이음선 (삼각형 모서리): 면보다 법선 쪽으로 1.5 mm 띄워 (가려지지 않게). 모서리는 한 번씩, 1 픽셀 선분으로 (점으로 찍으면 가까이서 굵은 점선이 된다).
  //   점 색 = 그 자리 바닥 (재구성이 칸마다 잰 바닥, 없으면 지도 바닥 0) 에서 높이 — 바닥 · 물체를 같은 메시가 감싸고 높이가 색으로 보인다
  std::map<std::pair<int, int>, double> floor_z;
  double cell = 0.2;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    floor_z = floor_z_, cell = floor_cell_;
  }
  const auto floor_at = [&](float x, float y) {
    const auto it = floor_z.find({static_cast<int>(std::floor(x / cell)), static_cast<int>(std::floor(y / cell))});
    return it == floor_z.end() ? 0.0 : it->second;
  };
  auto instance = mesh ? srf_simulator::render::surface_instance(mesh->positions, mesh->normals, mesh->colors, mesh->triangles) : std::nullopt;
  std::optional<srf_simulator::render::Instance> height_instance;  // 같은 면을 바닥에서 높이 색으로 (이음선과 같은 색)
  if (mesh) {
    auto colored = *mesh;
    for (std::size_t i = 0; i < colored.positions.size(); ++i)
      colored.colors[i] = height_color(colored.positions[i][2] - floor_at(colored.positions[i][0], colored.positions[i][1]));
    height_instance = srf_simulator::render::surface_instance(colored.positions, colored.normals, colored.colors, colored.triangles);
  }
  auto edges = std::make_shared<srf_simulator::render::PointSet>();
  edges->lines = true;
  if (mesh) {
    const auto lifted = [&](std::uint32_t i) {
      const auto& p = mesh->positions[i];
      const auto& n = mesh->normals[i];
      return std::array<float, 3>{p[0] + n[0] * 0.0015F, p[1] + n[1] * 0.0015F, p[2] + n[2] * 0.0015F};
    };
    std::set<std::pair<std::uint32_t, std::uint32_t>> seen;
    for (const auto& t : mesh->triangles)
      for (int k = 0; k < 3; ++k) {
        auto a = t[static_cast<std::size_t>(k)], b = t[static_cast<std::size_t>((k + 1) % 3)];
        if (b < a) std::swap(a, b);
        if (!seen.insert({a, b}).second) continue;
        for (const auto& p : {lifted(a), lifted(b)}) {
          edges->positions.push_back({p[0], p[1], p[2]});
          edges->colors.push_back(height_color(p[2] - floor_at(p[0], p[1])));
        }
      }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  surface_mesh_ = std::move(instance);
  surface_mesh_height_ = std::move(height_instance);
  mesh_edges_ = std::move(edges);
}

void SceneViewNode::on_surface(const srf_engine::msgs::PointCloud2& cloud) {
  std::vector<std::array<float, 3>> points;
  auto surface = std::make_shared<srf_simulator::render::PointSet>();
  if (!srf_point_cloud_reconstruction::read_cloud(cloud, points, surface->colors)) return;
  surface->size = 0.01F;  // 칸 하나 (재구성 voxel_size 기본값)
  surface->positions.reserve(points.size());
  for (const auto& p : points) surface->positions.push_back({p[0], p[1], p[2]});
  std::lock_guard<std::mutex> lock(mutex_);
  surface_points_ = std::move(surface);
}

void SceneViewNode::on_objects(const srf_engine::msgs::MapMarkers& objects) {
  auto boxes = std::make_shared<srf_simulator::render::PointSet>();
  boxes->size = 0.006F;
  for (const auto& m : objects.markers) add_marker_box(m, *boxes);
  std::lock_guard<std::mutex> lock(mutex_);
  object_points_ = std::move(boxes);
}

void SceneViewNode::on_floor(const srf_engine::msgs::MapMarkers& cells) {
  std::map<std::pair<int, int>, double> z;
  const double size = !cells.markers.empty() && cells.markers.front().scale.x > 0.0 ? cells.markers.front().scale.x : 0.2;
  for (const auto& m : cells.markers)
    z[{static_cast<int>(std::floor(m.pose.position.x / size)), static_cast<int>(std::floor(m.pose.position.y / size))}] = m.pose.position.z;
  std::lock_guard<std::mutex> lock(mutex_);
  floor_z_ = std::move(z), floor_cell_ = size;
}

void SceneViewNode::set_labels(std::vector<srf_simulator::SharedScene::Label> labels) {
  std::lock_guard<std::mutex> lock(mutex_);
  labels_ = std::move(labels);
}

void SceneViewNode::update_scene() {
  std::optional<srf_engine::msgs::Transform> base;
  try {
    base = tf_buffer_.lookup_transform(map_frame_, base_frame_).transform;
  } catch (const std::exception&) {
  }
  std::optional<srf_engine::msgs::Transform> scanner;
  try {
    scanner = tf_buffer_.lookup_transform(map_frame_, scan_frame_).transform;
  } catch (const std::exception&) {
  }
  std::vector<srf_simulator::render::Instance> instances;
  std::vector<srf_simulator::SharedScene::Label> labels;
  auto snapshot = std::make_shared<srf_simulator::SimulatorSnapshot>();
  snapshot->time = now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    instances = floor_;
    if (surface_mesh_ && show_mesh_.value()) instances.push_back(*surface_mesh_);
    if (surface_mesh_height_ && show_mesh_height_.value()) instances.push_back(*surface_mesh_height_);
    for (const auto& points : {show_mesh_edges_.value() ? mesh_edges_ : nullptr, show_surface_points_.value() ? surface_points_ : nullptr,
                               show_live_.value() ? live_points_ : nullptr, show_depth_.value() ? depth_points_ : nullptr, fov_points_,
                               show_markers_.value() ? object_points_ : nullptr}) {
      if (!points) continue;
      srf_simulator::render::Instance instance;
      instance.points = points;
      instances.push_back(std::move(instance));
    }
    labels = show_markers_.value() ? labels_ : std::vector<srf_simulator::SharedScene::Label>{};
    stats_.pose = base.has_value();
    if (base) {
      const srf_engine::msgs::Pose2D pose{base->translation.x, base->translation.y, srf_engine::math::yaw_of(base->rotation)};
      snapshot->robot_pose = pose;
      if (robot_mesh_) {
        const std::size_t begin = instances.size();
        robot_mesh_->add_instances(pose, joints_, instances);
        for (std::size_t i = begin; i < instances.size(); ++i) {  // 진실 화면처럼 불투명하게
          instances[i].material.blend = srf_simulator::render::Blend::Opaque;
          instances[i].material.opacity = 1.0F;
        }
      }
    }
    if (scanner) {
      snapshot->scan_ranges = scan_ranges_;
      snapshot->scan_pose = {scanner->translation.x, scanner->translation.y, srf_engine::math::yaw_of(scanner->rotation)};
    }
  }
  snapshots_.set(std::move(snapshot));
  std::lock_guard<std::mutex> lock(scene_.mutex);
  scene_.instances = std::move(instances);
  scene_.labels = std::move(labels);
}

}  // namespace srf_recycling_ws::sim
