#include "robot_body.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include "nodes/artifacts.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/math.hpp"

namespace rl_recycling {
namespace math = srf_engine::math;
using srf_engine::msgs::Point;
using srf_engine::msgs::Transform;

std::map<std::string, Transform> link_poses(const srf_engine::UrdfRobot& robot, const std::map<std::string, double>& joints) {
  std::map<std::string, Transform> poses{{robot.root, math::kIdentity}};
  for (bool added = true; added;) {  // 부모가 먼저 놓일 때까지 되풀이
    added = false;
    for (const auto& j : robot.joints) {
      const auto parent = poses.find(j.parent);
      if (parent == poses.end() || poses.count(j.child)) continue;
      const auto value = joints.find(j.name);
      const double q = value == joints.end() ? 0.0 : value->second;
      Transform moved = math::kIdentity;
      if (j.type == "prismatic") moved.translation = {j.axis[0] * q, j.axis[1] * q, j.axis[2] * q};
      else if (j.movable()) moved.rotation = math::from_axis_angle({j.axis[0], j.axis[1], j.axis[2]}, q);
      Transform origin;
      origin.translation = {j.xyz[0], j.xyz[1], j.xyz[2]};
      origin.rotation = math::from_rpy(j.rpy[0], j.rpy[1], j.rpy[2]);
      poses[j.child] = math::compose(math::compose(parent->second, origin), moved);
      added = true;
    }
  }
  return poses;
}

std::vector<Point> shape_corners(const srf_tf::BodyShape& shape, const Transform& link_pose) {
  const Transform pose = math::compose(link_pose, shape.link_from_shape);
  std::vector<Point> out;
  const auto& h = shape.half;
  if (shape.kind == srf_tf::BodyShape::Kind::Cylinder) {
    constexpr int kSides = 32;  // 원기둥을 감싸는 (안에 넣는 것이 아니라) 32 각기둥
    const double r = h[0] / std::cos(math::kPi / kSides);
    for (int k = 0; k < kSides; ++k)
      for (const double z : {-h[2], h[2]}) {
        const double a = (2 * k + 1) * math::kPi / kSides;
        out.push_back(math::apply(pose, Point{r * std::cos(a), r * std::sin(a), z}));
      }
  } else {  // 구는 감싸는 상자로 (지금 모델에는 없다)
    for (const double x : {-h[0], h[0]})
      for (const double y : {-h[1], h[1]})
        for (const double z : {-h[2], h[2]}) out.push_back(math::apply(pose, Point{x, y, z}));
  }
  return out;
}

std::vector<Point> convex_hull(std::vector<Point> points) {
  std::sort(points.begin(), points.end(), [](const Point& a, const Point& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
  const auto half = [](const auto& from, const auto& to) {
    std::vector<Point> out;
    for (auto p = from; p != to; ++p) {
      while (out.size() > 1) {
        const auto &a = out[out.size() - 2], &b = out.back();
        if ((b.x - a.x) * (p->y - a.y) - (b.y - a.y) * (p->x - a.x) > 1e-7) break;  // 거의 한 줄인 점은 버린다 (0.1 mm 남짓)
        out.pop_back();
      }
      out.push_back(*p);
    }
    if (!out.empty()) out.pop_back();
    return out;
  };
  auto hull = half(points.begin(), points.end());
  const auto top = half(points.rbegin(), points.rend());
  hull.insert(hull.end(), top.begin(), top.end());
  return hull;
}

bool inside_footprint(const std::vector<Point>& footprint, double x, double y) {
  for (std::size_t i = 0; i < footprint.size(); ++i) {
    const auto &a = footprint[i], &b = footprint[(i + 1) % footprint.size()];
    if ((b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x) < -1e-6) return false;
  }
  return footprint.size() >= 3;
}

std::vector<Point> robot_footprint(const srf_engine::UrdfRobot& robot, const std::map<std::string, std::string>& packages, const std::array<double, 4>& arm) {
  std::string warnings;
  const auto shapes = srf_tf::body_shapes(robot, packages, warnings);
  if (!warnings.empty() || shapes.empty()) throw std::runtime_error("robot_footprint: 충돌 모양을 다 읽지 못했다: " + warnings);
  std::vector<Point> points;
  for (const bool open : {false, true}) {
    std::map<std::string, double> joints;
    for (int k = 0; k < 4; ++k) joints["joint" + std::to_string(k + 1)] = arm[static_cast<std::size_t>(k)];
    for (const auto& j : robot.joints)
      if (j.type == "prismatic") joints[j.name] = open ? j.upper : j.lower;  // 집게
    const auto poses = link_poses(robot, joints);
    for (const auto& shape : shapes)
      for (const auto& p : shape_corners(shape, poses.at(shape.link))) points.push_back(p);
  }
  return convex_hull(std::move(points));
}

std::vector<Point> robot_footprint(const srf_engine::Context& context, const std::string& urdf_path) {
  const auto read = [](const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("robot_footprint: 못 읽었다: " + path.string());
    return std::string(std::istreambuf_iterator<char>(in), {});
  };
  const auto poses = srf_engine::Json::parse(read(configs_dir(context) / "poses" / "manipulator.json"));
  const auto& joints = poses ? (*poses)["poses"]["cruise"]["joints"] : srf_engine::Json{};
  if (!joints.is_array() || joints.as_array().size() != 4) throw std::runtime_error("robot_footprint: manipulator.json 에 cruise 자세가 없다");
  std::array<double, 4> arm{};
  for (std::size_t k = 0; k < 4; ++k) arm[k] = joints.as_array()[k].as_double();
  return robot_footprint(srf_engine::parse_urdf(read(urdf_path)), context.packages(), arm);
}

std::vector<Point> carrying_footprint(std::vector<Point> footprint) {
  footprint.push_back({0.167, 0.045, 0.0});
  footprint.push_back({0.167, -0.045, 0.0});
  return convex_hull(std::move(footprint));
}

std::vector<double> body_box(const std::vector<Point>& footprint, double margin) {
  double x0 = 0.0, x1 = 0.0, y = 0.0;
  for (const auto& p : footprint) x0 = std::min(x0, p.x), x1 = std::max(x1, p.x), y = std::max(y, std::abs(p.y));
  return {x0 - margin, x1 + margin, -y - margin, y + margin};
}

bool touches_more(const std::vector<Point>& footprint, const std::vector<Point>& cells, double dx, double dyaw, double half) {
  const double c = std::cos(dyaw), s = std::sin(dyaw);
  const auto touches = [&](const Point& p, bool moved) {
    for (const double u : {-half, 0.0, half})
      for (const double v : {-half, 0.0, half}) {
        const double x = p.x + u, y = p.y + v, x1 = x - dx;
        if (moved ? inside_footprint(footprint, c * x1 + s * y, -s * x1 + c * y) : inside_footprint(footprint, x, y)) return true;
      }
    return false;
  };
  return std::any_of(cells.begin(), cells.end(), [&](const Point& p) { return !touches(p, false) && touches(p, true); });
}

double room_shift(const std::vector<Point>& footprint, const std::vector<Point>& cells, double reach, double need, double half) {
  const auto clearance = [&](double s) {
    double best = 10.0;
    for (const auto& p : cells) best = std::min(best, std::hypot(p.x - s, p.y) - half);
    return best;
  };
  double best = clearance(0.0), best_s = 0.0;
  if (best >= need) return 0.0;
  bool open[2] = {true, true};  // 뒤 · 앞
  for (int k = 1; k * 0.02 <= reach + 1e-9; ++k)
    for (const int way : {0, 1}) {
      const double s = (way == 0 ? -0.02 : 0.02) * k;
      if (!open[way] || !(open[way] = !touches_more(footprint, cells, s, 0.0, half))) continue;
      const double c = clearance(s);
      if (c >= need) return s;
      if (c > best + 0.01) best = c, best_s = s;
    }
  return best_s;
}

double farthest(const std::vector<Point>& footprint) {
  double r = 0.0;
  for (const auto& p : footprint) r = std::max(r, std::hypot(p.x, p.y));
  return r;
}

namespace {
std::vector<double> ahead(const std::vector<Point>& footprint, double front, double side) {  // 바퀴 축부터 몸 앞 끝 + front 까지, 몸 옆 끝 + side
  double x = 0.0, y = 0.0;
  for (const auto& p : footprint) x = std::max(x, p.x), y = std::max(y, std::abs(p.y));
  x += front, y += side;
  return {x, y, x, -y, 0.0, -y, 0.0, y};
}
}  // namespace

std::vector<double> stop_polygon(const std::vector<Point>& footprint) { return ahead(footprint, 0.06, 0.01); }
std::vector<double> slow_polygon(const std::vector<Point>& footprint) { return ahead(footprint, 0.20, 0.04); }

std::string footprint_string(const std::vector<Point>& footprint) {
  std::string out = "[";
  for (const auto& p : footprint) {
    char one[64];
    std::snprintf(one, sizeof(one), "%s[%.4f, %.4f]", out.size() > 1 ? ", " : "", p.x, p.y);
    out += one;
  }
  return out + "]";
}

}  // namespace rl_recycling
