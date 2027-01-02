#include "engine/nodes/floor/floor_node.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <set>
#include <vector>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/urdf.hpp"

namespace chameleon {

namespace {
constexpr double kCell = 0.01, kAround = 1.3;       // m, a square, and how far it keeps them
constexpr double kFar = 1.2;                        // m from the camera: further away the heights are too rough
constexpr double kOver = 0.5;                       // m over the floor under it: nothing to step on
constexpr double kPlate = 0.1235;                   // m, base_link over base_footprint: it turns around that
constexpr double kOwn = 0.02;                       // m around its own legs
constexpr double kQuick = 0.35;                     // rad/s: while it tilts faster the time of the picture counts too much
constexpr double kSame = 0.02;                      // m
constexpr float kFollows = 0.3F;                    // the share of what is new
constexpr double kPeriod = 0.15;                     // s, between two pictures
constexpr double kBeside = 0.012;                   // m, two points side by side on the same thing
constexpr int kSure = 2, kMostSure = 5;            // pictures: from two on it counts. Behind a thing the camera sees something else each time
constexpr double kAhead = 0.10;                     // m in front of its middle
constexpr std::ptrdiff_t kGap = 45;                // squares: as far as the shadow of what it can step over

// A square that is like none or only one or two of those around it is a false point of the camera: real edges are longer
void clean(FloorMap& map) {
  const auto seen = map.z;
  const auto at = [&](std::ptrdiff_t row, std::ptrdiff_t column) {
    return row < 0 || column < 0 || row >= static_cast<std::ptrdiff_t>(map.high) || column >= static_cast<std::ptrdiff_t>(map.wide) ? std::numeric_limits<float>::quiet_NaN() : seen[static_cast<std::size_t>(row) * map.wide + static_cast<std::size_t>(column)];
  };
  for (std::ptrdiff_t row = 0; row < static_cast<std::ptrdiff_t>(map.high); ++row)
    for (std::ptrdiff_t column = 0; column < static_cast<std::ptrdiff_t>(map.wide); ++column) {
      float& z = map.z[static_cast<std::size_t>(row) * map.wide + static_cast<std::size_t>(column)];
      if (!std::isfinite(z)) continue;
      int alike = 0;
      for (std::ptrdiff_t i = -1; i <= 1; ++i)
        for (std::ptrdiff_t k = -1; k <= 1; ++k) alike += (i != 0 || k != 0) && std::abs(at(row + i, column + k) - z) < kSame;
      if (alike < 3) z = std::numeric_limits<float>::quiet_NaN();
    }
}
}  // namespace

FloorNode::FloorNode(srf_engine::Context& context, const std::string& name) : Node(context, name), listener_(buffer_, *this) {
  imu_ = subscribe<srf_engine::msgs::Imu>("imu/data", [this](const srf_engine::msgs::Imu& message) {
    if (message.orientation_covariance[0] < 0.0) return;
    const auto now = srf_engine::math::to_rpy(message.orientation);
    const std::lock_guard<std::mutex> lock(mutex_);
    tilts_.push_back({message.header.stamp, now.roll, now.pitch});
    while (tilts_.size() > 100) tilts_.pop_front();
  }, srf_engine::QOS_SENSOR_DATA);
  description_ = subscribe<srf_engine::msgs::String>(srf_engine::ROBOT_DESCRIPTION_TOPIC_NAME, [this](const srf_engine::msgs::String& description) {
    std::string warnings;
    auto shapes = srf_tf::body_shapes(srf_engine::parse_urdf(description.data), this->context().packages(), warnings);
    const std::lock_guard<std::mutex> lock(mutex_);
    body_ = std::move(shapes);
  }, srf_engine::QOS_LATCHED);
  lens_ = subscribe<srf_engine::msgs::CameraInfo>("camera/depth/camera_info", [this](const srf_engine::msgs::CameraInfo& info) {
    const std::lock_guard<std::mutex> lock(mutex_);
    k_ = {info.k[0], info.k[4], info.k[2], info.k[5]};
  }, srf_engine::QOS_SENSOR_DATA);
  depth_ = subscribe<srf_engine::msgs::Image>("camera/depth/image_rect_raw", [this](const srf_engine::msgs::Image& depth) { look(depth); }, srf_engine::QOS_SENSOR_DATA);
}

void FloorNode::look(const srf_engine::msgs::Image& depth) {
  const double stamp = depth.header.stamp;
  if (stamp - last_ < kPeriod && stamp >= last_) return;
  Tilt tilt{};
  std::array<double, 4> k{};
  std::vector<srf_tf::BodyShape> shapes;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (k_[0] <= 0.0) return;
    k = k_, shapes = body_;
    const auto after = std::find_if(tilts_.begin(), tilts_.end(), [&](const Tilt& one) { return one.time >= stamp; });
    if (after == tilts_.begin() || after == tilts_.end()) {
      if (tilts_.empty() || std::abs(tilts_.back().time - stamp) > 0.1) return;
      tilt = tilts_.back();
    } else {
      const auto before = std::prev(after);
      const double dt = after->time - before->time, t = dt > 0.0 ? (stamp - before->time) / dt : 0.0;
      if (dt > 0.0 && std::max(std::abs(after->roll - before->roll), std::abs(after->pitch - before->pitch)) > kQuick * dt) return;
      tilt = {stamp, before->roll + (after->roll - before->roll) * t, before->pitch + (after->pitch - before->pitch) * t};
    }
  }
  srf_engine::msgs::Transform camera, here;
  try {
    camera = buffer_.lookup_transform("base_link", depth.header.frame_id).transform;
    here = buffer_.lookup_transform("odom", "base_footprint", stamp, 0.1).transform;
  } catch (const std::exception&) {
    return;
  }
  struct Part { const srf_tf::BodyShape* shape; srf_engine::msgs::Transform from_base; };
  std::vector<Part> parts;
  for (const auto& shape : shapes) try {
      parts.push_back({&shape, srf_engine::math::inverse(srf_engine::math::compose(buffer_.lookup_transform("base_link", shape.link, stamp).transform, shape.link_from_shape))});
    } catch (const std::exception&) {  // no TF of that part at that time
    }
  const auto turned = srf_engine::math::from_rpy(tilt.roll, tilt.pitch, srf_engine::math::to_rpy(here.rotation).yaw);
  const double x0 = here.translation.x, y0 = here.translation.y, z0 = here.translation.z;
  const auto key = [](double x, double y) { return Key{static_cast<std::int32_t>(std::floor(y / kCell)), static_cast<std::int32_t>(std::floor(x / kCell))}; };
  if (squares_.empty())  // it stands on a floor
    for (double x = -0.28; x <= 0.36; x += kCell / 2.0)
      for (double y = -0.30; y <= 0.30; y += kCell / 2.0) {
        const auto at = srf_engine::math::rotate(here.rotation, srf_engine::msgs::Vector3{x, y, 0.0});
        squares_[key(x0 + at.x, y0 + at.y)] = {static_cast<float>(z0), kSure};
      }
  std::map<Key, std::vector<float>> seen;
  const auto wide = static_cast<std::size_t>(depth.width), high = static_cast<std::size_t>(depth.height);
  if (depth.encoding != "16UC1" || depth.step < wide * 2 || depth.data.size() < depth.step * high || wide < 3 || high < 3) return;
  last_ = stamp;
  std::vector<srf_engine::msgs::Vector3> points(wide * high, {0.0, 0.0, std::numeric_limits<double>::quiet_NaN()});
  for (std::size_t v = 0; v < high; ++v)
    for (std::size_t u = 0; u < wide; ++u) {
      std::uint16_t mm = 0;
      std::memcpy(&mm, depth.data.data() + v * depth.step + u * 2, 2);
      const double far = mm / 1000.0;
      if (mm == 0 || far > kFar) continue;
      const auto body = srf_engine::math::apply(camera, srf_engine::msgs::Point{(static_cast<double>(u) - k[2]) / k[0] * far, (static_cast<double>(v) - k[3]) / k[1] * far, far});
      const srf_engine::msgs::Vector3 point{body.x, body.y, body.z};
      if (std::any_of(parts.begin(), parts.end(), [&](const Part& part) { return srf_tf::inside(*part.shape, srf_engine::math::apply(part.from_base, point), kOwn); })) continue;
      auto at = srf_engine::math::rotate(turned, point);
      at.x += x0, at.y += y0, at.z += z0 + kPlate;
      points[v * wide + u] = at;
    }
  for (std::size_t v = 1; v + 1 < high; ++v)
    for (std::size_t u = 1; u + 1 < wide; ++u) {
      const auto& at = points[v * wide + u];
      if (!(std::abs(at.z - z0) < kOver)) continue;
      int alike = 0;  // at the edge of a thing the camera sees points in the air between it and what is behind: these are as high as none beside them
      for (const auto& other : {points[v * wide + u - 1], points[v * wide + u + 1], points[(v - 1) * wide + u], points[(v + 1) * wide + u]}) alike += std::abs(other.z - at.z) < kBeside;
      if (alike >= 3) seen[key(at.x, at.y)].push_back(static_cast<float>(at.z));
    }
  std::map<Key, float> now;
  for (auto& [where, heights] : seen) {
    if (heights.size() < 2) continue;
    const auto high = heights.begin() + static_cast<std::ptrdiff_t>(heights.size() * 9 / 10);  // an edge counts as what is on top of it, but the highest may be a false one
    std::nth_element(heights.begin(), high, heights.end());
    now[where] = *high;
  }
  for (const auto& [where, z] : now) {
    const auto [square, fresh] = squares_.try_emplace(where, Square{z, 1});
    if (fresh) continue;
    auto& old = square->second;
    if (std::abs(z - old.z) < kSame) old.z += kFollows * (z - old.z), old.sure = std::min(old.sure + 1, kMostSure);
    else if (--old.sure <= 0) old = {z, 1};  // it was wrong, or something has changed
  }
  // Where the camera looked through a square, under what is remembered there, it is not there: the top of a step that ends earlier, as the place it believes to be at is some centimetres off after a while
  const auto lens = srf_engine::math::rotate(turned, camera.translation);
  const double lx = x0 + lens.x, ly = y0 + lens.y, lz = z0 + kPlate + lens.z;
  std::set<Key> through;
  for (std::size_t v = 1; v < high; v += 3)
    for (std::size_t u = 1; u < wide; u += 3) {
      const auto& hit = points[v * wide + u];
      const double way = std::hypot(hit.x - lx, hit.y - ly);
      if (!std::isfinite(hit.z)) continue;
      for (double far = way - 2.0 * kCell; far > kCell; far -= kCell) {
        const double t = far / way;
        const Key where = key(lx + (hit.x - lx) * t, ly + (hit.y - ly) * t);
        if (const auto square = squares_.find(where); square != squares_.end() && lz + (hit.z - lz) * t < square->second.z - kSame) through.insert(where);
      }
    }
  for (const auto& where : through)
    if (const auto square = squares_.find(where); --square->second.sure <= 0) squares_.erase(square);
  std::erase_if(squares_, [&](const auto& one) { return std::abs((one.first.second + 0.5) * kCell - x0) > kAround || std::abs((one.first.first + 0.5) * kCell - y0) > kAround; });
  FloorMap map;
  const Key corner = key(x0 - kAround, y0 - kAround);
  map.cell = kCell, map.x = corner.second * kCell, map.y = corner.first * kCell, map.wide = map.high = static_cast<std::size_t>(std::lround(2.0 * kAround / kCell)) + 1;
  map.z.assign(map.wide * map.high, std::numeric_limits<float>::quiet_NaN());
  for (const auto& [where, square] : squares_) {
    const auto row = static_cast<std::size_t>(where.first - corner.first), column = static_cast<std::size_t>(where.second - corner.second);
    if (square.sure >= kSure && row < map.high && column < map.wide) map.z[row * map.wide + column] = square.z;
  }
  clean(map);
  guess(map, x0, y0, srf_engine::math::to_rpy(here.rotation).yaw);
  publish(kFloorTopic, map.message(stamp), srf_engine::QOS_SENSOR_DATA);
}

// Behind a thing, and behind an edge down, the camera does not see the floor: it is taken to go on as it does where it is seen again, as high as the side that is further away. Only a guess: a foot feels for it before it carries (climb.hpp)
void FloorNode::guess(FloorMap& map, double x0, double y0, double yaw) {
  const auto good = map.z;
  for (std::size_t i = 0; i < good.size(); ++i) {
    if (std::isfinite(good[i])) continue;
    const double x = map.x + (static_cast<double>(i % map.wide) + 0.5) * map.cell, y = map.y + (static_cast<double>(i / map.wide) + 0.5) * map.cell, dx = x - x0, dy = y - y0;
    const Key where{static_cast<std::int32_t>(std::floor(y / kCell)), static_cast<std::int32_t>(std::floor(x / kCell))};
    if (std::cos(yaw) * dx + std::sin(yaw) * dy < kAhead) {  // it has come past it: what it took it for when it was ahead
      if (const auto old = guesses_.find(where); old != guesses_.end()) map.z[i] = old->second;
      continue;
    }
    struct Line { double from; std::ptrdiff_t step, place, size; };
    std::array<Line, 2> lines{{{dx, 1, static_cast<std::ptrdiff_t>(i % map.wide), static_cast<std::ptrdiff_t>(map.wide)}, {dy, static_cast<std::ptrdiff_t>(map.wide), static_cast<std::ptrdiff_t>(i / map.wide), static_cast<std::ptrdiff_t>(map.high)}}};
    if (std::abs(dy) > std::abs(dx)) std::swap(lines[0], lines[1]);  // the one it looks along first
    for (const auto& [from, step, place, size] : lines) {
      std::ptrdiff_t back = 1, on = 1;
      const auto value = [&](std::ptrdiff_t far) { return place + far < 0 || place + far >= size ? std::numeric_limits<float>::quiet_NaN() : good[static_cast<std::size_t>(static_cast<std::ptrdiff_t>(i) + far * step)]; };
      while (back <= kGap && !std::isfinite(value(-back))) ++back;
      while (on <= kGap && !std::isfinite(value(on))) ++on;
      if (back + on <= kGap + 1 && std::isfinite(value(-back)) && std::isfinite(value(on))) {
        map.z[i] = guesses_[where] = from < 0.0 ? value(-back) : value(on);
        break;
      }
    }
  }
  std::erase_if(guesses_, [&](const auto& one) { return std::abs((one.first.second + 0.5) * kCell - x0) > kAround || std::abs((one.first.first + 0.5) * kCell - y0) > kAround; });
}

}  // namespace chameleon
