// 카메라 둘을 합친 구름 (point_cloud_merge → merged/pointcloud) 이 서로 맞는지 잰다 — "각이 안 틀어지게" (시뮬레이터에 다른 프로세스로 붙는다, walk_check 처럼).
//   합친 구름을 vp_* (센서 자리) 로 카메라마다 가른다. 벽 높이 띠 (바닥에서 0.4 ~ 2.0 m) 의 점을 바닥에 눌러 2D 로:
//   --mode overlap  (handheld2, 서 있을 때) 두 카메라가 함께 보는 곳을 ICP (B → A) — 남는 이동 · 회전 = 두 카메라의 어긋남
//   --mode flip     (turtlebot2, 앞 · 뒤라 겹치지 않는다) 서서 앞 카메라 구름을 odom 에 쌓고, 제자리에서 180° 돌아 뒤 카메라 구름을 쌓아 ICP (뒤 → 앞).
//                   odom 은 --no-noise 시뮬에서 바퀴 = 진실이라 남는 것 = 카메라 자리 · 합치기 오차
//   --mode overlap --rate R  같은 것을 R rad/s 로 돌면서 (handheld2 는 두 카메라가 같은 순간에 찍는다 — 돌아도 맞아야 한다)
//   --mode spin     (turtlebot2, odom = 진실인 --no-noise) 45° 마다 서서 두 카메라로 기준 지도를 odom 에 쌓고, --rate (rad/s) 로 빠르게 돌며 장마다
//                   카메라 구름을 기준 시각의 odom 자리에 놓아 기준 지도에 ICP — 남는 회전 · 이동. 움직임 보정이 틀리면 늦게 찍은 카메라가 (ω × 어긋난 시간) 만큼 돈다
//   --pose odom|truth  spin · flip 에서 몸을 놓을 자리: odom (TF — --no-noise 터틀봇) 또는 sim/truth 의 진실 자세 (손에 든 몸 — odom 이 ICP 라 진실이 아니다)
//   --png PREFIX     위에서 본 그림 (카메라마다 색: 0 주황 · 1 하늘) — <PREFIX>_frame.png (base_link 한 장) · <PREFIX>_odom.png (odom 에 쌓은 것)
#include <QImage>
#include <QPainter>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "srf_cartographer/scan_matcher.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;
using XY = std::vector<std::pair<double, double>>;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = 180.0 / kPi;

struct Part {  // 한 카메라의 점 (base_link) 과 그 센서 자리
  std::array<float, 3> viewpoint{};
  std::vector<std::array<float, 3>> points;
};
struct Frame {
  double stamp = 0.0;
  std::vector<Part> parts;  // vp 가 나온 차례
};

class Checker final : public Node {
 public:
  Checker(Context& context, const std::string& topic, const std::vector<std::string>& inputs) : Node(context, "rgbd_slam_merge_check"), listener_(buffer, *this) {
    for (const auto& input : inputs)  // --mode stamps: 카메라마다 구름이 온 차례와 시각
      subscribe<msgs::PointCloud2>(input, [this, input](const msgs::PointCloud2& m) {
        std::lock_guard<std::mutex> lock(mutex);
        arrivals.emplace_back(input, m.header.stamp);
      }, QOS_SENSOR_DATA);
    subscribe<msgs::PointCloud2>(topic + "", [this](const msgs::PointCloud2& m) {
      std::lock_guard<std::mutex> lock(mutex);
      arrivals.emplace_back("=> " + std::to_string(m.width * m.height) + " 점", m.header.stamp);
    }, QOS_SENSOR_DATA);
    subscribe<msgs::PointCloud2>(topic, [this](const msgs::PointCloud2& m) {
      std::vector<std::array<float, 3>> points, vp;
      std::vector<std::array<std::uint8_t, 3>> colors;
      if (!read_cloud(m, points, colors) || !read_viewpoints(m, vp)) return;
      Frame frame{m.header.stamp, {}};
      for (std::size_t i = 0; i < points.size(); ++i) {
        auto it = std::find_if(frame.parts.begin(), frame.parts.end(), [&](const Part& p) { return p.viewpoint == vp[i]; });
        if (it == frame.parts.end()) frame.parts.push_back(Part{vp[i], {}}), it = frame.parts.end() - 1;
        it->points.push_back(points[i]);
      }
      std::sort(frame.parts.begin(), frame.parts.end(), [](const Part& a, const Part& b) { return a.viewpoint[0] + a.viewpoint[1] > b.viewpoint[0] + b.viewpoint[1]; });  // 앞 (x 큰 쪽) 먼저
      std::lock_guard<std::mutex> lock(mutex);
      frames.push_back(std::move(frame));
      if (frames.size() > 50) frames.pop_front();
    }, QOS_SENSOR_DATA);
    subscribe<msgs::String>("sim/truth", [this](const msgs::String& m) {  // 시뮬레이터의 진실 자세 (t · x · y · yaw, 10 Hz)
      const auto json = Json::parse(m.data);
      if (!json) return;
      std::lock_guard<std::mutex> lock(mutex);
      truth.push_back({(*json)["t"].as_double(), (*json)["robot"]["x"].as_double(), (*json)["robot"]["y"].as_double(), (*json)["robot"]["yaw"].as_double()});
      if (truth.size() > 3000) truth.pop_front();
    });
  }
  // stamp 의 진실 자세 (앞뒤 표본 사이를 선형으로 — 일정하게 도는 동안은 정확하다)
  std::optional<std::array<double, 3>> truth_at(double stamp) {
    std::lock_guard<std::mutex> lock(mutex);
    for (std::size_t i = 1; i < truth.size(); ++i) {
      const auto& a = truth[i - 1];
      const auto& b = truth[i];
      if (a[0] > stamp || b[0] < stamp || b[0] <= a[0]) continue;
      const double r = (stamp - a[0]) / (b[0] - a[0]);
      return std::array<double, 3>{a[1] + r * (b[1] - a[1]), a[2] + r * (b[2] - a[2]), a[3] + r * std::remainder(b[3] - a[3], 2 * kPi)};
    }
    return std::nullopt;
  }
  void turn(double rate) {
    msgs::Twist twist;
    twist.angular.z = rate;
    publish("cmd_vel", twist, QOS_COMMAND);
  }
  std::optional<Frame> next(double timeout = 3.0) {  // 새로 온 장 하나 (기다린다)
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    while (std::chrono::steady_clock::now() < until) {
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (!frames.empty()) {
          Frame f = std::move(frames.front());
          frames.pop_front();
          return f;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return std::nullopt;
  }
  void drop() {
    std::lock_guard<std::mutex> lock(mutex);
    frames.clear();
  }

  srf_tf::Buffer buffer;
  std::mutex mutex;
  std::deque<Frame> frames;
  std::deque<std::array<double, 4>> truth;  // (t, x, y, yaw)
  std::vector<std::pair<std::string, double>> arrivals;

 private:
  srf_tf::TransformListener listener_;
};

// 벽 높이 띠의 점 → 2D (1 cm 칸마다 하나). move: base_link → 놓을 좌표계
XY band(const std::vector<std::array<float, 3>>& points, double zmin, double zmax, const msgs::Transform& move) {
  XY out;
  std::unordered_set<std::uint64_t> seen;
  for (const auto& p : points) {
    if (p[2] < zmin || p[2] > zmax) continue;
    const auto q = math::apply(move, msgs::Vector3{p[0], p[1], p[2]});
    const auto i = static_cast<std::int32_t>(std::floor(q.x / 0.01)), j = static_cast<std::int32_t>(std::floor(q.y / 0.01));
    if (seen.insert((static_cast<std::uint64_t>(static_cast<std::uint32_t>(i)) << 32) | static_cast<std::uint32_t>(j)).second) out.emplace_back(q.x, q.y);
  }
  return out;
}

struct Fit {
  double x = 0.0, y = 0.0, th = 0.0, rms = 0.0;
  std::size_t inliers = 0;
};
// 2D ICP 점 대 선 (dst 의 이웃으로 구한 법선 — 벽을 따라 미끄러지는 오차 없이): src 를 dst 에 맞추는 변환 (원점 둘레 회전 + 이동)
constexpr double kCell = 0.1;
std::uint64_t key(std::int64_t i, std::int64_t j) { return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(i)) << 32) | static_cast<std::uint32_t>(j); }
std::int64_t cell_of(double v) { return static_cast<std::int64_t>(std::floor(v / kCell)); }

struct Target {  // ICP 가 맞출 점: 칸 (찾기) · 점마다 법선 (한 번만 만든다)
  XY points;
  std::unordered_map<std::uint64_t, std::vector<std::size_t>> grid;
  std::vector<std::optional<std::pair<double, double>>> normal;
};

Target make_target(const XY& dst) {
  Target target{dst, {}, std::vector<std::optional<std::pair<double, double>>>(dst.size())};
  auto& grid = target.grid;
  auto& normal = target.normal;
  for (std::size_t k = 0; k < dst.size(); ++k) grid[key(cell_of(dst[k].first), cell_of(dst[k].second))].push_back(k);
  // dst 점마다 법선: 6 cm 안 이웃의 주성분 — 선이 아니면 (모서리 · 흩어진 점) 안 쓴다
  for (std::size_t k = 0; k < dst.size(); ++k) {
    double n = 0, mx = 0, my = 0, xx = 0, yy = 0, xy = 0;
    const auto [x, y] = dst[k];
    for (int di = -1; di <= 1; ++di)
      for (int dj = -1; dj <= 1; ++dj) {
        const auto cell = grid.find(key(cell_of(x) + di, cell_of(y) + dj));
        if (cell == grid.end()) continue;
        for (const auto m : cell->second) {
          const double px = dst[m].first - x, py = dst[m].second - y;
          if (px * px + py * py > 0.06 * 0.06) continue;
          n += 1, mx += px, my += py, xx += px * px, yy += py * py, xy += px * py;
        }
      }
    if (n < 5) continue;
    mx /= n, my /= n, xx = xx / n - mx * mx, yy = yy / n - my * my, xy = xy / n - mx * my;
    const double mean = 0.5 * (xx + yy), spread = std::sqrt(0.25 * (xx - yy) * (xx - yy) + xy * xy), low = mean - spread, high = mean + spread;
    if (high <= 0 || low / high > 0.05) continue;
    const double angle = 0.5 * std::atan2(2 * xy, xx - yy);  // 선 방향 → 법선은 직각
    normal[k] = std::pair(-std::sin(angle), std::cos(angle));
  }
  return target;
}

Fit icp(const XY& src, const Target& target) {
  const auto& dst = target.points;
  const auto& grid = target.grid;
  const auto& normal = target.normal;
  Fit f;
  for (int it = 0; it < 40; ++it) {
    const double gate = it < 10 ? 0.1 : 0.04, c = std::cos(f.th), s = std::sin(f.th);
    double h[3][3] = {}, g[3] = {}, err = 0;
    std::size_t used = 0;
    for (const auto& [px, py] : src) {
      const double qx = c * px - s * py + f.x, qy = s * px + c * py + f.y;
      double best = gate * gate;
      std::optional<std::size_t> found;
      for (int di = -1; di <= 1; ++di)
        for (int dj = -1; dj <= 1; ++dj) {
          const auto cell = grid.find(key(cell_of(qx) + di, cell_of(qy) + dj));
          if (cell == grid.end()) continue;
          for (const auto k : cell->second) {
            const double d = (dst[k].first - qx) * (dst[k].first - qx) + (dst[k].second - qy) * (dst[k].second - qy);
            if (d < best) best = d, found = k;
          }
        }
      if (!found || !normal[*found]) continue;
      const auto [nx, ny] = *normal[*found];
      const double r = nx * (qx - dst[*found].first) + ny * (qy - dst[*found].second);
      const double j[3] = {nx, ny, -nx * qy + ny * qx};
      for (int a = 0; a < 3; ++a) {
        g[a] += j[a] * r;
        for (int b = 0; b < 3; ++b) h[a][b] += j[a] * j[b];
      }
      err += r * r, ++used;
    }
    if (used < 20) return f;
    // 3x3 풀기 (크라메르)
    const auto det3 = [](const double m[3][3]) {
      return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    };
    const double d = det3(h);
    if (std::abs(d) < 1e-12) return f;  // 벽 한 방향뿐: 풀리지 않는다
    double step[3];
    for (int col = 0; col < 3; ++col) {
      double m[3][3];
      for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b) m[a][b] = b == col ? -g[a] : h[a][b];
      step[col] = det3(m) / d;
    }
    const double dc = std::cos(step[2]), ds = std::sin(step[2]);
    const double nx = dc * f.x - ds * f.y + step[0], ny = ds * f.x + dc * f.y + step[1];
    f.x = nx, f.y = ny, f.th += step[2];
    f.rms = std::sqrt(err / static_cast<double>(used)), f.inliers = used;
  }
  return f;
}

XY voxel(const XY& points) {  // 1 cm 칸으로 다시 솎는다
  std::vector<std::array<float, 3>> p;
  for (const auto& [x, y] : points) p.push_back({static_cast<float>(x), static_cast<float>(y), 1.0F});
  return band(p, 0.0, 2.0, msgs::Transform{});
}

double fold90(double a) {  // (-45°, 45°]
  while (a > kPi / 4) a -= kPi / 2;
  while (a <= -kPi / 4) a += kPi / 2;
  return a;
}

std::optional<double> direction(const XY& points) {
  const auto d = srf_cartographer::wall_direction(points, 0.25);
  if (!d || d->second < 0.5) return std::nullopt;  // 벽이 선으로 안 선다 (가구 · 바닥뿐)
  return d->first;
}

double percentile(std::vector<double> v, double p) {
  if (v.empty()) return NAN;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size())))];
}

void save_png(const std::string& path, const std::vector<XY>& layers, double cx, double cy, double half) {
  constexpr int kSize = 900;
  QImage image(kSize, kSize, QImage::Format_RGB32);
  image.fill(QColor(18, 20, 24));
  QPainter painter(&image);
  const double scale = kSize / (2.0 * half);
  painter.setPen(QColor(45, 48, 55));
  for (double g = std::ceil(cx - half); g <= cx + half; g += 1.0) painter.drawLine(QPointF((g - cx + half) * scale, 0), QPointF((g - cx + half) * scale, kSize));
  for (double g = std::ceil(cy - half); g <= cy + half; g += 1.0) painter.drawLine(QPointF(0, (cy + half - g) * scale), QPointF(kSize, (cy + half - g) * scale));
  const QColor colors[] = {QColor(255, 150, 40), QColor(60, 200, 255), QColor(160, 255, 120)};
  for (std::size_t l = 0; l < layers.size(); ++l)
    for (const auto& [x, y] : layers[l]) {
      const int u = static_cast<int>((x - cx + half) * scale), v = static_cast<int>((cy + half - y) * scale);
      if (u >= 0 && v >= 0 && u < kSize && v < kSize) image.setPixelColor(u, v, colors[l % 3]);
    }
  painter.setPen(QColor(255, 255, 255));
  painter.drawEllipse(QPointF(half * scale, half * scale), 4, 4);  // 가운데 (몸 · 원점)
  painter.end();
  if (!image.save(QString::fromStdString(path))) std::printf("[WARN] %s 를 쓰지 못했다\n", path.c_str());
  else std::printf("  그림: %s\n", path.c_str());
}
}  // namespace

int main(int argc, char** argv) {
  Args args(argc, argv);
  if (args.help()) return std::printf("usage: rgbd_slam_merge_check [--server HOST:PORT] …   붙을 App, 안 주면 127.0.0.1:9000. 나머지 옵션은 이 소스의 맨 위 주석\n"), 0;
  const std::string robot = args.get("--server", std::string("127.0.0.1:9000"));
  const std::string mode = args.get("--mode", std::string("spin"));
  const std::string png = args.get("--png", std::string());
  const double rate = args.get("--rate", 1.5), seconds = args.get("--seconds", 8.0);
  const double max_cm = args.get("--max-cm", 1.0), max_deg = args.get("--max-deg", 0.3);
  net::PeerNetworkOptions network;
  network.name = "rgbd_slam_merge_check";
  network.servers = {robot};
  network.security = false;  // 붙는 앱 (개발 중) 이 끈 것과 같게
  Checker* checker = nullptr;
  App app([&](Context& context) {
    std::vector<std::unique_ptr<Node>> nodes;
    std::vector<std::string> inputs;  // --inputs a,b (--mode stamps)
    std::string list = args.get("--inputs", std::string());
    for (std::size_t at = 0; !list.empty();) {
      at = list.find(',');
      inputs.push_back(list.substr(0, at));
      list = at == std::string::npos ? "" : list.substr(at + 1);
    }
    auto node = std::make_unique<Checker>(context, args.get("--cloud", std::string("merged/pointcloud")), inputs);
    checker = node.get();
    nodes.push_back(std::move(node));
    return nodes;
  }, network);
  auto& c = *checker;
  if (!c.next(60.0)) {
    std::printf("[FAIL] 합친 구름이 안 온다 (시뮬레이터 · point_cloud_merge)\n");
    return 1;
  }
  // base_link 높이 (base_footprint → base_link) — 벽 띠는 바닥에서 0.4 ~ 2.0 m
  double height = 0.0;
  try {
    height = c.buffer.lookup_transform("base_footprint", "base_link", std::nullopt, 5.0).transform.translation.z;
  } catch (const std::exception& e) {
    std::printf("[FAIL] base_footprint → base_link TF 없음: %s\n", e.what());
    return 1;
  }
  const double zmin = 0.4 - height, zmax = 2.0 - height;
  // 몸을 놓을 자리: --pose odom (TF odom → base_link — --no-noise 터틀봇은 바퀴 odom = 진실) · --pose truth (sim/truth 의 진실 자세를 구름 시각으로 보간 — 손에 든 몸)
  const bool use_truth = args.get("--pose", std::string("odom")) == "truth";
  const auto odom_from = [&](double stamp) -> std::optional<msgs::Transform> {
    if (use_truth) {
      std::optional<std::array<double, 3>> pose;
      for (int wait = 0; wait < 50 && !(pose = c.truth_at(stamp)); ++wait) std::this_thread::sleep_for(std::chrono::milliseconds(10));
      if (!pose) return std::nullopt;
      msgs::Transform t;
      t.translation = {(*pose)[0], (*pose)[1], height};
      t.rotation = math::from_yaw((*pose)[2]);
      return t;
    }
    try {
      return c.buffer.lookup_transform("odom", "base_link", stamp, 0.5).transform;
    } catch (const std::exception&) {
      return std::nullopt;
    }
  };
  const msgs::Transform identity;
  bool ok = true;
  std::printf("[merge_check] mode %s · base_link 높이 %.2f m\n", mode.c_str(), height);

  if (mode == "stamps") {  // 확인용: --rate 로 돌며 카메라마다 구름 · 합친 구름이 온 차례와 시각
    {
      std::lock_guard<std::mutex> lock(c.mutex);
      c.arrivals.clear();
    }
    const auto begin = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - begin < std::chrono::duration<double>(seconds)) c.turn(rate), std::this_thread::sleep_for(std::chrono::milliseconds(50));
    for (int i = 0; i < 20; ++i) c.turn(0.0), std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::lock_guard<std::mutex> lock(c.mutex);
    for (const auto& [who, stamp] : c.arrivals) std::printf("  %.3f %s\n", stamp, who.c_str());
    return 0;
  }
  if (mode == "overlap") {  // --rate 를 주면 그 빠르기로 돌면서 (두 카메라가 같은 순간에 찍으면 돌아도 맞아야 한다)
    std::atomic<bool> done{false};
    std::thread drive([&] {
      while (!done) c.turn(rate), std::this_thread::sleep_for(std::chrono::milliseconds(50));
      for (int i = 0; i < 20; ++i) c.turn(0.0), std::this_thread::sleep_for(std::chrono::milliseconds(50));
    });
    std::this_thread::sleep_for(std::chrono::seconds(2));
    c.drop();
    std::vector<double> ts, rs, ds;
    std::optional<Frame> last;
    for (int n = 0; n < 20; ++n) {
      auto f = c.next();
      if (!f || f->parts.size() < 2) continue;
      const XY a = band(f->parts[0].points, zmin, zmax, identity), b = band(f->parts[1].points, zmin, zmax, identity);
      const Fit fit = icp(b, make_target(a));
      if (fit.inliers < 50) continue;
      ts.push_back(std::hypot(fit.x, fit.y) * 100), rs.push_back(std::abs(fit.th) * kDeg);
      const auto da = direction(a), db = direction(b);
      if (da && db) ds.push_back(std::abs(fold90(*da - *db)) * kDeg);
      if (n == 0) std::printf("  장 하나: 겹친 짝 %zu · 남는 이동 %.2f cm · 회전 %.3f° · rms %.2f cm\n", fit.inliers, std::hypot(fit.x, fit.y) * 100, fit.th * kDeg, fit.rms * 100);
      last = std::move(f);
    }
    done = true;
    drive.join();
    if (ts.empty()) {
      std::printf("[FAIL] 겹친 곳을 못 맞췄다\n");
      return 1;
    }
    std::printf("  %.2f rad/s · ICP B → A (%zu 장): 이동 중앙 %.2f cm (최대 %.2f) · 회전 중앙 %.3f° (최대 %.3f) · 벽 방향 차 중앙 %.3f°\n", rate, ts.size(), percentile(ts, 0.5),
                percentile(ts, 1.0), percentile(rs, 0.5), percentile(rs, 1.0), percentile(ds, 0.5));
    ok = percentile(ts, 0.5) < max_cm && percentile(rs, 0.5) < max_deg;
    if (!png.empty() && last) save_png(png + "_frame.png", {band(last->parts[0].points, zmin, zmax, identity), band(last->parts[1].points, zmin, zmax, identity)}, 0, 0, 6);
  } else if (mode == "flip") {
    const auto collect = [&](std::size_t part) {
      XY all;
      c.drop();
      for (int n = 0; n < 15; ++n) {
        auto f = c.next();
        if (!f || f->parts.size() <= part) continue;
        const auto odom = odom_from(f->stamp);
        if (!odom) continue;
        const XY xy = band(f->parts[part].points, zmin, zmax, *odom);
        all.insert(all.end(), xy.begin(), xy.end());
      }
      return band([&] {  // 1 cm 칸으로 다시 솎는다
        std::vector<std::array<float, 3>> p;
        for (const auto& [x, y] : all) p.push_back({static_cast<float>(x), static_cast<float>(y), 1.0F});
        return p;
      }(), 0.0, 2.0, identity);
    };
    const auto yaw_now = [&] {
      if (use_truth) {
        std::lock_guard<std::mutex> lock(c.mutex);
        return c.truth.empty() ? 0.0 : c.truth.back()[3];
      }
      try {
        return math::yaw_of(c.buffer.lookup_transform("odom", "base_link").transform.rotation);
      } catch (const std::exception&) {
        return 0.0;
      }
    };
    std::this_thread::sleep_for(std::chrono::seconds(2));
    const double yaw0 = yaw_now();
    const XY front = collect(0);
    double turned = 0.0, previous = yaw0;
    const bool same = args.flag("--same");  // 확인용: 앞 카메라로 한 바퀴 돌아 다시 (재는 방법 · odom 자체의 오차)
    while (turned < (same ? 2 * kPi : kPi) - 0.15) {  // 제자리에서 반 바퀴 (속도 줄이며 멈춘다 — 정확히 180° 일 필요는 없다: odom 으로 놓는다)
      c.turn(0.6);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      const double y = yaw_now();
      turned += std::abs(std::remainder(y - previous, 2 * kPi)), previous = y;
    }
    for (int i = 0; i < 40; ++i) c.turn(0.0), std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const XY rear = collect(same ? 0 : 1);
    const Fit fit = icp(rear, make_target(front));
    std::printf("  앞 카메라 (서서) %zu 점 · 뒤 카메라 (%.1f° 돈 뒤) %zu 점 → ICP 뒤 → 앞: 짝 %zu · 남는 이동 %.2f cm (x %.2f · y %.2f) · 회전 %.3f° · rms %.2f cm\n",
                front.size(), std::remainder(yaw_now() - yaw0, 2 * kPi) * kDeg, rear.size(), fit.inliers, std::hypot(fit.x, fit.y) * 100, fit.x * 100, fit.y * 100,
                fit.th * kDeg, fit.rms * 100);
    ok = fit.inliers >= 100 && std::hypot(fit.x, fit.y) * 100 < max_cm && std::abs(fit.th) * kDeg < max_deg;
    if (!png.empty()) save_png(png + "_odom.png", {front, rear}, 0, 0, 8);
  } else {  // spin: odom 이 진실 (--no-noise 터틀봇 — 바퀴 odom) 일 때만
    const auto yaw_now = [&] {
      if (use_truth) {
        std::lock_guard<std::mutex> lock(c.mutex);
        return c.truth.empty() ? 0.0 : c.truth.back()[3];
      }
      try {
        return math::yaw_of(c.buffer.lookup_transform("odom", "base_link").transform.rotation);
      } catch (const std::exception&) {
        return 0.0;
      }
    };
    const auto rotate_by = [&](double angle, double speed) {
      double turned = 0.0, previous = yaw_now();
      while (turned < angle) {
        c.turn(speed);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const double y = yaw_now();
        turned += std::abs(std::remainder(y - previous, 2 * kPi)), previous = y;
      }
      for (int i = 0; i < 30; ++i) c.turn(0.0), std::this_thread::sleep_for(std::chrono::milliseconds(50));
    };
    const auto where = [&](const char* when) {  // 확인용: 진실 자세 · 장 하나의 카메라마다 점 수
      std::array<double, 4> t{};
      {
        std::lock_guard<std::mutex> lock(c.mutex);
        if (!c.truth.empty()) t = c.truth.back();
      }
      c.drop();
      auto f = c.next(2.0);
      std::printf("  [%s] 진실 t %.2f · (%.2f, %.2f) · yaw %.1f° · 장의 카메라 %zu:", when, t[0], t[1], t[2], t[3] * kDeg, f ? f->parts.size() : 0);
      if (f)
        for (const auto& part : f->parts) std::printf(" %zu 점 (vp %.2f %.2f %.2f)", part.points.size(), part.viewpoint[0], part.viewpoint[1], part.viewpoint[2]);
      std::printf("\n");
    };
    where("처음");
    // 1) 기준 지도: 45° 마다 멈춰 서서 (움직임 보정이 필요 없다) 두 카메라 구름을 odom 에 쌓는다
    XY reference;
    std::vector<XY> still(2);
    for (int stop = 0; stop < 8; ++stop) {
      c.drop();
      for (int n = 0; n < 5; ++n) {
        auto f = c.next();
        if (!f || f->parts.size() < 2) continue;
        const auto odom = odom_from(f->stamp);
        if (!odom) continue;
        for (std::size_t k = 0; k < 2; ++k) {
          const XY w = band(f->parts[k].points, zmin, zmax, *odom);
          reference.insert(reference.end(), w.begin(), w.end());
          still[k].insert(still[k].end(), w.begin(), w.end());
        }
      }
      rotate_by(kPi / 4 - 0.05, 0.6);
    }
    // 서서: 뒤 카메라가 한 바퀴 동안 본 지도 → 앞 카메라가 본 지도 (두 지도 모두 360° — 벽이 여러 방향이라 미끄러지지 않는다)
    const Fit standing = icp(voxel(still[1]), make_target(voxel(still[0])));
    std::printf("  서서 (45° 마다 8 번): 뒤 카메라 지도 → 앞 카메라 지도 ICP: 남는 이동 %.2f cm (x %+.2f · y %+.2f) · 회전 %+.3f° (짝 %zu · rms %.2f cm)\n",
                std::hypot(standing.x, standing.y) * 100, standing.x * 100, standing.y * 100, standing.th * kDeg, standing.inliers, standing.rms * 100);
    // 2) 빠르게 돌며 장마다 카메라 구름 (기준 시각의 odom 자리에 놓는다) 을 기준 지도에 ICP — 남는 회전 · 이동 = 합친 구름의 어긋남
    std::vector<double> rot[2], trans[2];
    std::vector<XY> world(2);
    std::optional<Frame> sample;
    std::vector<std::pair<msgs::Transform, std::array<XY, 2>>> spun;  // 장마다 (odom 자리, 카메라마다 odom 의 점) — ICP 는 다 받은 뒤에 (장을 놓치지 않게)
    std::atomic<bool> spinning{true};
    std::thread drive([&] {
      const auto begin = std::chrono::steady_clock::now();
      while (std::chrono::steady_clock::now() - begin < std::chrono::duration<double>(seconds)) c.turn(rate), std::this_thread::sleep_for(std::chrono::milliseconds(50));
      spinning = false;
      for (int i = 0; i < 20; ++i) c.turn(0.0), std::this_thread::sleep_for(std::chrono::milliseconds(50));
    });
    std::this_thread::sleep_for(std::chrono::seconds(2));  // 빠르기에 오를 때까지
    c.drop();
    std::size_t got = 0, single = 0, unplaced = 0;  // 돌며 받은 장 · 카메라 하나뿐인 장 · 자세를 못 구한 장
    while (spinning) {
      auto f = c.next(1.0);
      if (!f) continue;
      ++got;
      if (f->parts.size() < 2) {
        ++single;
        continue;
      }
      const auto odom = odom_from(f->stamp);
      if (!odom) {
        ++unplaced;
        continue;
      }
      spun.push_back({*odom, {band(f->parts[0].points, zmin, zmax, *odom), band(f->parts[1].points, zmin, zmax, *odom)}});
      if (!sample) sample = std::move(f);
    }
    drive.join();
    where("돈 뒤");
    const Target target = make_target(reference);
    std::vector<double> skew;  // 같은 장의 두 카메라 회전 차 (A − B): 시뮬레이터 시각 · odom 의 공통 어긋남은 빠지고 합치기의 어긋남만 남는다
    for (const auto& [where, parts] : spun) {
      const auto* odom = &where;
      std::optional<double> turned[2];
      for (std::size_t k = 0; k < 2; ++k) {
        const XY& w = parts[k];
        const Fit fit = icp(w, target);
        if (fit.inliers < 100 || std::hypot(fit.x, fit.y) > 0.3 || std::abs(fit.th) > 0.1) continue;  // 못 맞춘 장 (벽이 한 방향뿐 · 미끄러짐)
        turned[k] = fit.th * kDeg;
        rot[k].push_back(fit.th * kDeg);
        // 이동은 몸 자리 (odom 원점 근처) 에서: 회전 중심이 원점이라 회전이 섞인 만큼은 뺀다
        const auto& t = odom->translation;
        const double cx = std::cos(fit.th), sx = std::sin(fit.th);
        trans[k].push_back(std::hypot(cx * t.x - sx * t.y + fit.x - t.x, sx * t.x + cx * t.y + fit.y - t.y) * 100);
        world[k].insert(world[k].end(), w.begin(), w.end());
      }
      if (turned[0] && turned[1]) skew.push_back(*turned[0] - *turned[1]);
    }
    const auto mean = [](const std::vector<double>& v) {
      double s = 0;
      for (const double x : v) s += x;
      return v.empty() ? NAN : s / static_cast<double>(v.size());
    };
    const auto absolute = [](std::vector<double> v) {
      for (auto& x : v) x = std::abs(x);
      return v;
    };
    std::printf("  기준 지도 (45° 마다 서서, 두 카메라) %zu 점 · 돌며 받은 장 %zu (카메라 하나뿐 %zu · 자세 없음 %zu)\n", reference.size(), got, single, unplaced);
    for (std::size_t k = 0; k < 2; ++k)
      std::printf("  %.2f rad/s 로 돌며 카메라 %zu: %zu 장 → 기준 지도에 남는 회전 평균 %+.3f° · |회전| 중앙 %.3f° · 95%% %.3f° · 이동 중앙 %.2f cm · 95%% %.2f cm\n", rate, k,
                  rot[k].size(), mean(rot[k]), percentile(absolute(rot[k]), 0.5), percentile(absolute(rot[k]), 0.95), percentile(trans[k], 0.5), percentile(trans[k], 0.95));
    std::printf("  두 카메라 회전 차 A − B (장마다, %zu 장): 평균 %+.3f° · |차| 중앙 %.3f° · 95%% %.3f°  (%.1f 장/s)\n", skew.size(), mean(skew), percentile(absolute(skew), 0.5),
                percentile(absolute(skew), 0.95), static_cast<double>(spun.size()) / std::max(1.0, seconds - 2.0));
    // 돌며 쌓은 카메라마다의 지도 (모든 장) 를 기준 지도에 ICP: 장마다의 잡음이 빠지고 늘 있는 어긋남만 남는다
    Fit whole[2];
    for (std::size_t k = 0; k < 2; ++k) {
      XY all;
      for (const auto& [where, parts] : spun) all.insert(all.end(), parts[k].begin(), parts[k].end());
      std::vector<std::array<float, 3>> p;
      for (const auto& [x, y] : all) p.push_back({static_cast<float>(x), static_cast<float>(y), 1.0F});
      whole[k] = icp(band(p, 0.0, 2.0, identity), target);
      std::printf("  돌며 쌓은 카메라 %zu 지도 → 기준 지도: 회전 %+.3f° · 이동 %.2f cm (짝 %zu · rms %.2f cm)\n", k, whole[k].th * kDeg, std::hypot(whole[k].x, whole[k].y) * 100,
                  whole[k].inliers, whole[k].rms * 100);
    }
    const double systematic = (whole[0].th - whole[1].th) * kDeg;
    std::printf("  ⇒ 두 카메라의 늘 있는 회전 차 A − B: %+.3f° (기준 %.2f°)\n", systematic, max_deg);
    // 판정은 장마다 차의 평균 (쌓은 지도는 돌며 생긴 번짐 — 시뮬레이터 시각 · odom 의 공통 어긋남 — 이 ICP 를 흔들어 ±0.3° 쯤 오간다: 참고로만)
    (void)systematic;
    ok = skew.size() >= 10 && std::abs(mean(skew)) < max_deg && std::hypot(standing.x, standing.y) * 100 < max_cm && std::abs(standing.th) * kDeg < max_deg;
    if (!png.empty()) {
      if (sample) save_png(png + "_frame.png", {band(sample->parts[0].points, zmin, zmax, identity), band(sample->parts[1].points, zmin, zmax, identity)}, 0, 0, 8);
      save_png(png + "_still_odom.png", still, 0, 0, 8);
      save_png(png + "_spin_odom.png", world, 0, 0, 8);
    }
  }
  std::printf("%s (기준 %.1f cm · %.2f°)\n", ok ? "[OK]" : "[FAIL]", max_cm, max_deg);
  return ok ? 0 : 1;
}
