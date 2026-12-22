#include "nodes/rts/gather.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <numeric>
#include <queue>

#include "srf_engine/math.hpp"

namespace multi_control::gather {

namespace {
constexpr double kBlocked = 0.12;  // 이어짐을 볼 때 벽 · 모르는 칸에서 이만큼 (m) 안은 막힌 칸 — planner 의 몸 반경 0.11 (engine.cpp robot_radius)
constexpr std::size_t kExact = 8;  // 로봇이 이만큼 이하면 나누는 법을 모두 따져 본다 (8! = 40320)
constexpr double kSeek = 1.0;      // 찍은 점이 벽 · 막힌 칸이면 이만큼 (m) 안에서 가장 가까운 다닐 수 있는 칸부터 잰다
// 다른 칸에 선 로봇이 길을 막는 거리 (m): 몸 반폭 0.133 + 계획용 피하기 여유 0.08 (avoid_node.cpp) + 지나는 로봇 kBlocked (Claude 제안값).
//   칸 사이 kSpacing 0.6 이면 두 칸 사이로는 못 지난다 (실제로도 몸 틈 0.33 m 에 계획기가 길을 안 낸다)
constexpr double kParked = 0.133 + 0.08 + kBlocked;
// 로봇은 칸 가운데가 아니라 오는 길 위 칸에서 이만큼 (m) 안 어디서든 선다 — 엔진 goal checker xy_goal_tolerance 0.2 (engine.cpp)
constexpr double kStop = 0.2;
// 선 자리가 이만큼 (m) 안에 벽이 있으면 좁은 곳 — 옆으로 돌아 지날 틈 (kBlocked 두 개) 이 없을 수 있다 (Claude 제안값).
//   넓은 곳에 선 로봇은 계획기가 돌아가니 막힘으로 안 센다 (그것까지 세니 가까운 칸을 두고 먼 칸을 골랐다)
constexpr double kNarrow = kParked + 2.0 * kBlocked;
// 로봇이 kExact - kSpare 이하면 칸을 로봇 수보다 이만큼 더 모아 막힘 없는 짝을 찾는다 (시험: 두 칸이 모두 좁은 틈 앞이라
//   먼저 닿은 로봇이 틈 가운데 서서 뒤 로봇이 못 지났다 — 칸 하나 더 멀리 두면 안 막힌다)
constexpr std::size_t kSpare = 2;
constexpr double kLean = 0.1;      // 같은 고리 안에서는 로봇들이 오는 쪽 칸을 먼저 (로봇들 가운데까지 거리 × 이 값을 더한다 — 고리 사이 (kSpacing 의 0.73 배) 보다 작게)

// 지도 칸 (map 이 없으면 모든 검사가 통과)
class Grid {
 public:
  explicit Grid(const srf_engine::msgs::OccupancyGrid* map) : map_(map) {
    if (!map_ || map_->info.width == 0 || map_->info.height == 0 || map_->data.size() < std::size_t(map_->info.width) * map_->info.height) {
      map_ = nullptr;
      return;
    }
    w_ = static_cast<int>(map_->info.width), h_ = static_cast<int>(map_->info.height), res_ = map_->info.resolution;
    ox_ = map_->info.origin.position.x, oy_ = map_->info.origin.position.y;
    const double yaw = srf_engine::math::yaw_of(map_->info.origin.orientation);
    c_ = std::cos(yaw), s_ = std::sin(yaw);
    // 막힌 칸 = 벽 · 모르는 칸에서 kBlocked 안
    blocked_.assign(std::size_t(w_) * h_, 0);
    const int r = static_cast<int>(std::ceil(kBlocked / res_));
    for (int j = 0; j < h_; ++j) {
      for (int i = 0; i < w_; ++i) {
        if (open(i, j)) continue;
        for (int dj = -r; dj <= r; ++dj) {
          for (int di = -r; di <= r; ++di) {
            if (di * di + dj * dj > r * r || !inside(i + di, j + dj)) continue;
            blocked_[std::size_t(j + dj) * w_ + (i + di)] = 1;
          }
        }
      }
    }
  }
  [[nodiscard]] bool have() const { return map_ != nullptr; }
  // 반경 radius 안이 모두 빈 칸 (지도 밖 = 아님)
  [[nodiscard]] bool clear(double x, double y, double radius) const {
    if (!map_) return true;
    const int r = static_cast<int>(std::ceil(radius / res_));
    int i0 = 0, j0 = 0;
    if (!cell(x, y, i0, j0)) return false;
    for (int dj = -r; dj <= r; ++dj) {
      for (int di = -r; di <= r; ++di) {
        if (di * di + dj * dj > r * r) continue;
        if (!inside(i0 + di, j0 + dj) || !open(i0 + di, j0 + dj)) return false;
      }
    }
    return true;
  }
  // (x, y) 에서 막힌 칸을 안 지나 가는 길 거리 장 (m, 8 방향 다익스트라). (x, y) 가 막혔으면 kSeek 안 가장 가까운 다닐 칸부터. 지도가 없으면 빈 장
  [[nodiscard]] std::vector<float> measure(double x, double y) const {
    std::vector<float> dist;
    if (!map_) return dist;
    dist.assign(std::size_t(w_) * h_, std::numeric_limits<float>::infinity());
    int i0 = 0, j0 = 0;
    (void)cell(x, y, i0, j0);
    int si = -1, sj = -1;
    double low = std::numeric_limits<double>::infinity();
    const int r = static_cast<int>(std::ceil(kSeek / res_));
    for (int dj = -r; dj <= r; ++dj) {
      for (int di = -r; di <= r; ++di) {
        const int i = i0 + di, j = j0 + dj;
        if (!inside(i, j) || blocked_[std::size_t(j) * w_ + i] || di * di + dj * dj >= low) continue;
        low = di * di + dj * dj, si = i, sj = j;
      }
    }
    if (si < 0) return dist;
    using Item = std::pair<float, std::size_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<>> todo;
    const std::size_t seed = std::size_t(sj) * w_ + si;
    dist[seed] = static_cast<float>(std::sqrt(low) * res_);
    todo.emplace(dist[seed], seed);
    constexpr int kDi[] = {1, -1, 0, 0, 1, 1, -1, -1}, kDj[] = {0, 0, 1, -1, 1, -1, 1, -1};
    const float step[] = {float(res_), float(res_ * std::sqrt(2.0))};
    while (!todo.empty()) {
      const auto [d, k] = todo.top();
      todo.pop();
      if (d > dist[k]) continue;
      const int ci = static_cast<int>(k % w_), cj = static_cast<int>(k / w_);
      for (int n = 0; n < 8; ++n) {
        const int ni = ci + kDi[n], nj = cj + kDj[n];
        if (!inside(ni, nj)) continue;
        const std::size_t nk = std::size_t(nj) * w_ + ni;
        if (blocked_[nk]) continue;
        const float nd = d + step[n >= 4];
        if (nd < dist[nk]) dist[nk] = nd, todo.emplace(nd, nk);
      }
    }
    return dist;
  }
  // 장을 따라 (x, y) 에서 장의 씨앗 (잰 곳) 까지 내려가는 길 (세계 좌표, 칸 가운데). 못 가면 · 지도가 없으면 빈 길
  [[nodiscard]] std::vector<std::pair<double, double>> trace(const std::vector<float>& field, double x, double y) const {
    std::vector<std::pair<double, double>> path;
    int i = 0, j = 0;
    if (!map_ || field.empty() || !cell(x, y, i, j) || !std::isfinite(field[std::size_t(j) * w_ + i])) return path;
    for (std::size_t guard = 0; guard < field.size(); ++guard) {
      const double u = (i + 0.5) * res_, v = (j + 0.5) * res_;
      path.emplace_back(ox_ + c_ * u - s_ * v, oy_ + s_ * u + c_ * v);
      float low = field[std::size_t(j) * w_ + i];
      int bi = i, bj = j;
      for (int dj = -1; dj <= 1; ++dj) {
        for (int di = -1; di <= 1; ++di) {
          if (!inside(i + di, j + dj)) continue;
          const float d = field[std::size_t(j + dj) * w_ + (i + di)];
          if (d < low) low = d, bi = i + di, bj = j + dj;
        }
      }
      if (bi == i && bj == j) break;  // 씨앗
      i = bi, j = bj;
    }
    return path;
  }
  // 장 (measure 가 (fx, fy) 에서 잰 것) 에서 (x, y) 까지 길 거리 (못 가면 무한). 지도가 없으면 곧은 거리
  [[nodiscard]] double road(const std::vector<float>& field, double x, double y, double fx, double fy) const {
    if (!map_) return std::hypot(x - fx, y - fy);
    int i = 0, j = 0;
    return cell(x, y, i, j) ? double(field[std::size_t(j) * w_ + i]) : std::numeric_limits<double>::infinity();
  }

 private:
  [[nodiscard]] bool inside(int i, int j) const { return i >= 0 && j >= 0 && i < w_ && j < h_; }
  [[nodiscard]] bool open(int i, int j) const {
    const int v = map_->data[std::size_t(j) * w_ + i];
    return v >= 0 && v < 50;  // map_server 의 occupied_thresh 0.65 보다 낮게 — 모르는 칸 (-1) 도 막힘
  }
  bool cell(double x, double y, int& i, int& j) const {
    const double dx = x - ox_, dy = y - oy_;
    i = static_cast<int>(std::floor((c_ * dx + s_ * dy) / res_));
    j = static_cast<int>(std::floor((-s_ * dx + c_ * dy) / res_));
    return inside(i, j);
  }

  const srf_engine::msgs::OccupancyGrid* map_;
  int w_ = 0, h_ = 0;
  double res_ = 0.05, ox_ = 0.0, oy_ = 0.0, c_ = 1.0, s_ = 0.0;
  std::vector<std::uint8_t> blocked_;
};

double square(double v) { return v * v; }
}  // namespace

std::map<std::string, Slot> plan(const std::vector<Mover>& movers, double x, double y, std::optional<double> yaw,
                                 const srf_engine::msgs::OccupancyGrid* map, const std::vector<std::pair<double, double>>& others) {
  std::map<std::string, Slot> out;
  if (movers.empty()) return out;
  // 육각 격자 칸: 찍은 점 둘레 kRings 겹 — 방향을 주면 격자도 그만큼 돌린다 (줄이 그 방향과 직각)
  const double turn = yaw.value_or(0.0), c = std::cos(turn), s = std::sin(turn);
  double cx = 0.0, cy = 0.0;  // 로봇들 가운데
  for (const auto& m : movers) cx += m.x / double(movers.size()), cy += m.y / double(movers.size());
  Grid grid(map);
  const auto from_click = grid.measure(x, y);
  struct Candidate {
    double x, y, score;
  };
  std::vector<Candidate> candidates;
  for (int q = -kRings; q <= kRings; ++q) {
    for (int r = -kRings; r <= kRings; ++r) {
      if (std::max({std::abs(q), std::abs(r), std::abs(q + r)}) > kRings) continue;
      const double u = kSpacing * (q + r / 2.0), v = kSpacing * (r * std::sqrt(3.0) / 2.0);
      const double kx = x + c * u - s * v, ky = y + s * u + c * v;
      if (!grid.clear(kx, ky, kClear)) continue;
      // 찍은 점에서 길 거리 (벽 너머 칸은 길로 멀다 · 못 가는 칸은 뺀다)
      const double road = grid.road(from_click, kx, ky, x, y);
      if (!std::isfinite(road)) continue;
      const bool crowded = std::any_of(others.begin(), others.end(), [&](const auto& o) { return std::hypot(o.first - kx, o.second - ky) < kSpacing; });
      if (crowded) continue;
      candidates.push_back({kx, ky, road + kLean * std::hypot(kx - cx, ky - cy)});
    }
  }
  std::stable_sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.score < b.score; });  // 같으면 만든 차례 (늘 같은 답)
  const std::size_t n = movers.size();
  const std::size_t want = n + kSpare <= kExact ? n + kSpare : n;  // shortcut: 많으면 여유 칸 없이 (모두 따지기가 kExact! 를 넘는다)
  std::vector<Slot> slots;
  for (const auto& k : candidates) {
    if (slots.size() >= want) break;
    slots.push_back({k.x, k.y, 0.0});
  }
  if (slots.empty()) return out;
  // 나누기: 먼저 막힘이 적게, 다음 로봇 → 칸 길 거리 제곱의 합이 가장 작게 (곧은 거리로 나누니 멀리 돌아오는 로봇이 가운데 칸을 받아 먼저 닿은 로봇들 사이를 지나다 막혔다).
  //   막힘 = 로봇 i 의 길이, 로봇 r 이 칸 k 로 와서 설 자리 (오는 길 위 칸에서 kStop 안) 중 좁은 곳 곁 (kParked) 을 지나는데
  //   r 이 길로 더 가까워 먼저 닿는다 (같은 빠르기로 본다). 시험에서 먼저 닿은 로봇이 0.75 m 틈 가운데 (칸 0.2 m 앞) 에 서서 뒤 로봇이 못 지났다.
  //   못 가는 칸은 아주 멀게 (그래도 나눈다 — 로봇 자리가 지도 밖 · 벽에 붙어 장이 비었을 수 있다)
  const std::size_t m = slots.size();
  std::vector<std::vector<double>> cost(n, std::vector<double>(m));
  std::vector<std::vector<std::vector<std::pair<double, double>>>> path(n, std::vector<std::vector<std::pair<double, double>>>(m));  // [i][j] 칸에서 로봇까지 길
  std::vector<std::vector<std::vector<std::pair<double, double>>>> stand(n, std::vector<std::vector<std::pair<double, double>>>(m));  // [r][k] 설 자리 중 좁은 곳
  for (std::size_t i = 0; i < n; ++i) {
    const auto field = grid.measure(movers[i].x, movers[i].y);
    for (std::size_t j = 0; j < m; ++j) {
      const double road = grid.road(field, slots[j].x, slots[j].y, movers[i].x, movers[i].y);
      cost[i][j] = std::isfinite(road) ? square(road) : 1e6 + square(movers[i].x - slots[j].x) + square(movers[i].y - slots[j].y);
      if (n > kExact) continue;  // shortcut: 탐욕으로 나눌 때는 막힘을 안 본다
      path[i][j] = grid.trace(field, slots[j].x, slots[j].y);
      for (const auto& p : path[i][j]) {
        if (std::hypot(p.first - slots[j].x, p.second - slots[j].y) > kStop) break;  // 길은 칸에서 로봇 쪽으로 간다
        if (!grid.clear(p.first, p.second, kNarrow)) stand[i][j].push_back(p);
      }
    }
  }
  // blocks[((i * m + j) * n + r) * m + k] = i 가 j 로 가는 길이 r 이 k 에 선 좁은 자리 곁을 지난다
  std::vector<char> blocks_at(n <= kExact ? n * m * n * m : 0, 0);
  for (std::size_t i = 0; i < n && n <= kExact; ++i)
    for (std::size_t j = 0; j < m; ++j)
      for (std::size_t r = 0; r < n; ++r)
        for (std::size_t k = 0; k < m; ++k) {
          if (r == i || k == j || stand[r][k].empty()) continue;
          blocks_at[((i * m + j) * n + r) * m + k] = std::any_of(path[i][j].begin(), path[i][j].end(), [&](const auto& p) {
            return std::any_of(stand[r][k].begin(), stand[r][k].end(), [&](const auto& q) { return std::hypot(p.first - q.first, p.second - q.second) < kParked; });
          });
        }
  std::vector<int> best(n, -1);
  if (m >= n && n <= kExact) {
    std::vector<int> order(m);
    std::iota(order.begin(), order.end(), 0);  // 앞 n 자리 = 로봇 i 가 받는 칸 (뒤는 안 쓰는 여유 칸). m ≤ kExact 라 m! 번
    // 순서: 막힘 수 → 여유 칸을 쓴 수 (여유 칸은 막힘을 줄일 때만 — 아니면 찍은 점에서 먼 칸을 로봇 가까이라고 고른다) → 길 거리 제곱의 합
    std::size_t fewest = std::numeric_limits<std::size_t>::max(), fewest_spare = fewest;
    double low = std::numeric_limits<double>::infinity();
    do {
      double sum = 0.0;
      std::size_t blocks = 0, spare = 0;
      for (std::size_t i = 0; i < n; ++i) {
        const auto j = static_cast<std::size_t>(order[i]);
        sum += cost[i][j];
        spare += j >= n ? 1 : 0;
        for (std::size_t r = 0; r < n; ++r) {
          const auto k = static_cast<std::size_t>(order[r]);
          if (r != i && blocks_at[((i * m + j) * n + r) * m + k] && cost[r][k] < cost[i][j]) ++blocks;
        }
      }
      const bool better = blocks != fewest ? blocks < fewest : spare != fewest_spare ? spare < fewest_spare : sum < low - 1e-9;
      if (better) fewest = blocks, fewest_spare = spare, low = sum, best.assign(order.begin(), order.begin() + static_cast<long>(n));
    } while (std::next_permutation(order.begin(), order.end()));
  } else {  // 많으면 (또는 칸이 모자라면) 가장 가까운 짝부터
    std::vector<bool> used(m, false);
    for (std::size_t round = 0; round < std::min(n, m); ++round) {
      double low = std::numeric_limits<double>::infinity();
      std::size_t bi = 0, bj = 0;
      for (std::size_t i = 0; i < n; ++i) {
        if (best[i] >= 0) continue;
        for (std::size_t j = 0; j < m; ++j) {
          if (used[j]) continue;
          const double d = cost[i][j];
          if (d < low) low = d, bi = i, bj = j;
        }
      }
      best[bi] = static_cast<int>(bj), used[bj] = true;
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (best[i] < 0) continue;
    Slot slot = slots[static_cast<std::size_t>(best[i])];
    const double dx = slot.x - movers[i].x, dy = slot.y - movers[i].y;
    slot.yaw = yaw ? *yaw : (std::hypot(dx, dy) < 0.05 ? movers[i].yaw : std::atan2(dy, dx));  // 방향을 안 정했으면 오는 방향 (이미 그 칸이면 지금 방향)
    out[movers[i].tag] = slot;
  }
  return out;
}

}  // namespace multi_control::gather
