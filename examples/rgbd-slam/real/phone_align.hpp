#pragma once
// 카메라 (ICP odom) 의 회전과 폰의 회전만으로 폰이 묶인 각도와 시각 차이를 구한다 — 순수 계산 (도구는 tools/phone_align.cpp).
//   같은 짧은 구간 (0.2 초) 의 회전 벡터를 짝지어 c = R p 가 되는 R 을 최소제곱으로 한 번에 푼다 (Kabsch 와 같은 문제 — Davenport 의 4×4 고유벡터 꼴이라 반사가 안 나온다).
//   자이로의 일정한 바이어스는 양쪽의 평균을 빼서 없앤다. 시각 차이: 비켜 가며 R 을 풀어 남는 것이 가장 작은 곳.
//   믿을 만한가: 한 축으로만 돌면 그 축 둘레의 각도를 모른다 → 각도의 σ (가장 모르는 축) 로 안다. 헐거우면 시간을 토막내어 따로 맞춘 답이 서로 다르다.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"

namespace rgbd_slam {

using Vec3 = std::array<double, 3>;
using Quat = srf_engine::msgs::Quaternion;

struct CameraTurn {
  double time;  // s
  Quat rotation;  // odom 에서 본 base_link
};
struct PhoneTurn {
  double time;
  Vec3 rate;  // rad/s, 폰 좌표
};

struct PhoneAlignment {
  Quat base_from_phone;       // base_link → imu_link 의 회전
  double phone_late = 0.0;    // s: 폰의 시각이 카메라보다 이만큼 늦다 (빼면 맞는다)
  double sigma_deg = 180.0;   // 가장 모르는 축 둘레의 각도 σ
  Vec3 weakest{};             // 그 축 (base_link)
  double spread_deg = 180.0;  // 토막마다 따로 맞춘 답이 전체의 답에서 가장 멀리 벗어난 각
  double residual = 1.0;      // 안 맞는 회전 / 전체 회전 (RMS)
  double turned_deg = 0.0;    // 쓴 회전의 합
  Vec3 turned_axes_deg{};     // 축마다 돌린 양 (base_link: 옆으로 · 위아래 · 좌우), 초당 5° 보다 느린 것은 안 센다 (ICP 의 떨림)
  std::size_t used = 0;       // 짝지은 구간
  std::string doubt;          // 못 믿는 까닭과 할 일, "" = 믿는다
};

namespace align {

inline constexpr double kDeg = 180.0 / 3.14159265358979323846;
inline constexpr double kWindow = 0.2;  // s: 실물 ICP 의 떨림 (구간에 0.3° 쯤) 이 묻히게 길고, 한 번 흔들기 (2 초) 보다는 훨씬 짧게

inline Vec3 log(Quat q) {
  if (q.w < 0.0) q = {-q.x, -q.y, -q.z, -q.w};
  const double sine = std::hypot(q.x, q.y, q.z), scale = sine < 1e-12 ? 2.0 : 2.0 * std::atan2(sine, q.w) / sine;
  return {q.x * scale, q.y * scale, q.z * scale};
}
inline Quat exp(const Vec3& v) {
  const double angle = std::hypot(v[0], v[1], v[2]), scale = angle < 1e-12 ? 0.5 : std::sin(0.5 * angle) / angle;
  return {v[0] * scale, v[1] * scale, v[2] * scale, std::cos(0.5 * angle)};
}
inline double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
inline Vec3 rotate(const Quat& q, const Vec3& v) {
  const auto r = srf_engine::math::rotate(q, {v[0], v[1], v[2]});
  return {r.x, r.y, r.z};
}
inline double angle_between(const Quat& a, const Quat& b) {
  const auto v = log(srf_engine::math::multiply(srf_engine::math::conjugate(a), b));
  return std::hypot(v[0], v[1], v[2]);
}

// 대칭 행렬의 고유값 · 고유벡터 (열) — 야코비 회전
template <std::size_t N>
void eigen(std::array<std::array<double, N>, N> a, std::array<double, N>& values, std::array<std::array<double, N>, N>& vectors) {
  for (std::size_t i = 0; i < N; ++i)
    for (std::size_t j = 0; j < N; ++j) vectors[i][j] = i == j ? 1.0 : 0.0;
  for (int sweep = 0; sweep < 50; ++sweep) {
    for (std::size_t p = 0; p < N; ++p) {
      for (std::size_t q = p + 1; q < N; ++q) {
        if (std::abs(a[p][q]) < 1e-300) continue;
        const double theta = 0.5 * std::atan2(2.0 * a[p][q], a[q][q] - a[p][p]), c = std::cos(theta), s = std::sin(theta);
        for (std::size_t k = 0; k < N; ++k) {
          const double x = a[k][p], y = a[k][q];
          a[k][p] = c * x - s * y, a[k][q] = s * x + c * y;
        }
        for (std::size_t k = 0; k < N; ++k) {
          const double x = a[p][k], y = a[q][k];
          a[p][k] = c * x - s * y, a[q][k] = s * x + c * y;
          const double u = vectors[k][p], v = vectors[k][q];
          vectors[k][p] = c * u - s * v, vectors[k][q] = s * u + c * v;
        }
      }
    }
  }
  for (std::size_t i = 0; i < N; ++i) values[i] = a[i][i];
}

struct Pair {
  Vec3 camera, phone;  // 같은 구간의 회전 벡터 (rad)
  double weight = 1.0;
};

struct Fit {
  Quat rotation;
  Vec3 camera_mean{}, phone_mean{};
  double error = 0.0;  // 잔차 제곱의 (가중) 합
  double total = 0.0;  // 평균을 뺀 카메라 회전 제곱의 (가중) 합
};

// Σ w |c - R p|² 이 가장 작은 R
inline Fit fit(const std::vector<Pair>& pairs) {
  Fit f;
  double sum = 0.0;
  for (const auto& m : pairs) {
    sum += m.weight;
    for (std::size_t i = 0; i < 3; ++i) f.camera_mean[i] += m.weight * m.camera[i], f.phone_mean[i] += m.weight * m.phone[i];
  }
  for (std::size_t i = 0; i < 3; ++i) f.camera_mean[i] /= sum, f.phone_mean[i] /= sum;
  std::array<std::array<double, 3>, 3> b{};
  const auto centered = [](const Vec3& v, const Vec3& mean) { return Vec3{v[0] - mean[0], v[1] - mean[1], v[2] - mean[2]}; };
  for (const auto& m : pairs) {
    const auto c = centered(m.camera, f.camera_mean), p = centered(m.phone, f.phone_mean);
    for (std::size_t i = 0; i < 3; ++i)
      for (std::size_t j = 0; j < 3; ++j) b[i][j] += m.weight * c[i] * p[j];
  }
  const double trace = b[0][0] + b[1][1] + b[2][2];
  const Vec3 z{b[2][1] - b[1][2], b[0][2] - b[2][0], b[1][0] - b[0][1]};
  std::array<std::array<double, 4>, 4> k{};  // x y z w
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) k[i][j] = b[i][j] + b[j][i] - (i == j ? trace : 0.0);
    k[i][3] = k[3][i] = z[i];
  }
  k[3][3] = trace;
  std::array<double, 4> values{};
  std::array<std::array<double, 4>, 4> vectors{};
  eigen<4>(k, values, vectors);
  const auto best = static_cast<std::size_t>(std::max_element(values.begin(), values.end()) - values.begin());
  f.rotation = srf_engine::math::normalize({vectors[0][best], vectors[1][best], vectors[2][best], vectors[3][best]});
  for (const auto& m : pairs) {
    const auto c = centered(m.camera, f.camera_mean), r = rotate(f.rotation, centered(m.phone, f.phone_mean));
    const Vec3 e{c[0] - r[0], c[1] - r[1], c[2] - r[2]};
    f.error += m.weight * dot(e, e), f.total += m.weight * dot(c, c);
  }
  return f;
}

// 자이로를 쌓은 자세: 어느 두 시각 사이의 회전이든 바로 나온다
class Integrated {
 public:
  explicit Integrated(const std::vector<PhoneTurn>& turns) {
    Quat q;
    for (std::size_t i = 0; i < turns.size(); ++i) {
      if (i > 0) {
        const double dt = turns[i].time - times_.back();
        if (dt <= 0.0) continue;
        if (dt > 0.1) gaps_.push_back(turns[i].time);  // 끊겼다: 이 사이를 걸치는 구간은 안 쓴다
        Vec3 v{};
        for (std::size_t k = 0; k < 3; ++k) v[k] = 0.5 * dt * (turns[i - 1].rate[k] + turns[i].rate[k]);
        q = srf_engine::math::normalize(srf_engine::math::multiply(q, exp(v)));
      }
      times_.push_back(turns[i].time), rotations_.push_back(q);
    }
  }
  [[nodiscard]] bool between(double from, double to, Vec3& turn) const {
    if (times_.size() < 2 || from < times_.front() || to > times_.back()) return false;
    for (const double gap : gaps_)
      if (gap > from && gap <= to + 0.1) return false;
    turn = log(srf_engine::math::multiply(srf_engine::math::conjugate(at(from)), at(to)));
    return true;
  }

 private:
  [[nodiscard]] Quat at(double time) const {
    const auto after = std::max<std::size_t>(1, static_cast<std::size_t>(std::lower_bound(times_.begin(), times_.end(), time) - times_.begin()));
    const double part = (time - times_[after - 1]) / (times_[after] - times_[after - 1]);
    return srf_engine::math::slerp(rotations_[after - 1], rotations_[after], part);
  }
  std::vector<double> times_, gaps_;
  std::vector<Quat> rotations_;
};

struct Window {
  double from, to;
  Vec3 turn;
};

inline std::vector<Pair> pair_up(const std::vector<Window>& windows, const Integrated& phone, double late) {
  std::vector<Pair> pairs;
  for (const auto& w : windows) {
    Pair m{w.turn, {}, 1.0};
    if (phone.between(w.from + late, w.to + late, m.phone)) pairs.push_back(m);
  }
  return pairs;
}

}  // namespace align

inline PhoneAlignment align_phone(const std::vector<CameraTurn>& camera, const std::vector<PhoneTurn>& phone_turns) {
  using namespace align;
  constexpr int kParts = 6;
  constexpr double kSearch = 1.0;      // s: 시각 차이를 찾는 범위 (±)
  constexpr std::size_t kLeast = 25;   // 구간 (5 초)
  constexpr double kSigma = 1.0, kSpread = 1.5, kResidual = 0.12;  // 이보다 크면 못 믿는다 (°, °, 비율). 시뮬레이터에서 단단히 묶으면 0.2 · 0.8 · 0.05 안이다
  constexpr double kOneAxis = 0.1;  // 가장 덜 보인 축 / 가장 잘 보인 축: 이보다 작으면 거의 한 축으로만 돌렸다 (까닭을 말할 때만 쓴다)
  PhoneAlignment out;
  std::vector<Window> windows;
  for (std::size_t from = 0, to = 1; to < camera.size(); ++to) {
    const double dt = camera[to].time - camera[from].time;
    if (dt < kWindow - 1e-3) continue;
    if (dt < 2.0 * kWindow) windows.push_back({camera[from].time, camera[to].time, log(srf_engine::math::multiply(srf_engine::math::conjugate(camera[from].rotation), camera[to].rotation))});
    from = to;
  }
  for (const auto& w : windows)
    for (std::size_t i = 0; i < 3; ++i)
      if (const double turned = std::abs(w.turn[i]) * kDeg; turned > 5.0 * (w.to - w.from)) out.turned_axes_deg[i] += turned;
  const Integrated phone(phone_turns);
  if (pair_up(windows, phone, 0.0).size() < kLeast) {
    out.doubt = "카메라와 폰이 같이 나온 때가 5 초가 안 된다 - 둘 다 켜고 돌린다";
    return out;
  }
  // 시각 차이: 회전을 풀고 남는 것이 가장 작은 곳 (R 까지 맞춘 상호상관의 꼭대기). 크기만 견주면 고르게 흔들 때 한 번 앞뒤와 헷갈린다. 10 ms 로 훑고 1 ms 로 다듬는다
  const auto left_over = [&](double tried) {
    const auto matched = pair_up(windows, phone, tried);
    if (matched.size() < kLeast) return 1e9;
    const auto f = fit(matched);
    return f.total > 0.0 ? f.error / f.total : 1e9;
  };
  double least = 1e18, late = 0.0;
  for (int step = -100; step <= 100; ++step) {
    if (const double e = left_over(0.01 * step * kSearch); e < least) least = e, late = 0.01 * step * kSearch;
  }
  const double coarse = late;
  for (int step = -15; step <= 15; ++step) {
    if (const double e = left_over(coarse + 0.001 * step); e < least) least = e, late = coarse + 0.001 * step;
  }
  out.phone_late = late;
  // 놓친 장 (ICP) 을 덜 믿는다: 잔차가 가운데값의 몇 배인 구간의 무게를 줄이며 세 번
  auto pairs = pair_up(windows, phone, late);
  Fit f = fit(pairs);
  std::vector<double> errors(pairs.size());
  double sigma = 0.0;
  for (int round = 0; round < 3; ++round) {
    for (std::size_t i = 0; i < pairs.size(); ++i) {
      const auto r = rotate(f.rotation, {pairs[i].phone[0] - f.phone_mean[0], pairs[i].phone[1] - f.phone_mean[1], pairs[i].phone[2] - f.phone_mean[2]});
      errors[i] = std::hypot(pairs[i].camera[0] - f.camera_mean[0] - r[0], pairs[i].camera[1] - f.camera_mean[1] - r[1], pairs[i].camera[2] - f.camera_mean[2] - r[2]);
    }
    auto sorted = errors;
    std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2), sorted.end());
    sigma = sorted[sorted.size() / 2] / 1.538;  // 세 축 정규 분포의 길이의 가운데값 = 1.538 σ
    for (std::size_t i = 0; i < pairs.size(); ++i) pairs[i].weight = 1.0 / (1.0 + std::pow(errors[i] / std::max(1e-9, 4.0 * sigma), 2));
    f = fit(pairs);
  }
  out.base_from_phone = f.rotation;
  out.used = pairs.size();
  out.residual = f.total > 0.0 ? std::sqrt(f.error / f.total) : 1.0;
  std::array<std::array<double, 3>, 3> information{};
  std::vector<double> amount;  // 여기까지 돈 양
  for (const auto& m : pairs) {
    const Vec3 c{m.camera[0] - f.camera_mean[0], m.camera[1] - f.camera_mean[1], m.camera[2] - f.camera_mean[2]};
    const double square = dot(c, c);
    amount.push_back((amount.empty() ? 0.0 : amount.back()) + square);
    out.turned_deg += std::sqrt(square) * kDeg;
    for (std::size_t i = 0; i < 3; ++i)
      for (std::size_t j = 0; j < 3; ++j) information[i][j] += m.weight * ((i == j ? square : 0.0) - c[i] * c[j]);
  }
  std::array<double, 3> values{};
  std::array<std::array<double, 3>, 3> vectors{};
  eigen<3>(information, values, vectors);
  const auto weak = static_cast<std::size_t>(std::min_element(values.begin(), values.end()) - values.begin());
  const bool one_axis = values[weak] < kOneAxis * *std::max_element(values.begin(), values.end());
  out.sigma_deg = std::min(180.0, sigma / std::sqrt(std::max(1e-18, values[weak])) * kDeg);
  out.weakest = {vectors[0][weak], vectors[1][weak], vectors[2][weak]};
  // 시간을 나눠 (돈 양이 같게) 토막마다 전체의 답에서 얼마나 더 돌려야 맞는지: 그 토막의 회전으로 알 수 있는 축만 센다
  out.spread_deg = 0.0;
  for (int part = 0; part < kParts; ++part) {
    std::array<std::array<double, 3>, 3> seen{};
    Vec3 pull{};
    for (std::size_t i = 0; i < pairs.size(); ++i) {
      if (std::min(kParts - 1, static_cast<int>(kParts * amount[i] / amount.back())) != part) continue;
      const auto& m = pairs[i];
      const auto r = rotate(f.rotation, {m.phone[0] - f.phone_mean[0], m.phone[1] - f.phone_mean[1], m.phone[2] - f.phone_mean[2]});
      const Vec3 e{m.camera[0] - f.camera_mean[0] - r[0], m.camera[1] - f.camera_mean[1] - r[1], m.camera[2] - f.camera_mean[2] - r[2]};
      const Vec3 torque{r[1] * e[2] - r[2] * e[1], r[2] * e[0] - r[0] * e[2], r[0] * e[1] - r[1] * e[0]};
      const double square = dot(r, r);
      for (std::size_t j = 0; j < 3; ++j) {
        pull[j] += m.weight * torque[j];
        for (std::size_t k = 0; k < 3; ++k) seen[j][k] += m.weight * ((j == k ? square : 0.0) - r[j] * r[k]);
      }
    }
    eigen<3>(seen, values, vectors);
    double square = 0.0;
    for (std::size_t j = 0; j < 3; ++j) {
      if (values[j] <= 0.0 || sigma / std::sqrt(values[j]) * kDeg > kSigma) continue;
      const double off = (vectors[0][j] * pull[0] + vectors[1][j] * pull[1] + vectors[2][j] * pull[2]) / values[j];
      square += off * off;
    }
    out.spread_deg = std::max(out.spread_deg, std::sqrt(square) * kDeg);
  }
  char text[256] = "";
  if (one_axis && out.sigma_deg > kSigma) {
    const auto& w = out.weakest;
    const char* other = std::abs(w[2]) > std::abs(w[0]) && std::abs(w[2]) > std::abs(w[1]) ? "끄덕이기 · 기울이기" : std::abs(w[1]) > std::abs(w[0]) ? "좌우 · 기울이기" : "좌우 · 끄덕이기";
    std::snprintf(text, sizeof(text), "덜 돌렸다: 한 축으로만 돌아 그 둘레의 각도를 모른다 (σ %.1f°) - %s 더 돌린다", out.sigma_deg, other);
  } else if (out.residual > kResidual) {
    std::snprintf(text, sizeof(text), "카메라와 폰이 다르게 움직였다 (안 맞는 회전 %.0f %%) - 폰을 단단히 묶고, 벽 · 가구가 보이는 곳에서 한 번에 2 초쯤 크게 돌린다", 100.0 * out.residual);
  } else if (out.spread_deg > kSpread) {
    std::snprintf(text, sizeof(text), "돌리는 동안 각도가 달라졌다 (%.1f°) - 폰이 헐겁다, 단단히 묶고 다시 한다", out.spread_deg);
  } else if (out.sigma_deg > kSigma) {
    std::snprintf(text, sizeof(text), "아직 덜 정확하다 (σ %.1f°) - 좌우 · 끄덕이기 · 기울이기를 더 한다", out.sigma_deg);
  }
  out.doubt = text;
  return out;
}

}  // namespace rgbd_slam
