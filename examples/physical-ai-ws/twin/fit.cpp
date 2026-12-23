#include "fit.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

namespace physical_ai::twin {

namespace {
using Matrix = std::vector<std::vector<double>>;
constexpr double kStep = 0.8;          // 유한 차분 걸음 (폭의 몫): 넓게 시작해 (바닥 미끄러짐의 잔떨림을 넘는다) 더 못 가면 줄인다
constexpr double kSigmaScale = 2.5;    // 조율 씨에서 오차/σ 의 RMS 가 2.5: 모델이 꺾인 곳 (정지 마찰) 이 많아 선형 어림의 σ 는 작다
constexpr double kSamplesPerFact = 400;  // 잇단 잔차는 서로 비슷하다 (한 동작의 어긋남이 여러 표본에 걸린다). 조율 씨 101–103 에서 20 이면 오차/σ 의 RMS 가 5.4 라 그 제곱쯤 키웠다

Matrix inverse(Matrix a) {
  const std::size_t n = a.size();
  Matrix out(n, std::vector<double>(n));
  for (std::size_t i = 0; i < n; ++i) out[i][i] = 1.0;
  for (std::size_t i = 0; i < n; ++i) {
    std::size_t pivot = i;
    for (std::size_t k = i + 1; k < n; ++k) if (std::abs(a[k][i]) > std::abs(a[pivot][i])) pivot = k;
    if (std::abs(a[pivot][i]) < 1e-12) throw std::runtime_error("맞추기: 역행렬이 없다");
    std::swap(a[i], a[pivot]), std::swap(out[i], out[pivot]);
    const double by = a[i][i];
    for (std::size_t j = 0; j < n; ++j) a[i][j] /= by, out[i][j] /= by;
    for (std::size_t k = 0; k < n; ++k) {
      if (k == i || a[k][i] == 0.0) continue;
      const double f = a[k][i];
      for (std::size_t j = 0; j < n; ++j) a[k][j] -= f * a[i][j], out[k][j] -= f * out[i][j];
    }
  }
  return out;
}

double squares(const std::vector<double>& r) {
  double sum = 0.0;
  for (const double v : r) sum += v * v;
  return sum;
}
}  // namespace

Fit fit(const sim::RobotPhysics& start, std::vector<std::size_t> free, const std::function<std::vector<double>(const sim::RobotPhysics&)>& residuals, int threads, double least_step, int iterations) {
  Fit out;
  out.free = std::move(free);
  const std::size_t n = out.free.size();
  std::vector<double> u(n);  // (값 − 보통 값) / 폭
  for (std::size_t i = 0; i < n; ++i) u[i] = (start[out.free[i]] - sim::kPhysics[out.free[i]].typical) / sim::kPhysics[out.free[i]].spread;
  const auto physics_at = [&](const std::vector<double>& at) {
    auto physics = start;
    for (std::size_t i = 0; i < n; ++i) {
      const auto& p = sim::kPhysics[out.free[i]];
      physics[out.free[i]] = p.typical + at[i] * p.spread;
      if (p.typical > 0.0) physics[out.free[i]] = std::max(physics[out.free[i]], 0.02 * p.typical);  // 마찰 · 늦음 · 무게는 음수가 없다
    }
    return physics;
  };
  std::vector<double> r = residuals(physics_at(u));
  out.replays = 1;
  const double count = static_cast<double>(r.size());
  out.before = squares(r) / count;
  double weight = 1.0;  // 잔차 하나의 무게: 겹친 표본 · 모델이 못 따라가는 몫만큼 줄인다
  const auto reweigh = [&] { weight = 1.0 / (kSamplesPerFact * std::max(0.02, squares(r) / count)); };
  const auto cost = [&](const std::vector<double>& residual, const std::vector<double>& at) { return weight * squares(residual) + squares(at); };
  Matrix h;
  double damping = 1e-3, width = kStep;
  for (int iteration = 0; iteration < iterations; ++iteration) {
    reweigh();
    Matrix jacobian(n);
    std::atomic<std::size_t> next{0};
    std::vector<std::thread> pool;
    std::vector<std::exception_ptr> errors(n);
    for (int t = 0; t < threads; ++t)
      pool.emplace_back([&] {
        for (std::size_t i; (i = next++) < n;) {
          try {
            auto at = u;
            const double step = u[i] > 0.0 ? -width : width;  // 보통 값 쪽으로
            at[i] += step;
            jacobian[i] = residuals(physics_at(at));
            for (std::size_t k = 0; k < r.size(); ++k) jacobian[i][k] = (jacobian[i][k] - r[k]) / step;
          } catch (...) {
            errors[i] = std::current_exception();
          }
        }
      });
    for (auto& thread : pool) thread.join();
    for (const auto& error : errors) if (error) std::rethrow_exception(error);
    out.replays += static_cast<int>(n);

    h.assign(n, std::vector<double>(n));
    std::vector<double> g(n);
    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = i; j < n; ++j) {
        double sum = 0.0;
        for (std::size_t k = 0; k < r.size(); ++k) sum += jacobian[i][k] * jacobian[j][k];
        h[i][j] = h[j][i] = weight * sum + (i == j ? 1.0 : 0.0);
      }
      for (std::size_t k = 0; k < r.size(); ++k) g[i] += weight * jacobian[i][k] * r[k];
      g[i] += u[i];
    }
    const double old = cost(r, u);
    bool moved = false;
    double gained = 0.0;
    for (int attempt = 0; attempt < 5 && !moved; ++attempt) {
      auto damped = h;
      for (std::size_t i = 0; i < n; ++i) damped[i][i] *= 1.0 + damping;
      const auto inv = inverse(damped);
      auto at = u;
      for (std::size_t i = 0; i < n; ++i)
        for (std::size_t j = 0; j < n; ++j) at[i] -= inv[i][j] * g[j];
      for (double& v : at) v = std::clamp(v, -4.0, 4.0);
      auto tried = residuals(physics_at(at));
      ++out.replays;
      if (const double now = cost(tried, at); now < old) {
        gained = (old - now) / old;
        u = std::move(at), r = std::move(tried);
        damping = std::max(1e-6, damping * 0.1);
        moved = true;
      } else {
        damping *= 10.0;
      }
    }
    if (moved && gained > 0.05) continue;
    if (width <= least_step) break;
    width /= 2.0, damping = 1e-3;
  }
  out.after = squares(r) / count;
  out.found = physics_at(u);
  const auto covariance = inverse(h);
  out.correlation.assign(n, std::vector<double>(n));
  for (std::size_t i = 0; i < n; ++i) {
    out.sigma.push_back(std::min(1.0, kSigmaScale * std::sqrt(covariance[i][i])) * sim::kPhysics[out.free[i]].spread);
    for (std::size_t j = 0; j < n; ++j) out.correlation[i][j] = covariance[i][j] / std::sqrt(covariance[i][i] * covariance[j][j]);
  }
  return out;
}

}  // namespace physical_ai::twin
