// 폰이 묶인 각도 찾기 (phone_align.hpp): 아는 각도 · 시각 차이로 만든 회전에서 되찾는지, 덜 돌렸거나 헐거우면 못 믿는다고 하는지
#include <cstdio>
#include <functional>
#include <random>

#include "phone_align.hpp"
#include "test_framework.hpp"

namespace {
using namespace rgbd_slam;
constexpr double kRad = 1.0 / align::kDeg;

struct Motion {
  std::vector<CameraTurn> camera;
  std::vector<PhoneTurn> phone;
};
// angles: 시각 → base_link 의 roll · pitch · yaw. mount: 시각 → base_link 에서 본 폰
Motion record(double seconds, double late, const std::function<Vec3(double)>& angles, const std::function<Quat(double)>& mount) {
  using namespace srf_engine;
  std::mt19937 random(1);
  std::normal_distribution<double> normal;
  Motion m;
  const auto pose = [&](double t) {
    const auto a = angles(t);
    return math::from_rpy(a[0], a[1], a[2]);
  };
  for (double t = 0.0; t < seconds; t += 1.0 / 30.0)  // ICP 의 떨림 0.1°
    m.camera.push_back({t, math::multiply(pose(t), align::exp({0.1 * kRad * normal(random), 0.1 * kRad * normal(random), 0.1 * kRad * normal(random)}))});
  for (double t = 0.0; t < seconds; t += 0.01) {
    constexpr double kStep = 1e-4;
    const auto turn = align::log(math::multiply(math::conjugate(math::multiply(pose(t - kStep), mount(t - kStep))), math::multiply(pose(t + kStep), mount(t + kStep))));
    m.phone.push_back({t + late, {turn[0] / (2 * kStep) + 0.004, turn[1] / (2 * kStep) - 0.002, turn[2] / (2 * kStep)}});  // 바이어스 0.2 °/s
  }
  return m;
}
Vec3 every_way(double t) {  // 좌우 · 위아래 · 옆으로 네 번씩
  const double swing = std::sin(M_PI * t);
  return t < 8.0 ? Vec3{0.0, 0.0, 0.5 * swing} : t < 16.0 ? Vec3{0.0, 0.4 * swing, 0.0} : Vec3{0.4 * swing, 0.0, 0.0};
}
}  // namespace

SRF_TEST(phone_align_finds_angle_and_delay_however_the_phone_is_mounted) {
  for (const Vec3 rpy : {Vec3{0, 0, 0}, Vec3{180, 0, 0}, Vec3{0, 0, 180}, Vec3{90, 0, 90}, Vec3{37, -20, 65}}) {
    const auto mounted = srf_engine::math::from_rpy(rpy[0] * kRad, rpy[1] * kRad, rpy[2] * kRad);
    const auto m = record(24.0, 0.137, every_way, [&](double) { return mounted; });
    const auto found = align_phone(m.camera, m.phone);
    const double off = align::angle_between(mounted, found.base_from_phone) * align::kDeg;
    std::printf("       (%4.0f %4.0f %4.0f)°: %.2f° 빗나감 (σ %.2f°, 토막마다 %.2f°, 남는 회전 %.0f %%), 시각 %.0f ms\n", rpy[0], rpy[1], rpy[2], off, found.sigma_deg, found.spread_deg,
                100.0 * found.residual, 1e3 * found.phone_late);
    CHECK(off < 0.5);
    CHECK_NEAR(0.137, found.phone_late, 0.004);
    CHECK_EQ(std::string(), found.doubt);
  }
}

SRF_TEST(phone_align_doubts_one_axis_and_a_loose_phone) {
  const auto mounted = [](double) { return srf_engine::math::from_rpy(0.3, 0.2, 0.1); };
  const auto yaw_only = record(24.0, 0.0, [](double t) { return Vec3{0.0, 0.0, 0.5 * std::sin(M_PI * t)}; }, mounted);
  const auto one = align_phone(yaw_only.camera, yaw_only.phone);
  CHECK(one.doubt.find("끄덕이기 · 기울이기 더") != std::string::npos);
  CHECK(std::abs(one.weakest[2]) > 0.99);
  const auto slipped = record(24.0, 0.0, [](double t) { return every_way(std::fmod(2.0 * t, 24.0)); }, [](double t) { return srf_engine::math::from_rpy(0.3, 0.2, t < 12.0 ? 0.1 : 0.3); });
  const auto loose = align_phone(slipped.camera, slipped.phone);
  std::printf("       한가운데서 11.5° 미끄러짐: σ %.2f°, 토막마다 %.2f°, 남는 회전 %.0f %% → %s\n", loose.sigma_deg, loose.spread_deg, 100.0 * loose.residual, loose.doubt.c_str());
  CHECK(loose.doubt.find("단단히") != std::string::npos);
  // 흔들 때마다 4° 씩 처져 따라온다 (고무줄로 묶은 폰): 답이 3.7° 빗나간다
  const auto dragging = record(24.0, 0.0, every_way, [](double t) {
    const auto a = every_way(t);
    return srf_engine::math::multiply(srf_engine::math::from_rpy(0.3, 0.2, 0.1), align::exp({-a[0] / 0.4 * 4.0 * kRad, -a[1] / 0.4 * 4.0 * kRad, -a[2] / 0.5 * 4.0 * kRad}));
  });
  CHECK(align_phone(dragging.camera, dragging.phone).doubt.find("단단히") != std::string::npos);
  const auto short_one = record(3.0, 0.0, every_way, mounted);
  CHECK(!align_phone(short_one.camera, short_one.phone).doubt.empty());
}
