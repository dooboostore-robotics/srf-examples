#pragma once

// 가짜 D435: 네모난 방을 천천히 돌며 본다. swing() 이면 좌우 · 위아래 · 옆으로 세 번씩 돌리고, 묶인 폰의 자이로 (phone_rate) 도 같은 움직임에서 낸다. 크기 · 빠르기 · 렌즈 · 압축 · 잡음을 실물에 맞춰, 앱의 흐름과 기록의 크기 · CPU 를 장치 없이 본다 (정확도 시험이 아니다)
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <optional>
#include <random>
#include <thread>
#include <utility>
#include <vector>

#include "realsense_srf/depth_processing.hpp"
#include "realsense_srf/frame_encode.hpp"
#include "realsense_srf/hardware/realsense_base_hardware.hpp"
#include "srf_engine/math.hpp"

namespace rgbd_slam {

class FakeCamera final : public realsense_srf::RealSenseBaseHardware {
 public:
  static constexpr int kFps = 30;

  explicit FakeCamera(int jpeg_quality = 0) : jpeg_quality_(jpeg_quality) {  // 0 = 색을 rgb8 로
    calibration_.depth = {848, 480, 425.3F, 425.3F, 423.1F, 238.7F};
    calibration_.color = {848, 480, 616.9F, 616.4F, 420.6F, 243.2F};
    calibration_.color_from_depth.t[0] = 0.0148F;
    std::mt19937 random(7);
    std::normal_distribution<float> normal;
    for (float& value : noise_) value = normal(random);
  }
  ~FakeCamera() override { stop(); }

  static constexpr double kPitch = 0.297;  // rad: 아래로 17°
  // 폰이 묶인 각도 (카메라 몸 — x 앞 · z 위 — 에서 본 폰)
  static srf_engine::msgs::Quaternion phone_mount() { return srf_engine::math::from_rpy(1.5, -0.2, 0.3); }
  static double now() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }
  void swing() { swing_ = now() + 1.0; }
  // 폰 좌표의 각속도 (rad/s)
  [[nodiscard]] std::array<double, 3> phone_rate(double time) const {
    using namespace srf_engine;
    constexpr double kStep = 1e-3;
    const auto turn = math::multiply(math::conjugate(math::multiply(pose(time - kStep), phone_mount())), math::multiply(pose(time + kStep), phone_mount()));
    const double scale = (turn.w < 0.0 ? -2.0 : 2.0) / (2.0 * kStep);
    return {turn.x * scale, turn.y * scale, turn.z * scale};
  }

  void plug(bool in) { plugged_ = in; }  // USB: 빠져 있으면 장이 안 오고, 다시 켜도 안 켜진다 (RealSenseHardware 와 같다)

  void start() override {
    if (running_ || !plugged_) return;
    running_ = true;
    worker_ = std::thread([this] { work(); });
  }
  void stop() override {
    running_ = false;
    if (worker_.joinable()) worker_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    color_.reset(), depth_.reset();
  }
  void connect() override { start(); }
  void disconnect() override { stop(); }
  [[nodiscard]] bool is_connected() const override { return running_; }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_color() override { return take(color_); }
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_depth() override { return take(depth_); }
  [[nodiscard]] realsense_srf::RealSenseStats stats() const override {
    realsense_srf::RealSenseStats s;
    s.running = running_, s.frames = s.color_frames = s.depth_frames = frames_;
    s.serial = "fake", s.product = "Fake D435", s.usb = "3.2";
    return s;
  }
  [[nodiscard]] std::optional<realsense_srf::CameraCalibration> calibration() const override { return calibration_; }

 private:
  using Image = realsense_srf::RealSenseImage;
  std::optional<Image> take(std::optional<Image>& image) {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(image, std::nullopt);
  }

  struct Hit {
    double z = 0.0;  // 광축 방향 거리 (m)
    std::array<double, 3> at{};
    int wall = 0;
  };
  // 카메라 몸의 자세: 1 초에 5° 돌며, swing() 뒤에는 축마다 6 초 (2 초에 한 번, ±28 · 25 · 25°)
  [[nodiscard]] srf_engine::msgs::Quaternion pose(double time) const {
    const double t = time - swing_, wave = std::sin(3.14159265358979 * t);
    const int axis = t < 0.0 || t >= 18.0 ? -1 : static_cast<int>(t / 6.0);
    return srf_engine::math::from_rpy(axis == 2 ? 0.436 * wave : 0.0, kPitch + (axis == 1 ? 0.436 * wave : 0.0), 0.087 * (time - born_) + (axis == 0 ? 0.489 * wave : 0.0));
  }
  using Axes = std::array<srf_engine::msgs::Vector3, 3>;  // 카메라 광축 x (오른쪽) · y (아래) · z (앞) 의 방 좌표
  static Axes axes_of(const srf_engine::msgs::Quaternion& q) {
    return {srf_engine::math::rotate(q, {0.0, -1.0, 0.0}), srf_engine::math::rotate(q, {0.0, 0.0, -1.0}), srf_engine::math::rotate(q, {1.0, 0.0, 0.0})};
  }
  // 방 6 × 5 × 2.6 m 안, 높이 1.3 m
  static Hit look(double x, double y, const Axes& a) {
    const std::array<double, 3> from{0.4, -0.3, 1.3}, low{-3.0, -2.5, 0.0}, high{3.0, 2.5, 2.6};
    const std::array<double, 3> way{x * a[0].x + y * a[1].x + a[2].x, x * a[0].y + y * a[1].y + a[2].y, x * a[0].z + y * a[1].z + a[2].z};
    Hit hit;
    hit.z = 1e9;
    for (int axis = 0; axis < 3; ++axis) {
      const auto i = static_cast<std::size_t>(axis);
      if (std::abs(way[i]) < 1e-9) continue;
      const double t = ((way[i] > 0.0 ? high[i] : low[i]) - from[i]) / way[i];
      if (t < hit.z) hit.z = t, hit.wall = axis * 2 + (way[i] > 0.0);
    }
    for (std::size_t i = 0; i < 3; ++i) hit.at[i] = from[i] + hit.z * way[i];
    return hit;
  }
  float noise(std::uint32_t i) const { return noise_[i & (noise_.size() - 1)]; }

  Image depth_image(const Axes& axes, std::uint32_t seed) const {
    constexpr int kWidth = 424, kHeight = 240;
    const auto k = realsense_srf::scaled(calibration_.depth, kWidth, kHeight);
    Image out{kWidth, kHeight, "16UC1", kWidth * 2, std::vector<std::uint8_t>(kWidth * kHeight * 2)};
    for (int v = 0; v < kHeight; ++v)
      for (int u = 0; u < kWidth; ++u) {
        const double z = look((u - k.cx) / k.fx, (v - k.cy) / k.fy, axes).z;
        const auto at = static_cast<std::uint32_t>(v * kWidth + u);
        const auto mm = static_cast<std::uint16_t>(std::clamp(1000.0 * (z + 0.0038 * z * z * static_cast<double>(noise(seed + at))), 0.0, 65535.0));  // 스테레오 0.08 px
        std::memcpy(out.data.data() + 2 * at, &mm, 2);
      }
    return out;
  }
  // 기록의 크기를 재려면 실물처럼 잘 안 눌려야 한다: 20 cm 무늬 + 거리에 따른 밝기 + 1 cm 잔무늬 + 화소 잡음
  Image color_image(const Axes& axes, std::uint32_t seed) const {
    const auto& k = calibration_.color;
    std::vector<std::uint8_t> rgb(static_cast<std::size_t>(k.width * k.height * 3));
    constexpr int kParts = 3;
    std::array<std::thread, kParts> parts;
    for (int part = 0; part < kParts; ++part) parts[static_cast<std::size_t>(part)] = std::thread([&, part] { paint(axes, seed, k.height * part / kParts, k.height * (part + 1) / kParts, rgb); });
    for (auto& part : parts) part.join();
    const auto width = static_cast<std::uint32_t>(k.width), height = static_cast<std::uint32_t>(k.height);
    if (jpeg_quality_ > 0) return {width, height, "jpeg", 0, realsense_srf::encode_jpeg_rgb(rgb.data(), k.width, k.height, k.width * 3, jpeg_quality_)};
    return {width, height, "rgb8", width * 3, std::move(rgb)};
  }
  void paint(const Axes& axes, std::uint32_t seed, int from, int to, std::vector<std::uint8_t>& rgb) const {
    const auto& k = calibration_.color;
    for (int v = from; v < to; ++v)
      for (int u = 0; u < k.width; ++u) {
        const Hit hit = look((u - k.cx) / k.fx, (v - k.cy) / k.fy, axes);
        std::uint32_t cell = static_cast<std::uint32_t>(hit.wall);  // 20 cm 칸마다 다른 밝기: 특징점이 생긴다
        for (const double p : hit.at) cell = cell * 31U + static_cast<std::uint32_t>(std::floor(p * 5.0 + 1000.001));
        cell = (cell ^ (cell >> 7)) * 2654435761U;
        std::uint32_t fine = 0;
        for (const double p : hit.at) fine = fine * 131U + static_cast<std::uint32_t>(p * 100.0 + 100000.5);
        const float shade = 1.2F / (1.0F + 0.12F * static_cast<float>(hit.z)), grain = 6.0F * noise((fine ^ (fine >> 9)) * 2654435761U >> 8);
        const auto at = static_cast<std::uint32_t>(v * k.width + u);
        for (std::uint32_t c = 0; c < 3; ++c)
          rgb[3 * at + c] = static_cast<std::uint8_t>(std::clamp(shade * (70.0F + static_cast<float>((cell >> (8 * c + 4)) & 127U)) + grain + 3.0F * noise(seed + 5 * at + c), 0.0F, 255.0F));
      }
  }
  void work() {
    auto next = std::chrono::steady_clock::now();
    while (running_) {
      std::this_thread::sleep_until(next += std::chrono::microseconds(1000000 / kFps));
      if (!plugged_) continue;
      const double stamp = now();
      const auto axes = axes_of(pose(stamp));
      const auto seed = static_cast<std::uint32_t>(frames_) * 7919U;
      Image color = color_image(axes, seed), depth = depth_image(axes, seed);
      color.stamp = depth.stamp = stamp;
      std::lock_guard<std::mutex> lock(mutex_);
      color_ = std::move(color), depth_ = std::move(depth);
      ++frames_;
    }
  }

  const int jpeg_quality_;
  realsense_srf::CameraCalibration calibration_;
  std::array<float, 1U << 16> noise_{};
  const double born_ = now();
  std::atomic<double> swing_{1e18};
  std::atomic<bool> plugged_{true}, running_{false};
  std::atomic<std::uint64_t> frames_{0};
  std::thread worker_;
  std::mutex mutex_;
  std::optional<Image> color_, depth_;
};

}  // namespace rgbd_slam
