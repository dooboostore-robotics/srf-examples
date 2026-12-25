#pragma once
// dataset.cpp 가 여는 "world/recycling_world.hpp" 의 자리: 원래 세상을 감싸 배경 (바닥 · 벽) 과 잡동사니만 흔든다. 물품 · 박스 · 정답은 원래 것 그대로다.
#include "../../../simulator/world/recycling_world.hpp"

#include <memory>
#include <random>

namespace rl_recycling::sim {

class ShakenWorld {
 public:
  static constexpr int kObstacleIdBase = RecyclingWorld::kObstacleIdBase;
  static constexpr double kObstacleHeight = RecyclingWorld::kObstacleHeight;

  void randomize(const SceneConfig& config);
  // 원래 조각 다음에 잡동사니 (번호 -1 = 배경). 가림 비율은 dataset.cpp 가 물품만 따로 그려 재므로 잡동사니에 가려진 만큼 줄어든다
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out) const;

  [[nodiscard]] auto default_markers() const { return world_->default_markers(); }
  [[nodiscard]] auto items() const { return world_->items(); }
  [[nodiscard]] const auto& layout() const { return world_->layout(); }
  [[nodiscard]] const auto& obstacles() const { return world_->obstacles(); }
  [[nodiscard]] double time() const { return world_->time(); }
  [[nodiscard]] std::string truth_json(double time) const { return world_->truth_json(time); }
  static double share(const char* name);  // 설정의 scene 에 적힌 몫 (없으면 0)
  // 물품을 손에 쥐인 자리로 옮기고 그리퍼 관절 값을 돌려준다. hand = 그 순간의 end_effector_link
  double hold(int id, const srf_simulator::render::Pose& hand, std::mt19937& rng);
  void add_obstacle_instances(std::vector<srf_simulator::render::Instance>& out) const { world_->add_obstacle_instances(out); }

 private:
  std::unique_ptr<RecyclingWorld> world_ = std::make_unique<RecyclingWorld>();  // 장면마다 새로 만든다: 이어 쓰면 지운 물품의 물리가 남아 장마다 느려지고 메모리가 는다 (32 장에 2 GB)
  std::uint32_t seed_ = 0;
  std::vector<srf_simulator::render::Instance> clutter_;
};

}  // namespace rl_recycling::sim

#ifdef main  // dataset.cpp 를 컴파일할 때만 (CMakeLists.txt)
#define RecyclingWorld ShakenWorld
#endif
