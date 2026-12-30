#pragma once
// 찌그러뜨리는 식 하나: 부품마다 같은 식을 쓰면 서로 어긋나지 않는다. 값은 설정의 items/shapes/crush
#include <optional>
#include <vector>

#include "dice.hpp"
#include "items/shapes/wrinkles.hpp"
#include "srf_simulator/mesh/mesh.hpp"

namespace openarm_recycling {

class Crusher {
 public:
  static Crusher dents(const srf_engine::Json& values, double height, Dice& dice);    // 자잘한 자국만 (멀쩡한 물건)
  static Crusher crushed(const srf_engine::Json& values, double height, Dice& dice);  // 밟히고 접힌 것
  srf_simulator::Vec3f operator()(srf_simulator::Vec3f p) const;

 private:
  struct Dent {
    double angle, at, wide, tall, depth;  // 둘레의 각 (rad) · 높이의 몫 · 폭 (rad) · 높이의 폭 (몫) · 깊이 (반지름의 몫)
  };

  double height_ = 0.1;
  std::vector<Dent> dents_;
  double way_ = 0.0;                                     // 누른 쪽 (rad)
  double flat_ = 0.0, middle_ = 0.5, spread_ = 1.0;      // 납작해진 몫, 가장 눌린 높이와 그 폭 (몫)
  double shorten_ = 0.0, buckle_ = 0.0, phase_ = 0.0;    // 위에서 눌려 줄어든 몫과 그때 생긴 주름
  int folds_ = 0, sides_ = 0;
  double crinkle_ = 0.0;                                 // 얇은 벽이 접혀 생긴 모난 주름의 깊이 (반지름의 몫)
  std::optional<Wrinkles> wrinkles_;
  double fold_ = 0.0, fold_at_ = 0.5;                    // 꺾인 각 (rad) 과 자리 (몫)
};

}  // namespace openarm_recycling
