#pragma once
// 벨트 줄을 걸음마다 파일에 적는다 (--record): 팔마다 관절 · 빠르기 · 모터가 받은 목표, 벨트 위 물건의 자리. 집기 정책 (ml/rl_pick) 이 여기서 규칙 집기를 배우고, 배울 세상의 물리를 견준다
//   <파일>.json: 모터 이름 · 칸의 뜻 · 나온 물건 (종류 · 크기 · 무게).  <파일>.bin: float32 줄. 판으로 자르는 것은 읽는 쪽이 한다
#include <array>
#include <fstream>
#include <string>
#include <vector>

#include "items/line_item.hpp"
#include "srf_simulator/world.hpp"

namespace openarm_recycling {

class LineRecorder {
 public:
  static constexpr int kItems = 12;     // 한 줄에 적는 물건: 새로 나온 것부터
  static constexpr int kItemValues = 8;  // 번호 · 자리 (x y z) · 방향 (w x y z). 번호 −1 은 빈 칸

  explicit LineRecorder(std::string path);  // 못 쓰면 std::runtime_error
  ~LineRecorder();
  void update(srf_simulator::World& world, const std::vector<LineItem>& items);  // 시뮬레이션 스레드에서 걸음마다

 private:
  struct Motor {
    std::string name;
    int actuator = 0, position = 0, velocity = 0;
  };
  void find_motors(const srf_simulator::World& world);
  [[nodiscard]] srf_engine::Json described(const srf_simulator::World& world, const LineItem& item) const;

  std::string path_;
  std::ofstream rows_;
  const void* model_ = nullptr;  // 물건이 나오면 모델을 다시 만든다: 번호를 다시 찾는다
  std::vector<Motor> motors_;
  srf_engine::Json items_ = srf_engine::Json::array();
  std::vector<float> row_;
};

}  // namespace openarm_recycling
