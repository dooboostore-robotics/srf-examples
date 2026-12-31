#pragma once
// 이 장면에서 로봇과 벨트가 선 자리: 정해지지 않은 것을 장면마다 흔든다
namespace openarm_recycling::data_make {

struct Stance {
  double raise = 0.0;  // m: 받침대를 이만큼 높인다
  double back = 0.0;   // m: 로봇을 벨트에서 이만큼 더 멀리 (− 는 가까이)
  double turn = 0.0;   // rad: 로봇의 몸을 물건이 오는 쪽으로
  double wide = 1.0;   // 벨트의 폭의 배율. 벨트 위의 자리 (y) 를 적은 설정도 이 배로 읽는다
};

}  // namespace openarm_recycling::data_make
