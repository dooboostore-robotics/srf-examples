#pragma once
// 한 종류를 집으려던 것들

namespace openarm_recycling {

struct PickCount {
  int tried = 0;    // 내려간 수. 아래 넷의 합 (멈추거나 끊길 때 하던 것은 빼고)
  int brought = 0;  // 통 위까지 쥐고 갔다
  int empty = 0;    // 닫았는데 손이 비었다
  int lost = 0;     // 옮기다 놓쳤다
  int stuck = 0;    // 쥐었는데 통으로 가는 길이 없었다
  int other = 0;    // 그 가운데 정책이 시킨 것 대신 곁의 것을 들었다
  int gone = 0;     // 위에 와 보니 물건이 거기 없다 (내려가지 않았다)
};

}  // namespace openarm_recycling
