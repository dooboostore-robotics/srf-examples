#pragma once
// 무리 (부대) — viz 중앙 서버의 노드 (front/GroupPlugin.ts 의 무리 패널 · RtsPlugin.ts 의 Shift+숫자 · 숫자 가 부른다): 번호 1..9 마다 로봇 이름 목록.
//   바뀔 때마다 토픽 "group" (String JSON, latched) 으로 알린다: {"1": ["waffle1", "waffle2"], ...} — 다른 노드 · 로봇도 구독해 쓸 수 있다.
//   꼬리표 "이름(id)" 가 아니라 이름으로 둔다: 로봇이 다시 켜져 App id 가 바뀌어도 같은 무리다. 화면 (브라우저) 이 여럿이어도 같은 무리를 본다.
//   shortcut: 파일에 남기지 않는다 — viz 를 다시 켜면 비어 있다.
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"

namespace multi_control {

class GroupNode final : public srf_engine::Node {
 public:
  static constexpr int kFirst = 1, kLast = 9;  // 숫자 키 1..9
  explicit GroupNode(srf_engine::Context& context);

  // 번호에 로봇 이름들을 둔다 (빈 목록 = 비우기). 못 하면 까닭 (빈 문자열 = 됨)
  std::string save(int id, std::vector<std::string> robots);
  [[nodiscard]] srf_engine::Json status() const;  // {"1": [이름...], ...} — 빈 번호는 없다

 private:
  [[nodiscard]] srf_engine::Json json_locked() const;

  srf_engine::Publisher<srf_engine::msgs::String> publisher_;
  mutable std::mutex mutex_;
  std::map<int, std::vector<std::string>> groups_;
};

}  // namespace multi_control
