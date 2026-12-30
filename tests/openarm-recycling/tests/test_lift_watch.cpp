// 손만 보고 들었는지 아는 것: 벨트에 눌린 손 · 빈손 · 놓친 것은 든 것이 아니다
#include <cstdio>

#include "engine/policy/lift_watch.hpp"

using openarm_recycling::LiftWatch;

namespace {
int failures = 0;
void check(bool ok, const char* what) {
  std::printf("%s %s\n", ok ? "ok  " : "FAIL", what);
  failures += ok ? 0 : 1;
}
// 1 초 동안 같은 모습이면
bool after(LiftWatch watch, double told, double finger, double height) {
  bool lifted = false;
  for (int i = 0; i <= 50; ++i) lifted = watch.lifted(i * 0.02, told, finger, height);
  return lifted;
}
}  // namespace

int main() {
  LiftWatch watch;
  check(!after(watch, 0.044, 0.044, 0.9), "an open hand in the air lifted nothing");
  watch.closing(0.5);
  check(after(watch, 0.0, 0.029, 0.62), "a can between the fingers, 12 cm up");
  check(!after(watch, 0.0, 0.029, 0.55), "a hand that is held down at the belt lifted nothing");
  check(!after(watch, 0.0, 0.0, 0.62), "an empty hand lifted nothing");
  check(!after(watch, 0.03, 0.03, 0.62), "a hand that does not press holds nothing");
  bool lifted = false;
  for (int i = 0; i <= 25; ++i) lifted = lifted || watch.lifted(i * 0.02, i % 5 == 0 ? 0.003 : 0.0, 0.029, 0.62);
  check(lifted, "a short wish to open does not start the count again");
  watch = LiftWatch{}, watch.closing(0.5), lifted = false;
  for (int i = 0; i <= 50; ++i) lifted = lifted || watch.lifted(10.0 + i * 0.02, 0.0, i == 15 || i == 35 ? 0.0 : 0.029, 0.62);
  check(!lifted, "what slipped out starts the count again");
  return failures == 0 ? 0 : 1;
}
