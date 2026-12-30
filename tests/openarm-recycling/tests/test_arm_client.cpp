// 팔의 길이 끊기면 까닭이 남는다: 새 길에 밀린 것 · 다 간 것은 까닭이 아니다. 제어기는 흉내다 (팔의 모델이 없어도 돈다)
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <thread>

#include "opencr_srf/nodes/e_stop_node.hpp"

#include "engine/picking/arm_client.hpp"
#include "srf_engine/action/action_server.hpp"

using namespace openarm_recycling;
using namespace srf_engine::msgs::control;

namespace {
void check(bool ok, const char* what) {
  if (!ok) std::fprintf(stderr, "failed: %s\n", what), std::exit(1);
}

template <class Done>
void wait(const char* what, Done done) {
  const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!done()) {
    check(std::chrono::steady_clock::now() < end, what);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}
}  // namespace

int main() {
  srf_engine::Context context;
  std::atomic<bool> stop{false}, done{false};
  using Server = srf_engine::ActionServer<FollowJointTrajectoryGoal, FollowJointTrajectoryFeedback, FollowJointTrajectoryResult>;
  std::atomic<int> sent{0};
  std::atomic<double> last{0.0};
  Server controller(context, "left_joint_trajectory_controller/follow_joint_trajectory", [&](auto& handle) {
    FollowJointTrajectoryResult result;
    const int mine = ++sent;  // 새 목표가 앞의 것을 밀어낸다 (진짜 제어기처럼)
    const double told = handle.goal().trajectory.points.back().positions[0];
    last = told;
    if (told > 11.0) std::this_thread::sleep_for(std::chrono::milliseconds(150));  // 바쁜 컴퓨터: move() 가 기다리는 것보다 늦은 거절
    if (told < 0.0) return result.error_code = FollowJointTrajectoryResult::INVALID_GOAL, result.error_string = "the arms stopped by themselves", handle.abort(), result;
    if (told > 9.0) std::this_thread::sleep_for(std::chrono::milliseconds(20));  // 진짜 제어기는 새 길을 보기 전에 앞의 것을 끝낸다
    if (told > 9.0) return result.error_code = FollowJointTrajectoryResult::INVALID_TRAJECTORY, result.error_string = "too far", handle.abort(), result;
    while (!done && !stop && sent == mine) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    if (stop) result.error_string = "the E-STOP is on", handle.abort();
    if (sent != mine) result.error_code = FollowJointTrajectoryResult::INVALID_GOAL, result.error_string = "replaced", handle.request_cancel();
    return result;
  }, {}, 2);
  std::atomic<double> grip_seconds{0.0};
  Server gripper(context, "left_gripper_controller/follow_joint_trajectory", [&](auto& handle) {
    grip_seconds = handle.goal().trajectory.points.back().time_from_start;
    return FollowJointTrajectoryResult{};
  }, {}, 2);
  ArmClient arm(context, "left", {"joint"});
  srf_engine::msgs::JointState measured;
  measured.name = {"joint", "openarm_left_finger_joint1"}, measured.position = {0.0, 0.0};
  JointTrajectoryControllerState now;
  now.desired.positions = {0.0};
  wait("the client hears the arm", [&] { return context.topics().publish("joint_states", measured), context.topics().publish("left_joint_trajectory_controller/state", now), arm.ready(); });

  measured.velocity = {0.5, 0.0};
  wait("a moving arm is not still", [&] { return context.topics().publish("joint_states", measured), !arm.still(); });
  measured.velocity = {0.0, 0.5};
  wait("an arm is still while only the finger moves", [&] { return context.topics().publish("joint_states", measured), arm.still(); });
  check(arm.trouble().empty(), "no path, no trouble");
  // 물건을 쥐면 손가락은 시킨 자리 (0) 에 못 간다. 다시 벌리는 길은 시킨 자리에서부터라 더 길다: 짧게 시키면 제어기가 거절한다 (0.1 m/s)
  measured.position = {0.0, 0.03}, measured.velocity = {0.0, 0.0};
  wait("the client hears the finger", [&] { return context.topics().publish("joint_states", measured), arm.finger() == 0.03; });
  check(arm.grip(0.0).empty(), "the hand closes");
  wait("the gripper hears it", [&] { return grip_seconds > 0.0; });
  grip_seconds = 0.0;
  check(arm.grip(ArmClient::kOpen).empty(), "the hand opens");
  wait("the gripper hears it", [&] { return grip_seconds > 0.0; });
  check(grip_seconds * 0.1 >= ArmClient::kOpen, "the way back starts where the hand was told to be");
  measured.position = {0.0, 0.0};
  wait("the client hears the finger", [&] { return context.topics().publish("joint_states", measured), arm.finger() == 0.0; });
  check(arm.move(Motion::straight({0.0}, {10.0})) == "too far", "a refusal comes back at once");
  check(arm.trouble().empty(), "a refused path is not a stopped one");
  check(arm.move(Motion::straight({0.0}, {0.5})).empty() && arm.trouble().empty(), "a path on its way is no trouble");
  check(arm.move(Motion::straight({0.0}, {0.4})).empty(), "a second path is taken");
  check(arm.move(Motion::straight({0.0}, {10.0})) == "too far", "a third path is refused while the second is on its way");
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  check(arm.trouble().empty(), "a path that my own next one pushed out is not a stopped one");
  check(arm.move(Motion::straight({0.0}, {0.4})).empty(), "the arm goes on after a refusal");
  check(arm.move(Motion::straight({0.0}, {12.0})).empty(), "a refusal can come after the client stopped waiting for it");
  wait("a late refusal is told", [&] { return arm.trouble() == "too far"; });
  check(arm.refused_late() && arm.resume() == srf_manipulation::Joints{0.0} && arm.trouble().empty() && !arm.refused_late(), "after a late refusal the arm goes on from where it is told to be");
  check(arm.move(Motion::straight({0.0}, {0.4})).empty(), "the arm goes on after a late refusal");
  // 따라가는 걸음: 거절된 것은 그 걸음만 안 가고, 세어 둔다
  check(arm.follow({12.0}, 0.1).empty(), "a step is sent without waiting for the answer");
  wait("the refusal of the step comes", [&] { return !arm.trouble().empty(); });
  check(arm.follow({0.4}, 0.1).empty() && arm.skipped() == 1 && arm.trouble().empty(), "the next step goes, and the refused one is counted");
  stop = true;
  wait("a path that is stopped on its way says why", [&] { return arm.trouble() == "the E-STOP is on"; });
  stop = false;
  check(!arm.refused_late(), "a stopped path is not a refused one");
  check(arm.trouble() == "the E-STOP is on", "the reason stays");
  const int before = sent;
  check(arm.move(Motion::straight({0.0}, {0.3})) == "the E-STOP is on" && arm.grip(0.0) == "the E-STOP is on" && sent == before, "after a stop nothing is sent, also when it is released");
  static_cast<void>(arm.resume());
  check(arm.stopped(), "going on after a refusal does not forget a stop");

  // 사람이 새로 시작한 것은 간다
  ArmClient again(context, "left", {"joint"});
  wait("the new client hears the arm", [&] { return context.topics().publish("joint_states", measured), context.topics().publish("left_joint_trajectory_controller/state", now), again.ready(); });
  check(again.move(Motion::straight({0.0}, {0.3})).empty() && !again.stopped(), "a new client starts clean");
  done = true;
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  check(again.trouble().empty(), "a path that arrived is no trouble");

  // 가는 길이 없을 때, 로봇이 서 있다고 답한다: 거절처럼 다시 하지 않는다
  check(again.move(Motion::straight({0.0}, {-1.0})) == "the arms stopped by themselves" && again.stopped(), "a robot that stands is not a refused path");

  // 가는 길이 없을 때 눌렸다 바로 풀렸다
  const auto topics = [&](bool on, const char* press) {
    context.topics().publish(opencr_srf::E_STOP_PRESS_TOPIC_NAME, srf_engine::msgs::String{press}, srf_engine::QOS_LATCHED);
    context.topics().publish(opencr_srf::E_STOP_TOPIC_NAME, srf_engine::msgs::Bool{on}, srf_engine::QOS_LATCHED);
  };
  topics(false, "");
  ArmClient idle(context, "left", {"joint"});
  wait("the idle client hears the arm", [&] { return context.topics().publish("joint_states", measured), context.topics().publish("left_joint_trajectory_controller/state", now), idle.ready(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  check(!idle.stopped(), "no press, no stop");
  topics(true, "a-1"), topics(false, "a-1");
  wait("a press that is released at once is noticed", [&] { return idle.stopped(); });
  const int then = sent;
  check(idle.follow({0.3}, 0.1) == "the E-STOP was pressed" && idle.stopped() && sent == then, "a press holds back a step of a policy too, and the reason stays");
  check(idle.move(Motion::straight({0.0}, {0.3})) == "the E-STOP was pressed" && sent == then, "a press just before a path is sent holds it back");
  ArmClient late(context, "left", {"joint"});
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  check(!late.stopped(), "a press from before the start is no stop");
  topics(false, "a-2");  // true 를 못 들었다
  wait("the name of the press alone tells it", [&] { return late.stopped(); });

  // 무게의 처짐을 미리 더 시킨다: 처음에는 지금 시키는 자리에서, 끝에서는 다
  ArmClient heavy(context, "left", {"joint"}, [](const auto&) { return srf_manipulation::Joints{0.1}; });
  wait("the second client hears the arm", [&] { return context.topics().publish("joint_states", measured), context.topics().publish("left_joint_trajectory_controller/state", now), heavy.ready(); });
  const auto begin = heavy.begin();
  check(heavy.move(Motion::straight(begin, begin)).empty() && std::abs(last) < 1e-6, "the extra command grows from nothing");
  check(heavy.move(Motion::straight(begin, {0.8})).empty() && std::abs(last - 0.9) < 1e-6, "a longer path ends with all of it");
  // 늦게 거절된 길의 처짐은 시킨 적이 없다: 이어 가는 자리는 앞의 길의 끝
  now.desired.positions = {0.9};
  wait("the arm stands at the end of the path", [&] { return context.topics().publish("left_joint_trajectory_controller/state", now), std::abs(heavy.resume()[0] - 0.8) < 1e-6; });
  check(heavy.move(Motion::straight({0.8}, {12.0})).empty(), "a path that is refused late");
  wait("the refusal comes", [&] { return !heavy.trouble().empty(); });
  check(std::abs(heavy.resume()[0] - 0.8) < 1e-6, "the next plan starts at the end of the path before");
  std::puts("ok");
}
