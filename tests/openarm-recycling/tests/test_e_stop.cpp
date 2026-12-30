// 줄 전체에서: E-STOP 을 풀어도 팔이 저절로 가지 않는다 (서 있을 때 눌렸다 바로 풀려도, 가는 중에도), 한 팔의 오류는 다른 팔을 세우지 않는다
//   팔의 모델이 있어야 돈다: test_e_stop artifacts/app.yaml configs/worlds/line.yaml. 실시간으로 2 분쯤
#include <QGuiApplication>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "belt_line.hpp"
#include "obstacle_map.hpp"
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "srf_engine/math.hpp"

using namespace openarm_recycling;
using srf_engine::msgs::String;
using srf_engine::msgs::TriggerResponse;

namespace {
void check(bool ok, const std::string& what) {
  std::printf("%s: %s\n", ok ? "ok" : "failed", what.c_str()), std::fflush(stdout);
  if (!ok) std::_Exit(1);  // 줄의 스레드들이 돌고 있다
}

void rest(double seconds) { std::this_thread::sleep_for(std::chrono::duration<double>(seconds)); }

// 로봇의 App 에 붙어 E-STOP 을 누르고 푸는 사람. 두 팔이 얼마나 움직였는지도 본다
class Person {
 public:
  explicit Person(srf_engine::Context& context) : context_(context) {
    press_ = context.topics().subscribe<String>(opencr_srf::E_STOP_PRESS_TOPIC_NAME, [this](const String& press) { const std::lock_guard lock(mutex_); name_ = press.data; }, srf_engine::QOS_LATCHED);
    joints_ = context.topics().subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& state) {
      const std::lock_guard lock(mutex_);
      for (std::size_t j = 0; j < state.name.size(); ++j) {
        if (state.name[j].find("finger") != std::string::npos) continue;
        const auto from = from_.emplace(state.name[j], state.position[j]).first->second;
        moved_ = std::max(moved_, std::abs(state.position[j] - from));
      }
    });
  }
  void press() { check(call(opencr_srf::E_STOP_TRIGGER_SERVICE_NAME, srf_engine::hardware::to_number(srf_engine::hardware::EStop::HoldTorque)).success, "the E-STOP takes the press"); }
  void release() {
    TriggerResponse answer;
    for (int i = 0; i < 100 && !answer.success; ++i) {
      if (i > 0) rest(0.05);
      std::unique_lock lock(mutex_);
      const auto name = name_;
      lock.unlock();
      answer = call(opencr_srf::E_STOP_RESET_SERVICE_NAME, name);
    }
    check(answer.success, "the E-STOP is released: " + answer.message);
  }
  void watch() { const std::lock_guard lock(mutex_); from_.clear(), moved_ = 0.0; }  // 여기서부터 잰다
  double moved() { const std::lock_guard lock(mutex_); return moved_; }  // rad: 가장 많이 간 관절

 private:
  TriggerResponse call(const char* service, const std::string& what) { return context_.services().call<String, TriggerResponse>(service, String{what}); }

  srf_engine::Context& context_;
  std::mutex mutex_;
  std::string name_;
  std::map<std::string, double> from_;
  double moved_ = 0.0;
  srf_engine::Subscription<String> press_;
  srf_engine::Subscription<srf_engine::msgs::JointState> joints_;
};

class BrokenSource : public ItemSource {
 public:
  [[nodiscard]] std::vector<BeltItem> items() const override { throw std::runtime_error("the items are gone"); }
};
}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) return std::fprintf(stderr, "usage: test_e_stop artifacts/app.yaml configs/worlds/line.yaml\n"), 2;
  qputenv("QT_QPA_PLATFORM", "offscreen");
  const QGuiApplication application(argc, argv);  // 물건의 겉그림의 글꼴
  constexpr double kStill = 0.05, kGoes = 0.3;  // rad
  const auto config = srf_engine::AppConfig::load(std::filesystem::absolute(argv[1]).string());
  BeltLineOptions options;
  options.world_file = argv[2], options.port = 9790;
  BeltLine line(config, options);
  line.pick();
  Person first(line.robots().at(0)->context()), second(line.robots().at(1)->context());

  // 둘째 로봇의 왼팔에 하나 더: 물건을 묻자마자 던진다
  auto& robot = *line.robots()[1];
  const auto& at = robot.body().pose;
  std::map<std::string, double> gains;
  for (const auto& [joint, angle] : robot.body().joint_positions()) gains[joint] = 100.0;
  BrokenSource nothing;
  RobotPicker broken(robot.context(), openarm_srf::ArmsConfig::load(config), line.check(), srf_engine::msgs::Transform{{at.x, at.y, robot.body().z}, srf_engine::math::from_yaw(at.theta)}, obstacle_map(line.world(), at), robot.body().joint_positions(), line.belt(), {{"left", {}}}, nothing, gains, PickStyle::named("bold"), {});
  broken.start();

  line.start();
  rest(1.0);
  first.press(), first.release();  // 아직 아무 물건도 안 와서 서 있다
  rest(1.0);
  first.watch(), second.watch();
  for (int i = 0; i < 90 && second.moved() < kGoes; ++i) rest(1.0);
  check(second.moved() > kGoes, "the robot that nobody stopped picks, also after an error in one more picker of its arm");
  rest(20.0);
  check(first.moved() < kStill, "a robot whose E-STOP was pressed and released while it stood does not start by itself");

  for (second.watch(); second.moved() < kGoes;) rest(0.01);  // 가는 중에
  second.press();
  rest(1.0);
  second.watch();
  second.release();
  rest(30.0);
  check(second.moved() < kStill, "a robot that was stopped on its way does not go on by itself");

  broken.stop();
  check(broken.arm(0).stopped() == 1, "an error ends its own arm");
  line.stop();
  for (const auto& picker : line.pickers())
    for (std::size_t i = 0; i < picker->arms(); ++i) check(picker->arm(i).stopped() == 1, picker->arm(i).name() + " has ended");
}
