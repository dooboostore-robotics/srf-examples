// 진짜 역할 (truth) ↔ 복제 (twin): 숨긴 값이 새지 않는가, 맞추기 계산, 살아 있는 복제
#include <spawn.h>
#include <sys/inotify.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>

#include "fit.hpp"
#include "live.hpp"
#include "scene.hpp"
#include "test_framework.hpp"

using namespace physical_ai;

namespace {
int run(std::vector<std::string> words) {
  std::vector<char*> argv;
  for (auto& word : words) argv.push_back(word.data());
  argv.push_back(nullptr);
  pid_t pid = 0;
  if (posix_spawn(&pid, argv[0], nullptr, nullptr, argv.data(), environ) != 0) return -1;
  int status = 0;
  waitpid(pid, &status, 0);
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

// 폴더 안의 무엇이든 여는 것을 센다
class OpenWatch {
 public:
  explicit OpenWatch(const std::string& folder) : fd_(inotify_init1(IN_NONBLOCK)) {
    CHECK(fd_ >= 0 && inotify_add_watch(fd_, folder.c_str(), IN_OPEN | IN_ACCESS) >= 0);
  }
  ~OpenWatch() { close(fd_); }
  int count() {
    alignas(inotify_event) char buffer[4096];
    int n = 0;
    for (ssize_t size; (size = read(fd_, buffer, sizeof(buffer))) > 0;)
      for (ssize_t at = 0; at < size; at += static_cast<ssize_t>(sizeof(inotify_event) + reinterpret_cast<inotify_event*>(buffer + at)->len)) ++n;
    return n;
  }

 private:
  int fd_;
};
}  // namespace

// 맞추는 프로그램은 숨긴 값 (정답 폴더) 을 열지 않고, 씨 · 정답의 인자도 없다. 채점은 연다 (감시가 듣는지 보는 대조)
SRF_TEST(calibration_never_opens_the_answers) {
  const std::string root = (std::filesystem::temp_directory_path() / ("twin_isolation_" + std::to_string(getpid()))).string(), answers = root + "/answers";
  std::filesystem::create_directories(root);
  for (const std::string motion : {"arm", "base"}) CHECK_EQ(0, run({TRUTH_PROGRAM, "--seed", "7", "--answers", answers, "--motion", motion, "--record", root + "/" + motion + ".mcap"}));
  CHECK(std::filesystem::exists(answers + "/physics.yaml"));
  OpenWatch watch(answers);
  const int fitted = run({CALIBRATE_PROGRAM, "--arm", root + "/arm.mcap", "--base", root + "/base.mcap", "--out", root + "/found", "--iterations", "1"});
  CHECK(fitted == 0 || fitted == 3);  // 3 = 한 번만 맞춰서 잔차가 크다 (끝까지 돌기는 했다)
  CHECK(std::filesystem::exists(root + "/found/report.txt"));
  CHECK_EQ(fitted == 0, std::filesystem::exists(root + "/found/found.yaml"));  // 실패한 값은 남기지 않는다
  CHECK_EQ(0, watch.count());
  CHECK_EQ(2, run({CALIBRATE_PROGRAM, "--arm", root + "/arm.mcap", "--base", root + "/base.mcap", "--out", root + "/found", "--answers", answers}));
  CHECK_EQ(2, run({CALIBRATE_PROGRAM, "--arm", root + "/arm.mcap", "--base", root + "/base.mcap", "--out", root + "/found", "--seed", "7"}));
  CHECK_EQ(0, watch.count());
  CHECK_EQ(0, run({SCORE_PROGRAM, "--answers", answers, "--motion", "base", "--recording", root + "/base.mcap"}));
  CHECK(watch.count() > 0);
  std::filesystem::remove_all(root);
}

// 잔차에 나타나는 값은 찾고, 안 나타나는 값은 보통 값 · 보통 폭 그대로 남는다 ("가릴 수 없음")
SRF_TEST(fit_finds_what_the_residuals_show) {
  sim::RobotPhysics hidden;
  hidden[sim::kGain1] += 5.0, hidden[sim::kZero1] = 0.01;
  const auto residuals = [&](const sim::RobotPhysics& p) {
    std::vector<double> out;
    for (int i = 0; i < 4000; ++i) out.push_back((p[sim::kGain1] - hidden[sim::kGain1]) * std::sin(0.01 * i) + (p[sim::kZero1] - hidden[sim::kZero1]) * 1e3 * std::cos(0.013 * i));
    return out;
  };
  const auto fit = twin::fit({}, {sim::kGain1, sim::kZero1, sim::kGripForce}, residuals, 2, 0.1, 16);
  CHECK_NEAR(hidden[sim::kGain1], fit.found[sim::kGain1], 0.1);
  CHECK_NEAR(hidden[sim::kZero1], fit.found[sim::kZero1], 2e-4);
  CHECK(fit.sigma[0] < 0.5 * sim::kPhysics[sim::kGain1].spread);
  CHECK_NEAR(sim::kPhysics[sim::kGripForce].typical, fit.found[sim::kGripForce], 1e-6);
  CHECK_NEAR(sim::kPhysics[sim::kGripForce].spread, fit.sigma[2], 1e-6);
}

// 네트워크로 붙은 복제: 진짜의 cmd_vel 로 같이 가고, 맞는 물리값의 복제가 보통 값의 복제보다 가깝다. 진짜에는 아무것도 내지 않는다
SRF_TEST(live_twin_follows_the_real_robot) {
  constexpr int kPort = 9391;
  sim::RobotPhysics hidden;
  hidden[sim::kWheelLeftRatio] = 0.94, hidden[sim::kWheelRightRatio] = 1.04;
  auto options = twin::scene("curve");
  options.follower_physics = hidden, options.follower_name = "truth";
  options.room = options.network = true, options.port = kPort - 1, options.status_period = 0.05;
  sim::Simulation real(options);
  int foreign = 0;
  real.follower().app->context().topics().subscribe<srf_engine::msgs::JointState>("arm_joint_command", [&](const srf_engine::msgs::JointState&) { ++foreign; });
  real.simulator().runner().add_listener([&](srf_simulator::World& world) {
    if (world.time() > 4.0 && world.time() < 8.0) real.follower().app->context().topics().publish("cmd_vel", srf_engine::msgs::Twist{{0.15, 0.0, 0.0}, {0.0, 0.0, 0.0}}, srf_engine::QOS_CMD_VEL);
  });
  twin::LiveTwin live({.robot = srf_engine::net::PeerServer("127.0.0.1:" + std::to_string(kPort)), .found = hidden, .scene = twin::scene("curve"), .config = {}, .port = 0});
  real.simulator().start();
  live.start();
  std::this_thread::sleep_for(std::chrono::seconds(10));
  const auto state = live.state();
  live.restart();  // 진짜의 지금 자리에서 다시: 쌓인 차이가 사라진다
  std::this_thread::sleep_for(std::chrono::seconds(3));
  const auto again = live.state();
  real.simulator().stop();
  CHECK(again.running);
  CHECK(again.before.body < 0.01);
  CHECK(state.running);
  CHECK(state.behind < 1.0);
  CHECK(state.before.body > 0.02);
  CHECK(state.after.body < 0.01);
  CHECK(state.after.joint < 0.5 * sim::kDeg);
  CHECK_EQ(0, foreign);
}
