// 진짜 역할 (truth) ↔ 복제 (twin): 숨긴 값이 새지 않는가, 살아 있는 복제 (맞추기 계산은 srf-twin 의 tests/)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <spawn.h>
#include <sys/inotify.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "fit_json.hpp"
#include "scene.hpp"
#include "sim_robot.hpp"
#include "srf_engine/net/keys.hpp"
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

// 보안을 끈 App 의 app.yaml
srf_engine::AppConfig open_app() {
  const std::string path = (std::filesystem::temp_directory_path() / ("twin_open_" + std::to_string(getpid()) + ".yaml")).string();
  std::ofstream(path) << "network:\n  security: false\n";
  const auto app = srf_engine::AppConfig::load(path);
  std::filesystem::remove(path);
  return app;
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
  std::filesystem::create_directories(root + "/found");
  std::ofstream(root + "/found/fit.json") << "{}";  // 앞에 맞춘 것
  OpenWatch watch(answers);
  const int fitted = run({CALIBRATE_PROGRAM, "--robot", "truth-7", "--arm", root + "/arm.mcap", "--base", root + "/base.mcap", "--out", root + "/found", "--iterations", "1"});
  CHECK(fitted == 0 || fitted == 3);  // 3 = 한 번만 맞춰서 잔차가 크다 (끝까지 돌기는 했다)
  CHECK(std::filesystem::exists(root + "/found/report.txt"));
  CHECK_EQ(fitted == 0, std::filesystem::exists(root + "/found/found.yaml"));  // 실패한 값은 남기지 않는다
  CHECK_EQ(fitted == 0, std::filesystem::exists(root + "/found/fit.json"));
  CHECK_EQ(0, watch.count());
  CHECK_EQ(2, run({CALIBRATE_PROGRAM, "--arm", root + "/arm.mcap", "--base", root + "/base.mcap", "--out", root + "/found"}));  // 어느 로봇인지 없이는 안 잰다
  CHECK_EQ(2, run({CALIBRATE_PROGRAM, "--robot", "truth-7", "--arm", root + "/arm.mcap", "--base", root + "/base.mcap", "--out", root + "/found", "--answers", answers}));
  CHECK_EQ(2, run({CALIBRATE_PROGRAM, "--robot", "truth-7", "--arm", root + "/arm.mcap", "--base", root + "/base.mcap", "--out", root + "/found", "--seed", "7"}));
  CHECK_EQ(0, watch.count());
  CHECK_EQ(0, run({SCORE_PROGRAM, "--answers", answers, "--motion", "base", "--recording", root + "/base.mcap"}));
  CHECK(watch.count() > 0);
  std::filesystem::remove_all(root);
}

// 학습이 읽는 파일: 어느 로봇인지, 왕복 늦음은 합의 폭 그대로 (나뉘는 몫은 따로의 폭에만)
SRF_TEST(fit_json_carries_the_robot_and_the_round_trip) {
  srf_twin::CalibrationSetup setup{};
  setup.parameters = sim::kPhysics, setup.command_delay = sim::kCommandDelay, setup.status_delay = sim::kStatusDelay;
  srf_twin::Fit arm, base;
  arm.free = {sim::kCommandDelay}, arm.sigma = {0.002}, arm.correlation = {{1.0}};
  base.free = {sim::kWheelLeftRatio, sim::kFloorFriction}, base.sigma = {0.004, 0.15}, base.correlation = {{1.0, 0.0}, {0.0, 1.0}};
  for (const auto& p : sim::kPhysics) base.found.push_back(p.typical);
  base.found[sim::kWheelLeftRatio] = 0.97, base.found[sim::kCommandDelay] = 0.04;
  const auto file = srf_engine::Json::parse(twin::fit_json("truth-7", {"/home/someone/arm.mcap", "base.mcap"}, srf_twin::conclude(setup, arm, base, 0, 0, 0, 1)).dump());
  CHECK(file.has_value());
  const auto& fit = (*file)["fit"];
  CHECK_EQ(std::string("truth-7"), (*file)["robot"].as_string());
  CHECK_EQ(std::string("arm.mcap"), (*file)["source"].as_array().at(0).as_string());
  CHECK_EQ(sim::kPhysicsCount + 1, fit.as_object().size());
  CHECK_NEAR(0.97, fit["wheel_left_ratio"]["value"].as_double(), 1e-12);
  CHECK_NEAR(0.004, fit["wheel_left_ratio"]["sigma"].as_double(), 1e-12);
  CHECK(fit["wheel_left_ratio"]["seen"].as_bool());
  CHECK(!fit["floor_friction"]["seen"].as_bool(true));
  CHECK_NEAR(0.055, fit["round_trip_delay"]["value"].as_double(), 1e-12);
  CHECK_NEAR(0.002, fit["round_trip_delay"]["sigma"].as_double(), 1e-12);
  CHECK(fit["round_trip_delay"]["seen"].as_bool());
  CHECK(!fit["command_delay"]["seen"].as_bool(true));
}

// 답 폴더 하나 = 진짜 하나: 다른 씨가 앞의 숨긴 값을 덮어쓰면 그 폴더의 참 자세와 짝이 깨진다
SRF_TEST(truth_keeps_the_answers_of_another_seed) {
  const std::string root = (std::filesystem::temp_directory_path() / ("twin_answers_" + std::to_string(getpid()))).string();
  const auto record = [&](const char* seed, const std::string& file) { return run({TRUTH_PROGRAM, "--seed", seed, "--answers", root, "--motion", "curve", "--record", root + "/" + file}); };
  CHECK_EQ(0, record("7", "curve.mcap"));
  const auto kept = sim::RobotPhysics::load(root + "/physics.yaml").value;
  CHECK_EQ(1, record("8", "other.mcap"));
  CHECK(kept == sim::RobotPhysics::load(root + "/physics.yaml").value);
  CHECK_EQ(1, record("7", "curve.mcap"));  // 녹화는 덮어쓰지 않는다
  CHECK_EQ(0, record("7", "again.mcap"));  // 같은 씨는 다시 찍는다
  // --arm 은 정해진 팔 동작의 녹화만: 토크를 끈 시각을 그 동작에서 가져온다
  CHECK_EQ(1, run({CALIBRATE_PROGRAM, "--robot", "truth-7", "--arm", root + "/curve.mcap", "--base", root + "/curve.mcap", "--out", root + "/found", "--iterations", "1"}));
  CHECK(!std::filesystem::exists(root + "/found/report.txt"));
  std::filesystem::remove_all(root);
}

// 안 시키면 이 PC 만. 밖으로 열면 (--bind) network.security 가 정한다: 켜면 목록 (clients) 의 손님만, 끄면 누구나
SRF_TEST(simulated_robot_opens_outside_only_when_told_and_security_decides_who_attaches) {
  constexpr int kPort = 9391;
  const std::string kOutside = "127.0.0.2";  // 밖의 주소 흉내: 127.0.0.1 에만 연 App 에는 안 닿고, 열어도 이 PC 안에 머문다
  const auto reached = [] {
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in to{};
    to.sin_family = AF_INET, to.sin_port = htons(kPort), to.sin_addr.s_addr = htonl(INADDR_LOOPBACK + 1);
    const bool ok = connect(fd, reinterpret_cast<sockaddr*>(&to), sizeof(to)) == 0;
    close(fd);
    return ok;
  };
  auto options = twin::scene("curve");
  options.network = true, options.port = kPort - 1;
  {
    sim::Simulation closed(options);
    CHECK(!reached());
  }
  CHECK_THROWS_AS(options.follower.open_to("127.evil"), std::invalid_argument);

  const std::string root = (std::filesystem::temp_directory_path() / ("twin_bind_" + std::to_string(getpid()))).string();
  std::filesystem::create_directories(root);
  const auto config = [&](const std::string& name) {  // 자기 열쇠를 가진 App 의 app.yaml
    std::ofstream(root + "/" + name + ".yaml") << "network:\n  security: true\n  key_file: " << name << ".key\n";
    return srf_engine::net::create_key_file(root + "/" + name + ".key");
  };
  const std::string guest = config("guest"), robot = config("app");
  (void)config("other");
  std::ofstream(root + "/app.yaml", std::ios::app) << "  clients:\n    - {name: leader_link, public_key: \"" << guest << "\"}\n";
  options.follower = RobotConfig::load(root + "/app.yaml");
  CHECK_EQ(std::string("127.0.0.1"), options.follower.bind);  // 목록만으로는 밖에 열지 않는다
  options.follower.open_to("0.0.0.0");
  CHECK_EQ(std::string("0.0.0.0"), options.follower.bind);  // 받는 것만 본다: 시험을 돌리는 PC 를 네트워크에 열지 않는다
  options.follower.open_to(kOutside);
  const auto connected = [&](const std::string& key, const srf_engine::AppConfig& own) {
    const auto link = make_leader_link(srf_engine::net::PeerServer(kOutside + ":" + std::to_string(kPort), key), nullptr, own);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    return !link->peer_network()->peers().empty();
  };
  {
    sim::Simulation open(options);
    CHECK(reached());
    CHECK(!connected("", {}));  // 열쇠를 하나도 안 줬다: 보안을 끄고 붙는다
    CHECK(!connected(robot, srf_engine::AppConfig::load(root + "/other.yaml")));
    CHECK(connected(robot, srf_engine::AppConfig::load(root + "/guest.yaml")));
  }
  options.follower.app = open_app();
  {
    sim::Simulation open(options);
    CHECK(connected("", {}));
    CHECK(!connected(robot, srf_engine::AppConfig::load(root + "/guest.yaml")));  // 한쪽만 켬
  }
  {  // 열쇠는 남기고 껐다 (security: false): 시뮬 안의 리더 링크도 끈 채로 붙는다
    std::ofstream(root + "/off.yaml") << "network:\n  security: false\n  key_file: guest.key\n";
    options.leader = options.follower = RobotConfig::load(root + "/off.yaml");
    options.with_leader = true;
    sim::Simulation off(options);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    CHECK_EQ(std::size_t{1}, off.leader().app->context().peer_network()->peers().size());
  }
  std::filesystem::remove_all(root);
}

// 도움말에 있는 --no-camera 를 받는다
SRF_TEST(live_programs_run_without_a_camera) {
  const std::string root = (std::filesystem::temp_directory_path() / ("twin_no_camera_" + std::to_string(getpid()))).string();
  CHECK_EQ(0, run({TRUTH_PROGRAM, "--seed", "7", "--answers", root, "--live", "--headless", "--no-camera", "--duration", "1", "--port", "9393"}));
  CHECK_EQ(0, run({TWIN_PROGRAM, "--found", root + "/physics.yaml", "--server", "127.0.0.1:9393", "--headless", "--no-camera", "--duration", "1", "--port", "9394"}));
  std::filesystem::remove_all(root);
}

// 복제를 세우다 실패하면 까닭을 적고, "다시 시작" 으로 살아난다
SRF_TEST(live_twin_recovers_from_an_error) {
  constexpr int kPort = 9395;
  auto options = twin::scene("curve");
  options.follower_name = "truth", options.room = options.network = true, options.port = kPort - 1, options.status_period = 0.05, options.follower.app = open_app();
  sim::Simulation real(options);
  auto live_options = twin::live_options({.robot = srf_engine::net::PeerServer("127.0.0.1:" + std::to_string(kPort)), .found = {}, .scene = twin::scene("curve"), .config = {}, .port = 0});
  std::atomic<bool> broken{true};
  live_options.spawn = [&broken, spawn = live_options.spawn](bool calibrated, const srf_engine::msgs::Pose2D& start) {
    if (broken) throw std::runtime_error("시험");
    return spawn(calibrated, start);
  };
  srf_twin::LiveTwin live(std::move(live_options));
  real.simulator().start();
  live.start();
  std::this_thread::sleep_for(std::chrono::seconds(4));
  const auto failed = live.state();
  broken = false;
  live.restart();
  std::this_thread::sleep_for(std::chrono::seconds(4));
  const auto again = live.state();
  real.simulator().stop();
  CHECK(!failed.running);
  CHECK_EQ(std::string("멈췄다: 시험"), failed.status);
  CHECK(again.running);
  CHECK(again.behind < 1.0);
}

// 네트워크로 붙은 복제: 진짜의 cmd_vel 로 같이 가고, 맞는 물리값의 복제가 보통 값의 복제보다 가깝다. 진짜에는 아무것도 내지 않는다
SRF_TEST(live_twin_follows_the_real_robot) {
  constexpr int kPort = 9391;
  sim::RobotPhysics hidden;
  hidden[sim::kWheelLeftRatio] = 0.94, hidden[sim::kWheelRightRatio] = 1.04;
  auto options = twin::scene("curve");
  options.follower_physics = hidden, options.follower_name = "truth";
  options.room = options.network = true, options.port = kPort - 1, options.status_period = 0.05, options.follower.app = open_app();
  sim::Simulation real(options);
  int foreign = 0;
  real.follower().app->context().topics().subscribe<srf_engine::msgs::JointState>("arm_joint_command", [&](const srf_engine::msgs::JointState&) { ++foreign; });
  real.simulator().runner().add_listener([&](srf_simulator::World& world) {
    if (world.time() > 4.0 && world.time() < 8.0) real.follower().app->context().topics().publish("cmd_vel", srf_engine::msgs::Twist{{0.15, 0.0, 0.0}, {0.0, 0.0, 0.0}}, srf_engine::QOS_CMD_VEL);
  });
  srf_twin::LiveTwin live(twin::live_options({.robot = srf_engine::net::PeerServer("127.0.0.1:" + std::to_string(kPort)), .found = hidden, .scene = twin::scene("curve"), .config = {}, .port = 0}));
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
