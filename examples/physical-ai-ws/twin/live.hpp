#pragma once
// 살아 있는 복제: 진짜 로봇 (또는 진짜 역할) 의 App 에 붙어 받기만 하면서, 같은 명령을 복제 둘 (맞추기 전 · 후) 에 넣고 차이를 잰다.
//   복제는 진짜의 joint_states 에 적힌 시각까지만 걷는다 — 네트워크가 늦거나 배속이 달라도 차이가 되지 않는다
#include <array>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "fingertip.hpp"
#include "scan_match.hpp"
#include "simulation.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/topic.hpp"

namespace physical_ai::twin {

struct LiveOptions {
  srf_engine::net::PeerServer robot;  // 진짜의 App
  sim::RobotPhysics found;            // 맞춘 물리값
  sim::SimulationOptions scene;       // 복제가 사는 판 (scene.hpp)
  RobotConfig config;                 // 복제 App 의 설정 (viz 서버)
  bool camera = true;                 // 복제 (맞춘 뒤) 의 손목 D435
  int port = 0;                       // 복제 (맞춘 뒤) 의 App 을 여는 포트. 0 = 안 연다
};

// 한 복제와 진짜의 차이. 최근 window 초
struct Difference {
  double joint = 0.0;           // rad, joint1–4 RMS
  double tip = 0.0;             // m, 손끝 중앙값
  double wheel = 0.0;           // rad, 붙은 뒤로 돈 각의 차이 (지금, 큰 쪽)
  double body = 0.0, yaw = 0.0;  // m · rad, 스캔으로 잰 몸 자리와의 차이 (지금)
};

struct LiveState {
  std::string status;                   // 사람이 읽는 한 줄
  bool running = false;                 // 차이가 뜻이 있다
  double time = 0.0;                    // 진짜의 시각
  double behind = 0.0;                  // s, 복제가 뒤처진 몫
  Difference before, after;
};

enum class Shown { After, Before, Mirror };  // 화면에: 맞춘 복제 · 안 맞춘 복제 · 잰 값 그대로 (거울)

class LiveTwin {
 public:
  static constexpr double kWindow = 10.0;
  explicit LiveTwin(LiveOptions options);
  ~LiveTwin();
  LiveTwin(const LiveTwin&) = delete;
  LiveTwin& operator=(const LiveTwin&) = delete;

  [[nodiscard]] LiveState state() const;
  void restart();  // 복제 둘을 진짜의 지금 자리 · 자세에서 다시 시작한다
  void show(Shown shown);
  // 그릴 것이 새로 생길 때마다 (복제 스레드, 60 Hz 까지)
  std::function<void(std::vector<srf_simulator::render::Instance>, std::shared_ptr<const srf_simulator::SimulatorSnapshot>)> draw;
  void start();  // draw 를 넣은 뒤에

 private:
  struct Copy;
  struct Event {
    std::optional<srf_engine::msgs::JointState> joints, arm;
    std::optional<srf_engine::msgs::Twist> base;
    std::optional<bool> torque;
    std::optional<srf_engine::msgs::LaserScan> scan;
  };
  void push(Event event);
  void loop();
  void handle(const Event& event);
  void rebuild();
  void compare(const srf_engine::msgs::JointState& joints);
  void redraw();

  LiveOptions options_;
  Fingertip fingertip_;
  std::unique_ptr<srf_engine::Context> link_;
  mutable std::mutex mutex_;  // queue_ · state_ · 아래 셋
  std::condition_variable wake_;
  std::deque<Event> queue_;
  LiveState state_;
  Shown shown_ = Shown::After;
  bool restart_ = false, stop_ = false;

  // 복제 스레드만
  std::unique_ptr<Copy> before_, after_;
  std::optional<ScanMatcher> matcher_;
  sim::Track<srf_engine::msgs::LaserScan> first_scans_;
  srf_engine::msgs::Pose2D measured_;  // 붙은 자리에서 본 몸 (스캔)
  std::optional<srf_engine::msgs::JointState> joints_, arm_, compared_;
  bool torque_ = true;
  double now_ = 0.0, next_draw_ = 0.0;
  std::thread thread_;
};

}  // namespace physical_ai::twin
