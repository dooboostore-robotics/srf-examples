#pragma once
// 뱀 편대: 누가 몇 번이고, 저마다 지금 어디로 가야 하는가. 통제실이 모든 로봇의 자리를 알고 여기서 다 정한다 (로봇에는 편대 코드가 없다)
//   1번은 널찍한 곳을 돌고 (Patrol), n 번은 앞에서 달리는 로봇이 지나간 길의 간격만큼 뒤로 간다 (Trail)
//   길도 여기서 낸다: 다른 로봇과 보이는 장애물을 비켜 가는 길 위의, 곧장 갈 수 있는 가까운 자리만 준다. 통제실이 꺼지거나 끊기면 로봇은 거기까지만 가고 선다
//   선두가 3 초 넘게 길이 막히면 순서를 다시 정한다 (ExitOrder). 3 초 넘게 들리지 않는 로봇은 줄에서 빠진다
//   선두는 천천히, 늦은 로봇 (복귀 중 · 멀리 떨어짐) 이 있으면 더 천천히 간다. 나머지는 가장 빠르게
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "formation/charger_board.hpp"
#include "formation/driver.hpp"
#include "formation/exit_order.hpp"
#include "formation/line_order.hpp"
#include "formation/patrol.hpp"
#include "formation/robot.hpp"
#include "formation/robot_settings.hpp"
#include "formation/trail.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/util/json.hpp"

namespace snake_formation {

class Formation {
 public:
  using MakeDriver = std::function<std::unique_ptr<Driver>(std::uint64_t app)>;
  struct LeaderSpeed {  // 가장 빠른 속도의 몇 %
    double driving = 70.0, waiting = 40.0;  // waiting: 늦은 로봇이 있을 때
  };

  // folder: chargers.yaml · robots.yaml 을 적는 곳. 못 읽으면 예외
  Formation(const srf_engine::msgs::OccupancyGrid& map, const srf_engine::msgs::MapMarkers& markers, const std::string& folder, MakeDriver make_driver);

  void step(const std::vector<Robot>& robots, double now, LeaderSpeed speed);  // robots: 지금 붙은 로봇 모두. now: 초
  void see(std::uint64_t robot, const srf_engine::msgs::OccupancyGrid& costmap);  // 그 로봇이 보는 장애물 (global_costmap)
  void e_stop(std::uint64_t robot);                                               // 그 로봇의 E-STOP 이 눌렸다

  // 빈 글 = 됐다, 아니면 까닭
  std::string start();  // 모두 준비됐을 때만: 번호가 1 부터 차례로, 처음 자리, 지도
  std::string stop();
  std::string go_home();
  std::string set_number(std::uint64_t robot, int number);  // 0 = 줄에서 뺀다: 미션이 돌면 그 로봇은 서고 뒤가 당겨진다. 다른 번호는 미션이 돌지 않을 때만
  std::string set_gap(std::uint64_t robot, double gap);     // m
  std::string set_home(std::uint64_t robot, const srf_engine::msgs::Pose2D& home);
  std::string charge(std::uint64_t robot);
  std::string take_number(std::uint64_t robot);  // 맨 뒤 번호를 받고 서 있는다
  std::string come_back(std::uint64_t robot);    // 받은 번호로 달린다. 미션이 돌 때만
  std::string go_to(std::uint64_t robot, const srf_engine::msgs::Pose2D& place, std::optional<double> heading = {});  // 사람이 찍은 곳으로 가서 heading 을 보고 선다 (없으면 가던 쪽). 달리던 로봇은 번호를 그대로 갖고 있다
  std::string go_by_itself(std::uint64_t robot);  // 다시 1번은 스스로 고른 곳으로, 나머지는 앞 로봇을 따라간다

  [[nodiscard]] bool knows(const Robot& robot) const;  // 이 로봇의 처음 자리를 이미 찍었다 (통제실을 다시 켜기 전이라도)
  [[nodiscard]] srf_engine::Json status() const;

 private:
  struct Chosen {  // 사람이 찍은 곳
    srf_engine::msgs::Pose2D place;
    std::optional<double> heading;        // 거기서 볼 쪽
    bool there = false;                   // 닿았다: 이제 돌기만 하면 된다
    std::optional<double> blocked_since;  // 가까이 왔는데 길이 막힌 때
  };
  enum class State { Waiting, Formation, Charging, Charged, Homing, Going };  // Going: 미션 밖에서 찍은 곳으로
  struct Member {
    Robot robot;
    bool here = false;  // 지금 붙어 있다
    State state = State::Waiting;
    bool returning = false, late = false, backing = false, turning = false;  // backing: 돌 자리를 내려고 물러나는 중 (goal = 물러날 자리). turning: 제자리에서 도는 중 (goal = 선 자리)
    bool automatic = true;  // 주행 모드. 참 = 목표를 계속 새로 준다, 거짓 = 사람이 찍은 곳까지만 준다. 멈추거나 다시 시작해도 그대로
    double gap = 0.2;
    Trail trail;
    std::optional<srf_engine::msgs::Pose2D> home, place, goal;  // place: 가는 충전소 · 처음 자리. goal: 지금 준 목표
    std::optional<Chosen> chosen;  // 다 됐으면 비운다
    std::vector<srf_engine::msgs::Point> way;  // 가려는 곳까지의 길 (화면)
    double driven_at = 0.0, aside_until = 0.0;  // aside_until: 앞 로봇이 돌 자리를 내주고 서 있는 때까지
    std::optional<srf_engine::msgs::OccupancyGrid> costmap;
    std::string detail;  // 사람에게 하는 말
    std::unique_ptr<Driver> driver;
  };
  static constexpr double kBody = 0.27;   // m: 터틀봇의 앞끝 0.07 + 뒤끝 0.20 (engine 의 footprint)
  static constexpr double kFront = 0.069, kRear = 0.197, kSide = 0.133;  // m: 가운데 (base_footprint) 에서 몸의 끝까지
  static constexpr double kSwing = 0.238;  // m: 제자리에서 돌 때 뒤 모서리가 그리는 원
  static constexpr double kSpare = 0.08;   // m: 돌 때 옆 로봇의 몸까지 남기는 것 (위치추정이 몇 cm 틀린다)
  static constexpr double kTurn = 0.35;    // rad: 이보다 크게 꺾으면 제자리에서 돈다 (controller 의 rotate_to_heading_min_angle)
  static constexpr double kAim = 0.1;     // m: 목표에 다가가면 느려진다. 조금 앞을 겨누어야 달리는 동안 그 간격이 된다
  static constexpr double kJoined = 0.1;  // m: 정한 간격보다 이만큼 먼 안으로 들어오면 복귀가 끝났다
  static constexpr double kReach = 1.2;   // m: 주는 목표까지
  static constexpr double kNear = 0.7;    // m: 선두가 돌 곳에 이만큼 오면 다음 곳을 고른다
  static constexpr double kAside = 5.0;   // s: 자리를 내준 로봇은 그동안 다시 붙지 않는다
  static constexpr double kInstead = 0.7;  // m: 찍은 곳에 무엇이 있으면 이 안의 가장 가까운 곳에 선다
  static constexpr double kDock = 0.6;    // m: 충전소에는 이만큼 앞에서부터 똑바로 들어간다

  // 모두 mutex_ 를 쥐고 부른다
  Member* member(std::uint64_t robot);  // 붙어 있는 로봇만
  [[nodiscard]] std::vector<std::pair<std::uint64_t, const Member*>> here() const;  // 붙어 있는 로봇, 이름 차례
  void meet(const std::vector<Robot>& robots);
  void lead(std::uint64_t robot, Member& leader);
  void go_to_chosen(std::uint64_t robot, Member& member);
  [[nodiscard]] bool reached(std::uint64_t robot, Member& member);  // 찍은 곳에 닿았다. 그 자리에 무엇이 있으면 갈 수 있는 가장 가까운 곳
  void follow(std::uint64_t robot, Member& follower);
  void travel(std::uint64_t robot, Member& member);  // 충전소 · 처음 자리로
  bool toward(std::uint64_t robot, Member& member, const srf_engine::msgs::Pose2D& to, const std::vector<srf_engine::msgs::Pose2D>& others, double near = 0.3);  // to 의 near (m) 안까지. 거짓 = 길이 없다 (서 있는다)
  bool back_up(std::uint64_t robot, Member& member, double distance);  // 뒤가 막혔으면 거짓. 막은 것이 줄의 더 뒤 로봇이면 그 로봇부터 물러나게 한다
  [[nodiscard]] std::vector<srf_engine::msgs::Pose2D> others(std::uint64_t robot, std::uint64_t but = 0) const;  // 붙어 있는 다른 로봇의 자리
  [[nodiscard]] double room(std::uint64_t robot, const srf_engine::msgs::Pose2D& at) const;  // 가운데에서 가장 가까운 다른 로봇의 몸까지 (m)
  [[nodiscard]] static double to_body(const srf_engine::msgs::Pose2D& at, const srf_engine::msgs::Pose2D& body);  // body 에 선 로봇의 몸까지 (m)
  [[nodiscard]] static bool turns(const srf_engine::msgs::Pose2D& at, const srf_engine::msgs::Pose2D& to);  // 가려면 먼저 제자리에서 돌아야 한다
  void reorder();
  void drive(Member& member, const srf_engine::msgs::Pose2D& to);
  void halt(Member& member);
  void stand(Member& member, const char* why);
  [[nodiscard]] bool driving(std::uint64_t robot) const;
  [[nodiscard]] bool running() const;
  [[nodiscard]] bool somebody_late() const;
  [[nodiscard]] std::string blocked() const;  // 시작할 수 없는 까닭
  [[nodiscard]] static double spacing(const Member& member) { return member.gap + kBody; }  // 앞 로봇과 나의 가운데 (base_footprint) 사이

  const MakeDriver make_driver_;
  mutable std::mutex mutex_;  // 아래 모두
  ChargerBoard chargers_;
  RobotSettings settings_;
  LineOrder order_;
  Patrol patrol_;
  FreeSpace floor_;
  ExitOrder exits_;
  std::map<std::uint64_t, Member> members_;  // shortcut: 떠난 로봇도 남는다 (켤 때마다 새 id, 스레드 하나씩), 며칠씩 켜 두며 로봇을 수백 번 켤 때는 지운다
  std::uint64_t leader_ = 0;
  std::optional<double> blocked_since_;
  double looked_at_ = 0.0;  // 선두가 갈 곳을 마지막으로 찾은 때
  double now_ = 0.0;
  std::string note_;  // 순서를 다시 정했다는 말. 다음 시작 · 중지까지
};

}  // namespace snake_formation
