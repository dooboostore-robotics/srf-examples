#pragma once
// "폰으로 팔 움직이기" 화면이 보여 주는 것과 시키는 것 (웹의 front/teleop): 노드 iphone_imu_arm_teleop 이 켜져 있나, 폰마다의 움직임과 사람이 할 것, 켜고 끄기, 민감도 · 최고 빠르기.
//   화면 스레드에서만 부른다. 받은 것과 시킨 것의 답은 tick() 때 들어온다
#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/lifecycle/lifecycle_service_client.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_manipulation/self_collision.hpp"
#include "srf_viz/core/lifetime.hpp"
#include "srf_viz/core/queue_dispatcher.hpp"
#include "srf_viz/core/tone.hpp"
#include "srf_viz/core/worker.hpp"

namespace openarm {

class PhoneTeleopModel {
 public:
  using Clock = std::chrono::steady_clock;
  using Phones = std::map<std::string, std::string>;  // 폰 → 그 폰이 움직이는 팔의 제어기
  static constexpr const char* kNode = "iphone_imu_arm_teleop";
  static constexpr const char* kStatus = "iPhone arm teleop";  // diagnostics 에서 그 노드의 이름

  struct Phone {
    std::string name, controller, side;  // side: left · right
    std::optional<srf_engine::msgs::Imu> imu;  // 끊겼으면 없다
    double hz = 0.0;
    std::optional<srf_engine::msgs::Pose> goal;  // 폰이 손을 두려는 곳. 따라가는 동안만
    srf_manipulation::Pose target;               // 그 팔이 가고 있는 관절값. 비면 안 간다
    std::string turned = "-";  // °, 켠 때부터
    std::string step = "-";    // 사람이 지금 할 것: still · raise · lower · done
    double step_left = 0.0;    // s
    bool waiting = false, blocked = false, slow = false;
    std::string unreachable;   // 폰이 가리키는 데로 못 가는 까닭
  };
  // 사람이 여기서 바꾸는 노드의 파라미터
  struct Dial {
    std::string name;
    double least, most, step;
    const char* unit;
    std::optional<double> value;  // 없으면 노드가 아무 말이 없다
    int sending = 0;              // 노드에 보냈고 답은 아직이다: 노드가 말하는 값은 옛것이다
  };
  struct Said {
    std::string text;
    srf_viz::core::Tone tone = srf_viz::core::Tone::Normal;
  };

  [[nodiscard]] static Phones phones_of(const srf_engine::Json& teleop);  // configs/teleop.yaml

  // node: 팔 멈추기가 쓰는 것과 같은 하나라야 켜지는 중에 멈춰도 멈춘다. 이것보다 오래 산다
  PhoneTeleopModel(srf_engine::Context& context, const Phones& phones, srf_engine::LifecycleServiceClient& node);
  ~PhoneTeleopModel();

  void follow(const std::string& app, const srf_engine::net::AppFilter& to);  // 보는 App (★). 바뀌었으면 앞 App 의 것을 잊는다
  void tick();

  [[nodiscard]] const std::vector<Phone>& phones() const { return phones_; }
  [[nodiscard]] const std::vector<Dial>& dials() const { return dials_; }
  [[nodiscard]] Said state() const;            // 두 팔이 폰을 따라가나
  [[nodiscard]] std::string problem() const;   // 시킨 것이 안 된 까닭, 서 있는 팔과 그 까닭. 빈 글 = 괜찮다
  [[nodiscard]] bool can_start() const { return on_ == false && !starting_ && !app_.empty(); }

  void start();
  void stop();  // 붙은 App 모두의 그 노드를 끈다: 보는 App 이 다른 것이어도 팔은 선다. 언제나 된다
  void set(std::size_t dial, double value);

 private:
  struct Heard {
    int count = 0;  // hz 를 센 뒤로 온 IMU
    Clock::time_point imu{}, goal{}, target{};
  };
  struct Note {
    std::string_view key;
    std::string why;
  };

  template <class T>
  void listen(const std::string& topic, srf_engine::QoS qos, std::function<void(const T&)> take);
  void hear(const srf_engine::msgs::DiagnosticStatus& status);
  void forget();
  // 답은 화면 스레드에서. cut: 화면을 닫으면 답을 안 기다린다
  void ask(srf_viz::core::Worker& lane, bool cut, std::function<std::string()> work, std::function<void(const std::string& problem)> done);

  srf_viz::core::QueueDispatcher screen_;  // 아래의 모두보다 오래 산다
  srf_engine::Context& context_;
  srf_engine::LifecycleServiceClient& teleop_;
  std::vector<Phone> phones_;
  std::vector<Heard> heard_;  // phones_ 와 나란히
  std::vector<Dial> dials_{{"sensitivity", 0.2, 2.0, 0.1, "×", {}, 0}, {"max_speed", 0.1, 0.9, 0.05, " rad/s", {}, 0}};
  std::string app_;
  srf_engine::net::AppFilter to_;
  int seen_ = 0;               // 다른 App 을 볼 때마다
  std::optional<bool> on_;     // 없으면 노드가 아무 말이 없다
  std::optional<bool> was_on_;  // 노드가 마지막으로 말한 것
  std::string why_;            // 꺼진 까닭
  Note note_;
  bool starting_ = false;
  std::atomic<int> stops_{0};  // 멈추기가 늘 이긴다
  std::atomic<bool> closing_{false};
  Clock::time_point said_at_{}, counted_at_ = Clock::now();
  srf_viz::core::Lifetime lifetime_;
  srf_viz::core::Worker start_{1}, stop_{1}, set_{1};  // 멈추기는 다른 답을 기다리지 않는다
  srf_engine::Node node_;
};

}  // namespace openarm
