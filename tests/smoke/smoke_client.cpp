// 떠 있는 앱에 붙어 진짜 일 하나를 시키고 결과를 한 줄로 적는다 (0 = 됐다). run-smoke.sh 가 부른다.
//   smoke_client drive --x X --y Y   navigate_to_pose 로 지도의 그 자리까지 (0.3 m 넘게 떨어진 곳). 도착 = 액션 성공 + TF 로 잰 자리
//   smoke_client plan                move_action 을 plan_only 로 (지금 손끝에서 2 cm 위)
//   smoke_client save --name N       지도에 벽이 있나 보고 map_catalog/save_map
//   smoke_client moved --topic T --distance M   PoseStamped 토픽의 로봇이 처음 자리에서 M 만큼 떠났나
//   멈춤 (셋 다 1 초 안에 서서 3 초까지 그대로):
//   smoke_client cancel --x X --y Y  그 자리로 가는 도중에 주행 goal 을 취소한다
//   smoke_client silence             cmd_vel 을 보내던 다른 프로세스가 0 을 안 보내고 말이 없어진다
//   smoke_client arm_stop            MoveIt 이 팔을 움직이는 도중에 arm/stop 만 부른다
//   --server HOST:PORT 로 붙거나, --listen PORT 로 로봇이 붙어 오기를 기다린다 (viz 서버 자리).  --seconds N: 기다리는 끝
#include <signal.h>
#ifdef __linux__
#include <sys/prctl.h>
#endif
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <any>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "srf_engine/action.hpp"
#include "srf_engine/app.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/args.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_map/map_srv.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace {
using namespace srf_engine;
using Clock = std::chrono::steady_clock;

Clock::time_point deadline;
double left() { return std::max(0.0, std::chrono::duration<double>(deadline - Clock::now()).count()); }
bool until(const std::function<bool()>& done) {
  while (!done()) {
    if (left() <= 0.0) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return true;
}
int fail(const std::string& why) { return std::printf("%s\n", why.c_str()), 1; }

const char* name(GoalStatus status) {
  return status == GoalStatus::Succeeded ? "성공" : status == GoalStatus::Accepted ? "시간이 다 됐다" : status == GoalStatus::Rejected ? "거절" : status == GoalStatus::Canceled ? "취소" : status == GoalStatus::Aborted ? "중단" : "끊김";
}

// 서버가 아직 안 떴으면 기다린다. 끝내 없으면 빈 것과 까닭
template <class Goal, class Feedback, class Result>
auto send(ActionClient<Goal, Feedback, Result>& client, const Goal& goal, std::string& error) {
  std::shared_ptr<ClientGoalHandle<Goal, Feedback, Result>> handle;
  until([&] {
    try {
      handle = client.send_goal(goal);
    } catch (const std::exception& e) {
      error = client.name() + " 서버가 없다 (" + e.what() + ")";
    }
    return handle != nullptr;
  });
  return handle;
}

// 액션 하나를 끝까지. 실패의 까닭 ("" = 됐다)
template <class Goal, class Feedback, class Result>
std::string act(Context& context, const std::string& action, const Goal& goal, Result& out) {
  ActionClient<Goal, Feedback, Result> client(context, action);
  std::string error;
  const auto handle = send(client, goal, error);
  if (!handle) return error;
  const auto result = handle->result(left());
  if (result.status != GoalStatus::Succeeded) return action + ": " + name(result.status);
  const auto* value = std::any_cast<Result>(&result.result);
  if (value == nullptr) return action + ": 결과가 비었다";
  if (value->error_code != Result::NONE) return action + ": 오류 " + std::to_string(value->error_code) + " " + value->error_msg;
  out = *value;
  return {};
}

class Client final : public Node {
 public:
  struct Odom {
    Clock::time_point when;
    double stamp = 0.0;  // 로봇의 시각: 시뮬이 느려져도 1 초는 로봇의 1 초다
    double linear = 0.0, angular = 0.0;
    [[nodiscard]] bool moving() const { return linear > 0.01 || angular > 0.05; }
  };
  struct Joints {
    Clock::time_point when;
    double stamp = 0.0;
    std::array<double, 4> at{};
  };
  Client(Context& context, const std::string& pose_topic) : Node(context, "smoke_client"), listener_(buffer_, *this) {
    subscribe<msgs::OccupancyGrid>("map", [this](const msgs::OccupancyGrid& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      walls_ = std::count_if(m.data.begin(), m.data.end(), [](auto cell) { return cell > 50; });
    }, QOS_LATCHED);
    subscribe<msgs::Odometry>("odom", [this](const msgs::Odometry& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto& v = m.twist.twist;
      odom_ = {Clock::now(), m.header.stamp, std::hypot(v.linear.x, v.linear.y), std::abs(v.angular.z)};
    }, QOS_SENSOR_DATA);
    subscribe<msgs::JointState>("joint_states", [this](const msgs::JointState& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      Joints joints{Clock::now(), m.header.stamp, {}};
      for (std::size_t i = 0; i < joints.at.size(); ++i) {
        const auto it = std::find(m.name.begin(), m.name.end(), "joint" + std::to_string(i + 1));
        if (it == m.name.end() || m.position.size() != m.name.size()) return;
        joints.at[i] = m.position[static_cast<std::size_t>(it - m.name.begin())];
      }
      joints_ = joints;
    }, QOS_SENSOR_DATA);
    if (!pose_topic.empty())
      subscribe<msgs::PoseStamped>(pose_topic, [this](const msgs::PoseStamped& m) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto& p = m.pose.position;
        if (!first_) first_ = p;
        away_ = std::hypot(p.x - first_->x, p.y - first_->y);
      });
  }
  ~Client() override { shutdown(); }
  std::optional<msgs::Transform> at(const std::string& frame, const std::string& link) {
    try {
      return buffer_.lookup_transform(frame, link).transform;
    } catch (const std::exception&) {
      return std::nullopt;
    }
  }
  std::optional<msgs::Vector3> at() {
    const auto body = at("map", "base_footprint");
    return body ? std::optional(body->translation) : std::nullopt;
  }
  long walls() { return std::lock_guard<std::mutex>(mutex_), walls_; }
  double away() { return std::lock_guard<std::mutex>(mutex_), first_ ? away_ : -1.0; }
  // 0.5 초 안에 온 것만: 토픽이 끊긴 것을 멈춘 것으로 읽지 않게
  std::optional<Odom> odom() { return std::lock_guard<std::mutex>(mutex_), fresh(odom_); }
  std::optional<Joints> joints() { return std::lock_guard<std::mutex>(mutex_), fresh(joints_); }

 private:
  template <class T>
  static std::optional<T> fresh(const std::optional<T>& last) {
    return last && Clock::now() - last->when < std::chrono::milliseconds(500) ? last : std::nullopt;
  }
  std::optional<Odom> odom_;
  std::optional<Joints> joints_;
  std::mutex mutex_;
  long walls_ = 0;
  std::optional<msgs::Point> first_;
  double away_ = 0.0;
  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
};

// from (로봇의 시각) 부터 1 초 안에 바퀴가 서고 3 초까지 그대로인가. 까닭 ("" = 됐다), text 에 잰 것
std::string wheels_stop(Client& client, double from, std::string& text) {
  double last = 0.0;
  for (double t = 0.0; t < 3.0; std::this_thread::sleep_for(std::chrono::milliseconds(20))) {
    const auto odom = client.odom();
    if (!odom || left() <= 0.0) return "odom 이 끊겨 섰는지 모른다";
    t = odom->stamp - from;
    if (odom->moving()) last = t;
  }
  char line[64];
  if (last > 2.9) std::snprintf(line, sizeof line, "3 초 뒤에도 움직인다");
  else std::snprintf(line, sizeof line, "%.2f 초 만에 섬", last);
  text = line;
  return last <= 1.0 ? "" : "1 초 안에 안 섰다";
}

// 지금 자리 (from) 에서 (x, y) 로 가는 goal. 까닭 ("" = 됐다)
std::string aim(Client& client, double x, double y, std::optional<msgs::Vector3>& from, srf_nav::NavigateToPoseGoal& goal) {
  if (!until([&] { return client.walls() > 0 && (from = client.at()); })) return client.walls() > 0 ? "주행: map → base_footprint TF 가 안 온다" : "주행: 지도가 안 온다";
  if (std::hypot(x - from->x, y - from->y) < 0.3) return "주행: 목표가 지금 자리와 너무 가깝다 (시험이 틀렸다)";
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position = {x, y, 0.0};
  goal.pose.pose.orientation = math::from_yaw(std::atan2(y - from->y, x - from->x));
  return {};
}

int drive(Client& client, double x, double y) {
  std::optional<msgs::Vector3> from;
  srf_nav::NavigateToPoseGoal goal;
  if (const auto why = aim(client, x, y, from, goal); !why.empty()) return fail(why);
  srf_nav::NavigateToPoseResult result;
  const std::string error = act<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback>(client.context(), srf_nav::NAVIGATE_TO_POSE_ACTION, goal, result);
  const auto to = client.at();
  const double moved = to ? std::hypot(to->x - from->x, to->y - from->y) : 0.0, off = to ? std::hypot(to->x - x, to->y - y) : -1.0;
  char text[160];
  std::snprintf(text, sizeof text, "주행 %.2f m, 목표와 %.2f m", moved, off);
  if (!error.empty()) return fail(error + " (" + text + ")");
  if (!to || moved < 0.2 || off > 0.35) return fail(std::string("주행: 성공이라는데 안 갔다 (") + text + ")");  // 목표 허용 오차 0.20 m + SLAM 이 고친 몫
  return std::printf("%s\n", text), 0;
}

int cancel(Client& client, double x, double y) {
  std::optional<msgs::Vector3> from;
  srf_nav::NavigateToPoseGoal goal;
  std::string error, text;
  if (const auto why = aim(client, x, y, from, goal); !why.empty()) return fail(why);
  ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> action(client.context(), srf_nav::NAVIGATE_TO_POSE_ACTION);
  const auto handle = send(action, goal, error);
  if (!handle) return fail("취소: " + error);
  until([&] {
    const auto odom = client.odom();
    return handle->status() != GoalStatus::Accepted || (odom && (odom->linear > 0.05 || odom->angular > 0.2));
  });
  const auto odom = client.odom();
  if (handle->status() != GoalStatus::Accepted || !odom || !odom->moving()) return fail(std::string("취소: 달리는 중이 아니라 못 쟀다 (") + name(handle->status()) + ")");
  if (!handle->cancel()) return fail("취소: 안 받아 준다");
  error = wheels_stop(client, odom->stamp, text);
  const auto end = handle->result(0.0).status;
  if (!error.empty()) return fail("취소: " + error + " (" + text + ")");
  if (end == GoalStatus::Succeeded) return fail("취소: 취소한 goal 이 성공이라 한다");
  return std::printf("취소 %s\n", text.c_str()), 0;
}

// 다른 프로세스가 cmd_vel 로 제자리에서 돌리다가 (벽에 안 닿는다) 말이 없어진다. SIGSTOP 이라 연결은 열린 채다: Wi-Fi 가 끊긴 것과 같고, 앱이 알아챌 것은 시간뿐이다
int silence(Client& client, pid_t sender) {
  std::string text;
  std::optional<Client::Odom> odom;
  if (!until([&] { return (odom = client.odom()) && odom->angular > 0.3; })) return fail("cmd_vel: 보내도 안 움직인다");
  ::kill(sender, SIGSTOP);
  const auto error = wheels_stop(client, odom->stamp, text);
  return error.empty() ? (std::printf("cmd_vel 끊김 %s\n", text.c_str()), 0) : fail("cmd_vel 끊김: " + error + " (" + text + ")");
}
[[noreturn]] void push(const std::string& robot) {  // silence 의 보내는 쪽
#ifdef __linux__
  ::prctl(PR_SET_PDEATHSIG, SIGKILL);  // 멈춰 둔 채 부모가 죽어도 안 남게
#endif
  net::PeerNetworkOptions network;
  network.name = "smoke_push";
  network.security = false;
  network.servers = {robot};
  App app([](Context&) { return std::vector<std::unique_ptr<Node>>(); }, network);
  msgs::Twist twist;
  twist.angular.z = 0.6;
  for (; left() > 0.0; std::this_thread::sleep_for(std::chrono::milliseconds(50))) app.context().topics().publish("cmd_vel", twist, QOS_CMD_VEL);
  std::_Exit(0);
}

// 앱의 화면이 먼저 내는 trajectory_execution_event 는 일부러 안 낸다: arm/stop 하나로 서야 한다
int arm_stop(Client& client) {
  using Goal = srf_manipulation::MoveGroupGoal;
  using Feedback = srf_manipulation::MoveGroupFeedback;
  using Result = srf_manipulation::MoveGroupResult;
  Goal goal;
  Result done;
  goal.preset = "stow";  // 앱이 늘 오가는 두 자세: 아무 관절이나 돌리면 제 몸에 걸려 서고, 그것이 멈춤으로 보인다
  if (const auto error = act<Goal, Feedback>(client.context(), srf_manipulation::MOVE_ACTION, goal, done); !error.empty()) return fail("arm/stop: 수납 자세로 못 갔다: " + error);
  const auto begin = client.joints();
  if (!begin) return fail("arm/stop: joint_states 에 joint1~4 가 안 온다");
  const auto apart = [](const Client::Joints& a, const Client::Joints& b) {
    double most = 0.0;
    for (std::size_t i = 0; i < a.at.size(); ++i) most = std::max(most, std::abs(a.at[i] - b.at[i]));
    return most;
  };
  goal.preset = "cruise";  // 가장 많이 도는 관절이 1.6 rad
  goal.speed = 0.5;
  std::string error;
  ActionClient<Goal, Feedback, Result> action(client.context(), srf_manipulation::MOVE_ACTION);
  const auto handle = send(action, goal, error);
  if (!handle) return fail("arm/stop: " + error);
  std::optional<Client::Joints> now;
  until([&] { return handle->status() != GoalStatus::Accepted || ((now = client.joints()) && apart(*now, *begin) > 0.2); });
  if (handle->status() != GoalStatus::Accepted || !now || apart(*now, *begin) < 0.2 || apart(*now, *begin) > 0.8) {
    const auto end = handle->result(0.0);
    const auto* value = std::any_cast<Result>(&end.result);
    return fail(std::string("arm/stop: 팔이 움직이는 중이 아니라 못 쟀다 (") + name(end.status) + (value ? " " + value->error_msg : "") + ")");
  }
  const auto response = client.context().services().call<msgs::TriggerRequest, msgs::TriggerResponse>("arm/stop", {});
  if (!response.success) return fail("arm/stop: 안 됐다고 한다 " + response.message);
  std::optional<Client::Joints> held;  // 1 초 뒤의 자세
  double off = 0.0;
  for (double t = 0.0; t < 4.0; std::this_thread::sleep_for(std::chrono::milliseconds(20))) {
    const auto joints = client.joints();
    if (!joints || left() <= 0.0) return fail("arm/stop: joint_states 가 끊겨 섰는지 모른다");
    t = joints->stamp - now->stamp;
    if (t < 1.0) continue;
    if (!held) held = joints;
    off = std::max(off, apart(*joints, *held));
  }
  const auto end = handle->result(0.0);
  const auto* value = std::any_cast<Result>(&end.result);
  char text[160];
  std::snprintf(text, sizeof text, "부른 뒤 1 초 동안 %.3f rad, 그 뒤 3 초 동안 %.3f rad, goal %s", apart(*held, *now), off, name(end.status));
  if (off > 0.02) return fail(std::string("arm/stop: 팔이 안 선다 (") + text + ")");
  if (end.status == GoalStatus::Succeeded && (value == nullptr || value->error_code == Result::NONE)) return fail(std::string("arm/stop: 멈춘 goal 이 성공이라 한다 (") + text + ")");
  return std::printf("arm/stop %s\n", text), 0;
}

int plan(Client& client) {
  srf_manipulation::MoveGroupGoal goal;
  goal.target_pose.header.frame_id = "base_link";
  std::optional<msgs::Transform> tip;
  if (!until([&] { return (tip = client.at("base_link", "end_effector_link")).has_value(); })) return fail("MoveIt: base_link → end_effector_link TF 가 안 온다");
  goal.target_pose.pose.position = {tip->translation.x, tip->translation.y, tip->translation.z + 0.02};  // 로봇마다 팔 길이가 달라 지금 자리에서 잡는다
  goal.target_pose.pose.orientation = tip->rotation;
  goal.plan_only = true;
  srf_manipulation::MoveGroupResult result;
  const std::string error = act<srf_manipulation::MoveGroupGoal, srf_manipulation::MoveGroupFeedback>(client.context(), srf_manipulation::MOVE_ACTION, goal, result);
  if (!error.empty()) return fail("MoveIt " + error);
  if (result.trajectory.points.size() < 2) return fail("MoveIt: 성공이라는데 궤적이 비었다");
  return std::printf("MoveIt 계획 %zu 점\n", result.trajectory.points.size()), 0;
}

int save(Client& client, const std::string& name) {
  if (!until([&] { return client.walls() >= 20; })) return fail("지도: 벽이 없다 (막힌 칸 " + std::to_string(client.walls()) + ")");
  srf_map::SaveMapRequest request;
  request.map_url = name;
  std::string error;
  srf_map::SaveMapResponse response;
  if (!until([&] {
        try {
          response = client.context().services().call<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", request);
          return true;
        } catch (const std::exception& e) {
          error = e.what();
          return false;
        }
      }))
    return fail("지도 저장: " + error);
  if (!response.result) return fail("지도 저장: 안 됐다고 한다 " + response.message);
  return std::printf("지도 저장 (벽 %ld 칸)\n", client.walls()), 0;
}

int moved(Client& client, double distance) {
  const bool ok = until([&] { return client.away() >= distance; });
  if (client.away() < 0.0) return fail("로봇 자리가 안 온다");
  char text[96];
  std::snprintf(text, sizeof text, "출발%s (%.2f m)", ok ? "" : "을 못 했다", client.away());
  return std::printf("%s\n", text), ok ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv) try {
  const Args args(argc, argv);
  const std::string robot = args.get("--server", std::string()), topic = args.get("--topic", std::string()), map_name = args.get("--name", std::string("smoke"));
  const int listen = args.get("--listen", 0);
  const double x = args.get("--x", 0.0), y = args.get("--y", 0.0), distance = args.get("--distance", 0.5), seconds = args.get("--seconds", 60.0);
  const auto work = args.positional();
  if (work.size() != 1 || robot.empty() == (listen == 0) || !args.unknown().empty())
    return std::fprintf(stderr, "usage: smoke_client drive|plan|save|moved|cancel|silence|arm_stop --server HOST:PORT|--listen PORT [--seconds N] (맨 위 주석)\n"), 2;
  deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
  const bool pushes = work[0] == "silence";
  if (pushes && robot.empty()) return std::fprintf(stderr, "silence 는 --server 로만\n"), 2;
  const pid_t sender = pushes ? ::fork() : -1;  // 스레드가 생기기 전에
  if (sender == 0) push(robot);
  if (pushes && sender < 0) return fail("cmd_vel: fork 가 안 된다");
  srf_nav::register_codecs();
  srf_manipulation::register_codecs();
  net::PeerNetworkOptions network;
  network.name = "viz";
  network.rpc_timeout_sec = 60.0;  // 지도 저장
  network.security = false;  // 붙는 앱 (개발 중) 이 끈 것과 같게
  if (listen != 0) network.host = "127.0.0.1", network.port = static_cast<std::uint16_t>(listen);
  else network.servers = {robot};
  Client* client = nullptr;
  App app([&](Context& context) {
    std::vector<std::unique_ptr<Node>> nodes;
    auto node = std::make_unique<Client>(context, topic);
    client = node.get();
    nodes.push_back(std::move(node));
    return nodes;
  }, network);
  if (work[0] == "drive") return drive(*client, x, y);
  if (work[0] == "cancel") return cancel(*client, x, y);
  if (work[0] == "silence") {
    const int code = silence(*client, sender);
    ::kill(sender, SIGKILL);
    ::waitpid(sender, nullptr, 0);
    return code;
  }
  if (work[0] == "arm_stop") return arm_stop(*client);
  if (work[0] == "plan") return plan(*client);
  if (work[0] == "save") return save(*client, map_name);
  if (work[0] == "moved" && !topic.empty()) return moved(*client, distance);
  return std::fprintf(stderr, "모르는 일: %s\n", work[0].c_str()), 2;
} catch (const std::exception& error) {
  std::printf("smoke_client: %s\n", error.what());
  return 1;
}
