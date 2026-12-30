// 관절 몇 개를 옮긴다: 팔 (robot · simulator) 의 follow_joint_trajectory 액션으로. 이름을 안 적은 관절은 지금 자리에 둔다 (./run-move.sh)
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include "openarm_srf/arms/arms_config.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/util/args.hpp"

namespace {
using namespace srf_engine::msgs::control;
using namespace std::chrono_literals;
std::atomic<bool> g_stop{false};

template <class Done>
bool wait_for(double seconds, const Done& done) {
  for (const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds); !g_stop && std::chrono::steady_clock::now() < until; std::this_thread::sleep_for(20ms)) {
    if (done()) return true;
  }
  return done();
}

int run(const srf_engine::Args& args) {
  const auto config = srf_engine::AppConfig::load(args.get("--config"));
  const std::string controller = args.get("--controller"), server = args.get("--server", "127.0.0.1:9000");
  const double seconds = args.get("--time", 3.0);
  std::map<std::string, double> targets;
  for (const auto& word : args.positional()) {  // 관절=값
    const auto mark = word.find('=');
    std::size_t used = 0;
    if (mark == std::string::npos || mark + 1 == word.size()) throw std::invalid_argument("expected joint=position: " + word);
    targets[word.substr(0, mark)] = std::stod(word.substr(mark + 1), &used);
    if (mark + 1 + used != word.size()) throw std::invalid_argument("not a number: " + word);
  }
  if (!args.unknown().empty()) throw std::invalid_argument("unknown argument: " + args.unknown().front());
  const auto joints = openarm_srf::ArmsConfig::load(config).controller(controller).joints;

  srf_engine::Context::Options options;
  options.name = options.network.name = "move";
  options.network.servers.emplace_back(server);
  options.network.trust_known_apps = true;
  config.add_tool_network(options.network, false);
  srf_engine::Context context(options);

  std::mutex mutex;
  std::map<std::string, double> now;
  auto subscription = context.topics().subscribe<srf_engine::msgs::JointState>("joint_states", [&](const srf_engine::msgs::JointState& state) {
    std::lock_guard<std::mutex> lock(mutex);
    for (std::size_t i = 0; i < state.name.size() && i < state.position.size(); ++i) now[state.name[i]] = state.position[i];
  });
  const bool known = wait_for(5.0, [&] {
    std::lock_guard<std::mutex> lock(mutex);
    return !now.empty();
  });
  subscription.cancel();
  if (!known) throw std::runtime_error("no joint_states from " + server);

  FollowJointTrajectoryGoal goal;
  JointTrajectoryPoint point;
  {
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto& name : joints) {
      const auto target = targets.find(name);
      goal.trajectory.joint_names.push_back(name);
      point.positions.push_back(target != targets.end() ? target->second : now.at(name));
      if (target != targets.end()) targets.erase(target);
    }
  }
  if (!targets.empty()) throw std::invalid_argument(targets.begin()->first + " is not a joint of " + controller);
  point.velocities.assign(point.positions.size(), 0.0);
  point.time_from_start = seconds;
  goal.trajectory.points = {point};

  const std::string action = controller + "/follow_joint_trajectory";
  srf_engine::ActionClient<FollowJointTrajectoryGoal, FollowJointTrajectoryFeedback, FollowJointTrajectoryResult> client(context, action);
  if (!wait_for(5.0, [&] { return !context.services().owners(action + "/send_goal").empty(); })) throw std::runtime_error("no arm that takes commands at " + server + " (robot --read-only takes none)");
  const auto handle = client.send_goal(goal);
  if (!handle->accepted()) throw std::runtime_error("the arm did not take the goal");
  std::printf("[move] %s, %.1f s. Ctrl-C stops the arm\n", controller.c_str(), seconds), std::fflush(stdout);
  srf_engine::ActionResult outcome{srf_engine::GoalStatus::Accepted, {}};
  for (bool canceled = false; outcome.status == srf_engine::GoalStatus::Accepted; outcome = handle->result(0.05)) {
    if (g_stop && !canceled) canceled = handle->cancel();
  }
  const auto* result = std::any_cast<FollowJointTrajectoryResult>(&outcome.result);
  if (outcome.status == srf_engine::GoalStatus::Unknown) throw std::runtime_error("the connection was lost: the arm may still be moving");
  const bool reached = outcome.status == srf_engine::GoalStatus::Succeeded;
  std::printf("[move] %s: %s (%d)\n", reached ? "reached" : outcome.status == srf_engine::GoalStatus::Canceled ? "canceled" : "failed", result != nullptr ? result->error_string.c_str() : "no result", result != nullptr ? result->error_code : 0);
  return reached ? 0 : 1;
}
}  // namespace

int main(int argc, char** argv) {
  const srf_engine::Args args(argc, argv);
  if (args.help() || !args.value("--config") || !args.value("--controller")) {
    std::fprintf(stderr, "usage: move --config configs/app.yaml --controller left_joint_trajectory_controller [--time 3] [--server 127.0.0.1:9000] openarm_left_joint4=0.5 ...   (rad, fingers in m)\n");
    return args.help() ? 0 : 2;
  }
  std::signal(SIGINT, [](int) { g_stop = true; }), std::signal(SIGTERM, [](int) { g_stop = true; });
  try {
    return run(args);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[move] %s\n", error.what());
    return 1;
  }
}
