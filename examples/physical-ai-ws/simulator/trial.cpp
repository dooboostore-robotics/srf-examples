#include "trial.hpp"

#include <algorithm>
#include <cmath>

#include "srf_engine/math.hpp"
#include "srf_engine/util/random.hpp"

namespace physical_ai::sim {

using srf_engine::msgs::Pose2D;

namespace {
constexpr double kDegree = 3.14159265358979323846 / 180.0;
constexpr Pose2D kAtDesk{-0.169, 0.0, 0.0};  // 책상 앞: 몸 앞면과 책상 사이 10 cm (충돌 멈춤은 6 cm)

Pose2D relative(const Pose2D& from, const Pose2D& to) {
  const double c = std::cos(from.theta), s = std::sin(from.theta), dx = to.x - from.x, dy = to.y - from.y;
  return {c * dx + s * dy, -s * dx + c * dy, std::remainder(to.theta - from.theta, 360.0 * kDegree)};
}

Joints measured(const HandGuidedTurtleBot& body) {
  Joints out{};
  const auto position = body.arm_state().position;
  std::copy_n(position.begin(), out.size(), out.begin());
  return out;
}

Trial play(Simulation& sim, std::vector<KeyFrame> script, bool arm, bool push, std::function<std::vector<KeyFrame>()> look = {}) {
  Trial trial;
  const Pose2D leader = sim.leader().body->pose, follower = sim.follower().body->pose;
  Operator person(sim, std::move(script), arm, push, std::move(look));
  const auto listen = [](Simulation::Robot& robot, Pose2D& odom) {
    return robot.app->context().topics().subscribe<srf_engine::msgs::Odometry>("odom", [&odom](const srf_engine::msgs::Odometry& m) {
      odom = {m.pose.pose.position.x, m.pose.pose.position.y, srf_engine::math::yaw_of(m.pose.pose.orientation)};
    });
  };
  auto leader_odom = listen(sim.leader(), trial.leader_odom);
  auto follower_odom = listen(sim.follower(), trial.follower_odom);
  srf_engine::msgs::Twist command;
  auto cmd_vel = sim.follower().app->context().topics().subscribe<srf_engine::msgs::Twist>("cmd_vel", [&command](const srf_engine::msgs::Twist& m) { command = m; });
  while (!person.done() && sim.time() < 120.0) {
    sim.step();
    person.step();
    trial.commanded_distance += command.linear.x * 0.01, trial.commanded_turn += command.angular.z * 0.01;
    if (person.following() && !person.done()) trial.tracking.add(sim);
  }
  for (int i = 0; i < 50; ++i) sim.step(), person.step();  // 늦은 만큼 마저 온다
  leader_odom.cancel(), follower_odom.cancel(), cmd_vel.cancel();
  trial.error = person.error();
  trial.leader_moved = relative(leader, sim.leader().body->pose);
  const Pose2D moved = relative(follower, sim.follower().body->pose);
  trial.drift = {moved.x - trial.leader_moved.x, moved.y - trial.leader_moved.y, std::remainder(moved.theta - trial.leader_moved.theta, 360.0 * kDegree)};
  return trial;
}
}  // namespace

Spread spread(std::vector<double> values) {
  if (values.empty()) return {};
  for (double& v : values) v = std::abs(v);
  std::sort(values.begin(), values.end());
  return {values[values.size() / 2], values[std::min(values.size() - 1, values.size() * 95 / 100)], values.back()};
}

void Tracking::add(Simulation& sim) {
  leader.push_back(measured(*sim.leader().body));
  follower.push_back(measured(*sim.follower().body));
  first.push_back(0);
}

void Tracking::append(const Tracking& other) {
  const std::size_t offset = leader.size();
  leader.insert(leader.end(), other.leader.begin(), other.leader.end());
  follower.insert(follower.end(), other.follower.begin(), other.follower.end());
  for (const std::size_t at : other.first) first.push_back(at + offset);
}

Spread Tracking::error(std::size_t joint, std::size_t lag) const {
  std::vector<double> errors;
  for (std::size_t i = lag; i < follower.size(); ++i)
    if (i - lag >= first[i]) errors.push_back(follower[i][joint] - leader[i - lag][joint]);
  return spread(std::move(errors));
}

int Tracking::lag(std::size_t joint) const {
  const auto [low, high] = std::minmax_element(leader.begin(), leader.end(), [joint](const Joints& a, const Joints& b) { return a[joint] < b[joint]; });
  if (leader.empty() || (*high)[joint] - (*low)[joint] < (joint == 4 ? 0.005 : 0.1)) return -1;
  int best = -1;
  double least = 1e18;
  for (std::size_t lag = 0; lag <= 60 && lag < follower.size(); ++lag) {
    double sum = 0.0;
    int count = 0;
    for (std::size_t i = lag; i < follower.size(); ++i)
      if (i - lag >= first[i]) sum += std::pow(follower[i][joint] - leader[i - lag][joint], 2), ++count;
    if (count > 0 && (sum /= count) < least) least = sum, best = static_cast<int>(lag);
  }
  return best;
}

PickSetup setup_pick(std::uint32_t seed, Pick pick, SimulationOptions options) {
  srf_engine::Random random(seed);
  PickSetup setup;
  setup.target = {0.05 + random.uniform(-0.01, 0.01), random.uniform(-0.03, 0.03), random.uniform(-10.0, 10.0) * kDegree};
  constexpr double kAway = 0.5, kAngle = 15.0 * kDegree;
  Pose2D start = kAtDesk, end{};
  if (pick != Pick::Arm) {
    setup.push = true;
    append_turn(setup.script, kAngle, 1.5);
    append_drive(setup.script, kAway, 7.0);
    append_turn(setup.script, -kAngle, 1.5);
    setup.script.push_back(setup.script.back()), setup.script.back().duration = 0.5;
    end = setup.script.back().base;
    start.x -= end.x, start.y -= end.y;
  }
  if (pick == Pick::Look) {
    const Pose2D guess{random.normal(0.0, 0.005), random.normal(0.0, 0.005), random.normal(0.0, 1.0 * kDegree)};
    setup.look = [target = setup.target, end, guess](Simulation& sim) {
      auto seen = relative(sim.follower().body->pose, target);
      seen.x += guess.x, seen.y += guess.y + guess.theta * seen.x;
      return pick_script(seen, end);
    };
  } else {
    for (const auto& key : pick_script(relative(kAtDesk, setup.target), end)) setup.script.push_back(key);
  }
  options.seed = seed;
  options.leader_start = {start.x, start.y + 1.3, start.theta};
  // 사람이 팔로워를 놓는 오차 — 손은 모른다
  options.follower_start = {start.x + random.normal(0.0, 0.003), start.y + random.normal(0.0, 0.003), start.theta + random.normal(0.0, 0.5 * kDegree)};
  setup.options = std::move(options);
  return setup;
}

Trial run_pick(std::uint32_t seed, Pick pick, SimulationOptions options) {
  auto setup = setup_pick(seed, pick, std::move(options));
  Simulation sim(setup.options);
  sim.run(0.5);
  sim.world().place_objects(setup.target);
  sim.run(1.0);
  const double before = sim.world().target()->z;
  std::function<std::vector<KeyFrame>()> look;
  if (setup.look) look = [&sim, ask = setup.look] { return ask(sim); };
  Trial trial = play(sim, std::move(setup.script), true, setup.push, std::move(look));
  trial.lifted = sim.world().target()->z - before;
  trial.picked = trial.lifted > 0.05 && sim.world().target()->held;
  return trial;
}

Trial run_drive(std::uint32_t seed, double distance, double turn, double speed, SimulationOptions options) {
  options.seed = seed;
  options.desk = false;
  options.leader_start = {-1.0, 1.3, 0.0}, options.follower_start = {-1.0, 0.0, 0.0};
  Simulation sim(options);
  sim.run(1.0);
  std::vector<KeyFrame> script;
  const double pace = srf_engine::Random(seed).uniform(0.7, 1.2);
  if (turn != 0.0) append_turn(script, turn, std::abs(turn) / (0.4 * pace));  // 평균 0.4 rad/s
  if (distance != 0.0) append_drive(script, distance, std::abs(distance) / (speed * pace));
  return play(sim, std::move(script), false, true);
}

}  // namespace physical_ai::sim
