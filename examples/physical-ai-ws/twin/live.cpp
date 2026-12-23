#include "live.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <utility>

#include "replay.hpp"

namespace physical_ai::twin {

using srf_engine::msgs::JointState;
using srf_engine::msgs::LaserScan;
using srf_engine::msgs::Pose2D;
using srf_engine::msgs::String;
using srf_engine::msgs::Twist;

namespace {
constexpr const char* kArm[] = {"joint1", "joint2", "joint3", "joint4"};
constexpr const char* kWheels[] = {"wheel_left_joint", "wheel_right_joint"};

Pose2D compose(const Pose2D& a, const Pose2D& b) {
  return {a.x + std::cos(a.theta) * b.x - std::sin(a.theta) * b.y, a.y + std::sin(a.theta) * b.x + std::cos(a.theta) * b.y, a.theta + b.theta};
}
double wall() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
}  // namespace

struct LiveTwin::Copy {
  sim::Simulation sim;
  double offset = 0.0;  // 진짜의 시각 − 이 시뮬의 시각
  sim::Track<JointState> joints;
  sim::Track<Pose2D> body;
  std::array<double, 2> wheel_start{};  // 진짜 − 복제, 시작할 때
  struct Error {
    double time, square, tip;
  };
  std::deque<Error> errors;
  double body_error = 0.0, yaw_error = 0.0, wheel_error = 0.0;
  srf_engine::Subscription<JointState> subscription;

  Copy(sim::SimulationOptions options, const JointState& real, const JointState* command, bool torque, double now) : sim(std::move(options)) {
    auto& topics = sim.follower().app->context().topics();
    sim.run(0.5);
    sim.world().place_objects(sim.options().object);
    sim::Joints first{};
    const char* names[] = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    for (std::size_t i = 0; i < 5; ++i) first[i] = sim::value_of(real, names[i], real.position);
    topics.publish("arm_joint_command", command != nullptr ? *command : sim::arm_command(first), srf_engine::QOS_COMMAND);
    sim.run(4.0);
    if (command == nullptr) {  // 진짜가 받은 목표를 모른다: 처진 만큼 (잰 각 − 복제의 각) 목표를 올려 같은 자세로 선다
      const auto now_at = sim.follower().body->arm_state().position;
      for (std::size_t i = 0; i < 4; ++i) first[i] += sim::value_of(real, names[i], real.position) - now_at[i];
      topics.publish("arm_joint_command", sim::arm_command(first), srf_engine::QOS_COMMAND);
      sim.run(1.0);
    }
    if (!torque) sim::Simulation::set(sim.follower(), "arm/set_torque", false);
    offset = now - sim.time();
    subscription = topics.subscribe<JointState>("joint_states", [this](const JointState& m) { joints.emplace_back(sim.time() + offset, m); });
    advance(now + 0.01);
    for (std::size_t i = 0; i < 2; ++i) wheel_start[i] = sim::value_of(real, kWheels[i], real.position) - joint(now, kWheels[i]);
  }
  ~Copy() { subscription.cancel(); }

  // 가장 새 값 (끝을 넘으면 마지막)
  double joint(double t, const char* name) const {
    if (joints.empty()) return NAN;
    return sim::sample(joints, std::clamp(t, joints.front().first, joints.back().first), name, false);
  }
  void advance(double to) {
    while (sim.time() + offset < to - 1e-6) {
      sim.step();
      body.emplace_back(sim.time() + offset, sim.follower().body->pose);
    }
    // 견주기에 쓰는 것은 최근 1 초
    const auto trim = [to](auto& track) {
      if (track.size() > 400) track.erase(track.begin(), std::find_if(track.begin(), track.end(), [to](const auto& item) { return item.first > to - 1.0; }));
    };
    trim(joints), trim(body);
  }
  // 스캔이 온 순간에 잰다 (다음 스캔까지 0.1 초 동안 간 거리가 차이로 보이지 않게)
  void measure(const Pose2D& measured) {
    if (body.empty()) return;
    const Pose2D& at = body.back().second;
    body_error = std::hypot(at.x - measured.x, at.y - measured.y), yaw_error = std::abs(std::remainder(at.theta - measured.theta, 360.0 * sim::kDeg));
  }
  void measure_wheels(double now, const JointState& real) {
    double worst = 0.0;
    for (std::size_t i = 0; i < 2; ++i) worst = std::max(worst, std::abs(sim::value_of(real, kWheels[i], real.position) - joint(now, kWheels[i]) - wheel_start[i]));
    if (std::isfinite(worst)) wheel_error = worst;
  }
  [[nodiscard]] Difference difference() const {
    Difference out;
    double sum = 0.0;
    std::vector<double> tips;
    for (const Error& e : errors) sum += e.square, tips.push_back(e.tip);
    if (!errors.empty()) out.joint = std::sqrt(sum / static_cast<double>(errors.size())), out.tip = sim::spread(std::move(tips)).median;
    out.wheel = wheel_error, out.body = body_error, out.yaw = yaw_error;
    return out;
  }
};

LiveTwin::LiveTwin(LiveOptions options) : options_(std::move(options)) { state_.status = "진짜 로봇의 App 을 기다린다"; }

void LiveTwin::start() {
  link_ = make_leader_link(options_.robot, nullptr);  // 받기만 한다: 복제의 명령이 진짜로 가지 않는다
  auto& topics = link_->topics();
  topics.subscribe<JointState>("joint_states", [this](const JointState& m) { push({.joints = m, .arm = {}, .base = {}, .torque = {}, .scan = {}}); });
  topics.subscribe<JointState>("arm_joint_command", [this](const JointState& m) { push({.joints = {}, .arm = m, .base = {}, .torque = {}, .scan = {}}); });
  topics.subscribe<Twist>("cmd_vel", [this](const Twist& m) { push({.joints = {}, .arm = {}, .base = m, .torque = {}, .scan = {}}); });
  topics.subscribe<String>("arm/torque_state", [this](const String& m) {
    if (m.data == "on" || m.data == "off") push({.joints = {}, .arm = {}, .base = {}, .torque = m.data == "on", .scan = {}});
  }, srf_engine::QOS_LATCHED);
  topics.subscribe<LaserScan>("scan", [this](const LaserScan& m) { push({.joints = {}, .arm = {}, .base = {}, .torque = {}, .scan = m}); }, srf_engine::QOS_SENSOR_DATA);
  thread_ = std::thread([this] { loop(); });
}

LiveTwin::~LiveTwin() {
  if (link_) link_->shutdown();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_all();
  if (thread_.joinable()) thread_.join();
}

LiveState LiveTwin::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

void LiveTwin::restart() {
  std::lock_guard<std::mutex> lock(mutex_);
  restart_ = true;
}

void LiveTwin::show(Shown shown) {
  std::lock_guard<std::mutex> lock(mutex_);
  shown_ = shown;
}

void LiveTwin::push(Event event) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.push_back(std::move(event));
  }
  wake_.notify_one();
}

void LiveTwin::loop() {
  for (;;) {
    Event event;
    bool again = false;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [this] { return stop_ || !queue_.empty(); });
      if (stop_) break;
      event = std::move(queue_.front());
      queue_.pop_front();
      again = std::exchange(restart_, false);
      state_.behind = 0.01 * static_cast<double>(std::count_if(queue_.begin(), queue_.end(), [](const Event& e) { return e.joints.has_value(); }));
    }
    try {
      handle(event);
      if (again && matcher_) rebuild();
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(mutex_);
      state_.running = false, state_.status = std::string("멈췄다: ") + error.what();
      return;
    }
  }
  before_.reset(), after_.reset();
}

void LiveTwin::rebuild() {
  before_.reset(), after_.reset();  // 앞 App 이 포트를 놓은 뒤에
  auto options = options_.scene;
  options.with_leader = false, options.noisy = false, options.lidar = false, options.room = true;
  options.status_period = 0.01;
  options.follower_name = "twin";
  options.follower = options_.config;
  options.follower_start = compose(options_.scene.follower_start, measured_);
  const JointState* command = arm_ ? &*arm_ : nullptr;
  options.follower_physics = sim::RobotPhysics();
  before_ = std::make_unique<Copy>(options, *joints_, command, torque_, now_);
  options.follower_physics = options_.found;
  options.network = options_.port > 0, options.wrist_camera = options.network && options_.camera, options.remote_commands = false;
  options.port = options_.port - 1;  // Simulation 은 팔로워를 +1 에 연다
  after_ = std::make_unique<Copy>(options, *joints_, command, torque_, now_);
  compared_.reset();
}

void LiveTwin::handle(const Event& event) {
  const auto both = [this](const auto& to) {
    for (auto* copy : {before_.get(), after_.get()})
      if (copy != nullptr) to(*copy);
  };
  if (event.arm) {
    arm_ = event.arm;
    both([&](Copy& copy) { copy.sim.follower().app->context().topics().publish("arm_joint_command", *event.arm, srf_engine::QOS_COMMAND); });
  } else if (event.base) {
    both([&](Copy& copy) { copy.sim.follower().app->context().topics().publish("cmd_vel", *event.base, srf_engine::QOS_CMD_VEL); });
  } else if (event.torque) {
    if (*event.torque != torque_) both([&](Copy& copy) { sim::Simulation::set(copy.sim.follower(), "arm/set_torque", *event.torque); });
    torque_ = *event.torque;
  } else if (event.scan) {
    if (!matcher_) {
      first_scans_.emplace_back(now_, *event.scan);
      if (first_scans_.size() < 10 || !joints_) return;
      matcher_.emplace(first_scans_, srf_simulator::robots::robotis::TurtleBot3Manipulation::kLidarMountX);
      rebuild();
    } else if (const auto pose = matcher_->match(*event.scan)) {
      measured_ = *pose;
      both([&](Copy& copy) { copy.measure(compose(options_.scene.follower_start, measured_)); });
    }
  } else if (event.joints) {
    const double stamp = event.joints->header.stamp;
    if (joints_ && std::abs(stamp - now_) > 2.0) {  // 진짜가 다시 켜졌거나 시계가 뛰었다
      matcher_.reset(), first_scans_.clear(), measured_ = {}, arm_.reset(), before_.reset(), after_.reset();
    }
    joints_ = event.joints, now_ = stamp;
    both([&](Copy& copy) { copy.advance(now_); });
    compare(*joints_);
    redraw();
  }
}

void LiveTwin::compare(const JointState& real) {
  LiveState next;
  next.time = now_;
  next.running = after_ != nullptr;
  next.status = after_ ? "같은 명령으로 움직이는 중" : "진짜가 서 있는 동안 스캔을 모은다 (1 초)";
  if (after_) {
    // 모터 상태는 100 Hz 로 나오지만 20 Hz 로 읽힌다: 값이 바뀐 것만 견준다
    const auto moved = [&](const auto& names) {
      return !compared_ || std::any_of(std::begin(names), std::end(names), [&](const char* name) { return sim::value_of(real, name, real.position) != sim::value_of(*compared_, name, compared_->position); });
    };
    const bool changed = moved(kArm), rolled = moved(kWheels);
    for (auto* copy : {before_.get(), after_.get()}) {
      if (rolled) copy->measure_wheels(now_, real);
      while (!copy->errors.empty() && copy->errors.front().time < now_ - kWindow) copy->errors.pop_front();
      if (!changed && !copy->errors.empty() && copy->errors.back().time > now_ - 0.05) continue;
      std::array<double, 4> a{}, b{};
      double square = 0.0;
      for (std::size_t i = 0; i < 4; ++i) a[i] = sim::value_of(real, kArm[i], real.position), b[i] = copy->joint(now_, kArm[i]), square += (a[i] - b[i]) * (a[i] - b[i]) / 4.0;
      if (!std::isfinite(square)) continue;
      const auto p = fingertip_.at(a), q = fingertip_.at(b);
      copy->errors.push_back({now_, square, std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2])});
    }
    compared_ = real;
    next.before = before_->difference(), next.after = after_->difference();
  }
  std::lock_guard<std::mutex> lock(mutex_);
  next.behind = state_.behind;
  state_ = std::move(next);
}

void LiveTwin::redraw() {
  if (!draw || !after_ || wall() < next_draw_) return;
  next_draw_ = wall() + 1.0 / 60.0;
  Shown shown;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    shown = shown_;
  }
  auto& copy = shown == Shown::Before ? *before_ : *after_;
  std::vector<srf_simulator::render::Instance> instances;
  if (shown == Shown::Mirror) {
    srf_simulator::render::add_basic_world_instances(copy.sim.world(), instances);
    std::map<std::string, double> joints;
    for (std::size_t i = 0; i < joints_->name.size() && i < joints_->position.size(); ++i) joints[joints_->name[i]] = joints_->position[i];
    joints["gripper_right_joint"] = joints["gripper_left_joint"];
    fingertip_.mesh().add_instances(compose(options_.scene.follower_start, measured_), joints, instances);
  } else {
    copy.sim.world().add_render_instances(instances, true);
  }
  draw(std::move(instances), copy.sim.simulator().snapshots().latest());
}

}  // namespace physical_ai::twin
