#include "engine/nodes/iphone_imu_arm_teleop_node.hpp"

#include <algorithm>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <utility>

#include "openarm_srf/hardware/openarm_base_hardware.hpp"
#include "srf_engine/app_config.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/urdf.hpp"

namespace openarm {
namespace {

std::map<std::string, srf_engine::ParamValue> parameters(const srf_engine::Json& teleop) {
  auto own = srf_engine::Json::object();
  for (const auto& [key, value] : teleop.as_object())
    if (key != "arms") own[key] = value;
  auto out = srf_engine::to_parameters(own);
  out["autostart_node"] = false;  // 켜는 것은 늘 사람이다
  return out;
}

// s: 관절 값이 이만큼 없으면 끈다. E-STOP 을 푸는 데 1 초 누르므로, 걸었다 푼 것을 모르고 이어 가지 않는다
constexpr double kSilentArms = 1.0;

bool positive(double value) { return value > 0.0; }

}  // namespace

IphoneImuArmTeleopNode::IphoneImuArmTeleopNode(srf_engine::Context& context, const srf_engine::Json& teleop, const openarm_srf::ArmsConfig& arms, const openarm_srf::ArmCheck& check)
    : LifecycleNode(context, "iphone_imu_arm_teleop", parameters(teleop)), check_(check), root_frame_(arms.root_frame()) {
  input_timeout_ = declare_parameter<double>("input_timeout", 0.3, positive);
  calibration_delay_ = declare_parameter<double>("calibration_delay", 5.0, [](double value) { return value >= 0.0; });
  const double period = declare_parameter<double>("period", 0.05, positive).value();
  const auto robot = srf_engine::parse_urdf(arms.urdf());
  const double fastest = arms.max_speed();
  fastest_ = 0.99 * fastest;  // 팔이 거절하는 빠르기보다 느리게
  const auto joints = arms.joints();
  reach_ = declare_parameter<double>("reach", 0.5, [](double value) { return value >= 0.0 && value <= 1.0; });
  sensitivity_ = declare_parameter<double>("sensitivity", 1.0, [](double value) { return value >= 0.1 && value <= 3.0; });
  max_speed_ = declare_parameter<double>("max_speed", std::min(0.8 * fastest, 2.0), [this](double value) { return value >= 0.05 && value <= fastest_; });
  max_acceleration_ = declare_parameter<double>("max_acceleration", std::min(3.0 * fastest, 8.0), positive);
  near_speed_ = declare_parameter<double>("near_speed", 0.4, [](double value) { return value >= 0.05 && value <= 1.0; });
  look_ahead_ = declare_parameter<double>("look_ahead", 0.12, [](double value) { return value >= 0.05 && value <= 0.3; });  // 길면 보는 두 자리 사이로 몸을 건너뛴다
  push_ = declare_parameter<double>("push", 0.0, [](double value) { return value >= 0.0 && value <= 2.0; });
  for (const auto& [phone, own] : teleop["arms"].as_object()) {
    arms_.push_back(std::make_unique<PhoneArm>(context, phone, own, arms, robot, joints));
  }
  if (arms_.empty()) throw std::runtime_error("teleop: arms is empty");
  std::size_t at = 0;
  for (const auto& [phone, own] : teleop["arms"].as_object()) {  // 팔을 다 만든 뒤에: 폰은 이미 붙어 있을 수 있다
    auto& arm = *arms_[at++];
    subscribe<srf_engine::msgs::Imu>(phone + "/imu/data", [this, &arm](const srf_engine::msgs::Imu& imu) { arm.take(imu, now()); }, srf_engine::QOS_SENSOR_DATA);
  }
  subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& state) {
    std::lock_guard<std::mutex> lock(measured_mutex_);
    for (std::size_t i = 0; i < state.name.size() && i < state.position.size(); ++i) measured_[state.name[i]] = state.position[i];
    measured_at_ = now();
  });
  create_wall_timer(period, [this] { step(); });
  create_wall_timer(0.25, [this] { publish_diagnostics(); });  // 화면이 상태와 돌린 각도를 여기서 읽는다
  autostart();
  configure();
}

IphoneImuArmTeleopNode::~IphoneImuArmTeleopNode() { shutdown(); }

IphoneImuArmTeleopNode::CallbackReturn IphoneImuArmTeleopNode::on_activate(const State&) {
  PhoneArm::Positions measured;
  double measured_at = 0.0;
  {
    std::lock_guard<std::mutex> lock(measured_mutex_);
    measured = measured_, measured_at = measured_at_;
  }
  std::string why;
  if (now() - measured_at > input_timeout_.value()) why = "no joint_states from the arms";
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& arm : arms_)
    if (why.empty()) why = arm->start(measured, now(), calibration_delay_.value());
  auto way = check_.walk(measured, why, 0.0);  // 이미 가까운 데로는 더 안 간다: 팔은 시킨 자리보다 더 밀려간다
  if (why.empty()) {
    way_.emplace(std::move(*way));
    return CallbackReturn::SUCCESS;
  }
  set_reason(why);
  return CallbackReturn::FAILURE;
}

IphoneImuArmTeleopNode::CallbackReturn IphoneImuArmTeleopNode::on_deactivate(const State&) {
  std::lock_guard<std::mutex> lock(mutex_);
  halt();
  return CallbackReturn::SUCCESS;
}

void IphoneImuArmTeleopNode::halt() {
  if (!way_) return;
  way_.reset();
  for (const auto& arm : arms_) arm->stop();
}

void IphoneImuArmTeleopNode::step() {
  std::string why;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!way_) return;
    PhoneArm::Positions measured;
    {
      std::lock_guard<std::mutex> measured_lock(measured_mutex_);
      measured = measured_;
      const double silent = now() - measured_at_;
      if (silent > kSilentArms) why = "no joint_states from the arms";
      else if (silent > input_timeout_.value()) return;  // 잠깐 막힌 것이다: 팔은 마지막 걸음에 서 있다
    }
    try {
      for (const auto& arm : arms_) {
        if (!why.empty()) break;
        why = arm->step(measured, now(), input_timeout_.value(), {reach_.value(), sensitivity_.value(), max_speed_.value(), max_acceleration_.value(), near_speed_.value(), push_.value(), look_ahead_.value()}, *way_);
        srf_engine::msgs::PoseStamped goal;
        goal.header.stamp = now(), goal.header.frame_id = root_frame_;
        goal.pose.position = {arm->goal().translation.x, arm->goal().translation.y, arm->goal().translation.z};
        goal.pose.orientation = arm->goal().rotation;
        publish(arm->phone() + "/target_pose", std::move(goal));
        srf_engine::msgs::JointState target;
        target.header.stamp = now(), target.name = arm->joints(), target.position = {arm->target().begin(), arm->target().end()};
        publish(arm->phone() + "/target_joint_states", std::move(target));
      }
    } catch (const std::exception& error) {  // 제어기가 없어졌다
      why = error.what();
    }
    if (!why.empty()) halt();  // 상태가 바뀌기를 기다리지 않고 여기서 세운다
  }
  if (why.empty()) return;
  logger().warn("the phones have let go of the arms: %s", why.c_str());
  deactivate(why);
}

void IphoneImuArmTeleopNode::publish_diagnostics() {
  srf_engine::msgs::DiagnosticStatus status;
  status.name = "iPhone arm teleop";
  const auto state = get_current_state();
  const bool active = state.id == State::PRIMARY_STATE_ACTIVE;
  status.message = active ? "the arms follow the phones" : "the arms do not follow the phones";
  if (const auto why = state_reason(); !active && !why.empty()) status.message += ": " + why;
  status.values.push_back({"state", state.label});
  const auto text = [](double value) {
    char out[16];
    std::snprintf(out, sizeof(out), "%.2f", value);
    return std::string(out);
  };
  status.values.push_back({"sensitivity", text(sensitivity_.value())});
  status.values.push_back({"max_speed", text(max_speed_.value())});
  status.values.push_back({"max_speed_limit", text(fastest_)});
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& arm : arms_) {
      if (!way_) break;
      char turned[16];
      std::snprintf(turned, sizeof(turned), "%.1f", arm->turn().angle() * 180.0 / 3.14159265358979323846);
      status.values.push_back({arm->phone() + "/turned", turned});           // °, 켠 때부터
      status.values.push_back({arm->phone() + "/blocked", arm->blocked()});  // 더 가면 무엇에 닿아서 서 있나
      status.values.push_back({arm->phone() + "/slow", arm->slow() ? "true" : "false"});  // 몸이나 다른 팔이 가까워 천천히
      status.values.push_back({arm->phone() + "/unreachable", arm->unreachable()});  // 폰이 가리키는 데로 못 가는 까닭
      status.values.push_back({arm->phone() + "/waiting", arm->waiting() ? "true" : "false"});  // 끊긴 폰을 기다리나
      status.values.push_back({arm->phone() + "/calibration", arm->turn().calibration()});      // 사람이 지금 할 것: still · raise · lower · done
      status.values.push_back({arm->phone() + "/calibration_left", text(arm->turn().calibration_left())});  // s: still 에서
    }
  }
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(std::move(status));
  publish("diagnostics", std::move(array));
}

}  // namespace openarm
