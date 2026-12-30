#include "viz/core/phone_teleop_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <string_view>
#include <utility>

#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_viz/core/i18n.hpp"

namespace openarm {
namespace {

using srf_viz::core::Tone;
constexpr std::string_view kNotSet = "teleop.not_set", kNotStopped = "teleop.not_stopped";
constexpr std::chrono::milliseconds kSilentNode{3000}, kSilentPhone{1000}, kSilentGoal{500}, kCount{1000};

std::string value_of(const srf_engine::msgs::DiagnosticStatus& status, const std::string& key) {
  const auto found = std::ranges::find(status.values, key, &srf_engine::msgs::KeyValue::key);
  return found == status.values.end() ? "-" : found->value;
}

std::optional<double> number(const std::string& text) {
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  return end == text.c_str() || !std::isfinite(value) ? std::nullopt : std::optional(value);
}

}  // namespace

PhoneTeleopModel::Phones PhoneTeleopModel::phones_of(const srf_engine::Json& teleop) {
  Phones out;
  for (const auto& [phone, own] : teleop["arms"].as_object()) out[phone] = own["controller"].as_string();
  return out;
}

PhoneTeleopModel::PhoneTeleopModel(srf_engine::Context& context, const Phones& phones, srf_engine::LifecycleServiceClient& node)
    : context_(context), teleop_(node), node_(context, "phone_teleop") {
  using namespace srf_engine::msgs;
  for (const auto& [name, controller] : phones) {
    auto& phone = phones_.emplace_back();
    phone.name = name, phone.controller = controller, phone.side = controller.starts_with("left") ? "left" : "right";
  }
  heard_.resize(phones_.size());
  for (std::size_t i = 0; i < phones_.size(); ++i) {
    const auto name = phones_[i].name;
    listen<Imu>(name + "/imu/data", srf_engine::QOS_SENSOR_DATA, [this, i](const Imu& imu) { phones_[i].imu = imu, heard_[i].imu = Clock::now(), ++heard_[i].count; });
    listen<PoseStamped>(name + "/target_pose", srf_engine::QOS_DEFAULT, [this, i](const PoseStamped& goal) { phones_[i].goal = goal.pose, heard_[i].goal = Clock::now(); });
    listen<JointState>(name + "/target_joint_states", srf_engine::QOS_DEFAULT, [this, i](const JointState& state) {
      phones_[i].target.clear();
      for (std::size_t k = 0; k < state.name.size() && k < state.position.size(); ++k) phones_[i].target[state.name[k]] = state.position[k];
      heard_[i].target = Clock::now();
    });
  }
  listen<DiagnosticArray>("diagnostics", srf_engine::QOS_DIAGNOSTICS, [this](const DiagnosticArray& said) {
    for (const auto& status : said.status) if (status.name == kStatus) hear(status);
  });
}

PhoneTeleopModel::~PhoneTeleopModel() {
  closing_ = true;
  node_.shutdown();
}

template <class T>
void PhoneTeleopModel::listen(const std::string& topic, srf_engine::QoS qos, std::function<void(const T&)> take) {
  node_.subscribe<T>(topic, [this, guard = lifetime_.guard(), take = std::move(take)](const T& message) {
    screen_.post([this, guard, take, message, from = srf_engine::net::message_origin().name] {
      if (guard.alive() && (app_.empty() || from == app_)) take(message);
    });
  }, qos);
}

void PhoneTeleopModel::follow(const std::string& app, const srf_engine::net::AppFilter& to) {
  to_ = to;
  if (app_ == app) return;
  app_ = app;
  ++seen_;
  starting_ = false, was_on_.reset();
  if (note_.key != kNotStopped) note_ = {};
  for (auto& dial : dials_) dial.sending = 0;
  for (std::size_t i = 0; i < phones_.size(); ++i) phones_[i].imu.reset(), phones_[i].goal.reset(), phones_[i].target.clear(), phones_[i].hz = 0.0, heard_[i] = {};
  forget();
}

void PhoneTeleopModel::hear(const srf_engine::msgs::DiagnosticStatus& status) {
  said_at_ = Clock::now();
  on_ = value_of(status, "state") == "active";
  if (was_on_ && was_on_ != on_ && note_.key != kNotStopped) note_ = {};  // 켜지거나 꺼졌다: 앞의 실패는 지난 이야기다. 안 멈춘 것은 다른 App 의 팔일 수 있어 다음에 누를 때까지 남는다
  was_on_ = on_;
  const auto at = status.message.find(": ");
  why_ = at == std::string::npos ? std::string() : status.message.substr(at + 2);
  for (auto& dial : dials_) {
    if (const auto most = number(value_of(status, dial.name + "_limit")); most && *most > dial.least) dial.most = *most;
    if (dial.sending == 0) dial.value = number(value_of(status, dial.name));
  }
  for (auto& phone : phones_) {
    const auto said = [&](const char* key) { return value_of(status, phone.name + "/" + key); };
    const auto text = [&](const char* key) { const auto value = said(key); return value == "-" ? std::string() : value; };
    phone.waiting = said("waiting") == "true";
    phone.blocked = !text("blocked").empty();
    phone.slow = said("slow") == "true" && !phone.blocked;
    phone.step = phone.waiting ? "-" : said("calibration");
    phone.step_left = number(said("calibration_left")).value_or(0.0);
    phone.turned = said("turned");
    phone.unreachable = text("unreachable");
  }
}

void PhoneTeleopModel::forget() {
  on_.reset();
  why_.clear();
  for (auto& dial : dials_) dial.value.reset();
  for (auto& phone : phones_) phone.turned = phone.step = "-", phone.step_left = 0.0, phone.waiting = phone.blocked = phone.slow = false, phone.unreachable.clear();
}

void PhoneTeleopModel::tick() {
  screen_.drain();
  const auto now = Clock::now();
  if (on_ && now - said_at_ > kSilentNode) forget();
  const double counted = std::chrono::duration<double>(now - counted_at_).count();
  const bool count = now - counted_at_ > kCount;
  if (count) counted_at_ = now;
  for (std::size_t i = 0; i < phones_.size(); ++i) {
    auto& phone = phones_[i];
    auto& heard = heard_[i];
    if (now - heard.imu > kSilentPhone) phone.imu.reset();
    if (now - heard.goal > kSilentGoal) phone.goal.reset();
    if (now - heard.target > kSilentGoal) phone.target.clear();
    if (count) phone.hz = std::exchange(heard.count, 0) / counted;
  }
}

PhoneTeleopModel::Said PhoneTeleopModel::state() const {
  if (!on_) return {srf_viz::tr("teleop.unknown"), Tone::Error};
  if (!*on_) return {srf_viz::tr("teleop.off")};
  if (std::ranges::any_of(phones_, [](const Phone& phone) { return phone.step != "-" && phone.step != "done"; })) return {srf_viz::tr("teleop.learning")};
  return {srf_viz::tr("teleop.on"), Tone::Good};
}

std::string PhoneTeleopModel::problem() const {
  if (!note_.why.empty()) return srf_viz::i18n::text(note_.key.data(), note_.why);
  if (on_ != true) return why_;
  std::string out;
  const auto add = [&](const char* key, auto stands) {
    for (const auto& phone : phones_)
      if (stands(phone)) out += (out.empty() ? "" : "  ") + srf_viz::i18n::text(key, srf_viz::tr(("openarm-srf.arms." + phone.side).c_str()));
  };
  add("teleop.waiting", [](const Phone& phone) { return phone.waiting; });
  add("teleop.calibrating", [](const Phone& phone) { return phone.step != "-" && phone.step != "done"; });
  add("teleop.blocked", [](const Phone& phone) { return phone.blocked; });
  add("teleop.slow", [](const Phone& phone) { return phone.slow; });
  return out;
}

void PhoneTeleopModel::ask(srf_viz::core::Worker& lane, bool cut, std::function<std::string()> work, std::function<void(const std::string&)> done) {
  lane.submit([this, cut, guard = lifetime_.guard(), work = std::move(work), done = std::move(done)] {
    if (cut) srf_engine::net::detail::call_stop() = &closing_;
    std::string problem;
    try {
      problem = work();
    } catch (const std::exception& error) {
      problem = srf_viz::i18n::local_message(error);
    }
    screen_.post([guard, done, problem = std::move(problem)] { if (guard.alive()) done(problem); });
  });
}

void PhoneTeleopModel::start() {
  if (!can_start()) return;
  starting_ = true, note_ = {};
  ask(start_, true, [this, to = to_, stops = stops_.load()] {
    if (stops != stops_) return std::string();
    const auto why = teleop_.activate(to);
    return why.empty() && stops != stops_ ? teleop_.deactivate(to) : why;  // 켜는 사이에 멈췄다
  }, [this, seen = seen_](const std::string& problem) {
    if (seen != seen_) return;  // 다른 App 의 이야기다
    starting_ = false;
    if (!problem.empty() && note_.key != kNotStopped) note_ = {"teleop.not_started", problem};
  });
}

void PhoneTeleopModel::stop() {
  ++stops_;
  note_ = {};
  ask(stop_, false, [this] { return teleop_.deactivate_everywhere(); }, [this](const std::string& problem) { if (!problem.empty()) note_ = {kNotStopped, problem}; });
}

void PhoneTeleopModel::set(std::size_t dial, double value) {
  auto& own = dials_[dial];
  if (!own.value || app_.empty()) return;
  ++own.sending;
  own.value = value;
  ask(set_, true, [this, to = to_, name = own.name, value] {
    using namespace srf_engine::msgs::rcl_interfaces;
    SetParametersRequest request;
    request.parameters.push_back({name, srf_engine::parameter_value_message(srf_engine::ParamValue{value})});
    for (const auto& result : context_.services().call<SetParametersRequest, SetParametersResponse>(std::string(kNode) + "/set_parameters", request, to).results)
      if (!result.successful) return result.reason;
    return std::string();
  }, [this, dial, seen = seen_](const std::string& problem) {
    if (seen != seen_) return;
    --dials_[dial].sending;
    if (note_.key == kNotStopped) return;
    if (!problem.empty()) note_ = {kNotSet, problem};
    else if (note_.key == kNotSet) note_ = {};
  });
}

}  // namespace openarm
