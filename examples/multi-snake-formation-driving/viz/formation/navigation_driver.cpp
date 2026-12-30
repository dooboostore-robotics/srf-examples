#include "formation/navigation_driver.hpp"

#include <any>
#include <chrono>
#include <exception>
#include <utility>

#include "srf_engine/log/log.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/net/app_filter.hpp"

namespace snake_formation {

using srf_engine::GoalStatus;
using srf_engine::msgs::Pose2D;
namespace net = srf_engine::net;

namespace {
// 받은 로봇이 목표를 어떻게 하고 있나. bt_navigator · behavior_server 는 못 해도 Succeeded 로 끝내고 까닭을 결과의 error_code 에 적는다
template <class Result, class Handle>
std::function<Driver::State()> progress_of(std::shared_ptr<Handle> handle) {
  return [handle = std::move(handle)] {
    const auto status = handle->status();
    if (status == GoalStatus::Accepted) return Driver::State::Driving;
    if (status != GoalStatus::Succeeded) return Driver::State::Failed;
    const auto done = handle->result(0.0);
    if (done.status == GoalStatus::Accepted) return Driver::State::Driving;  // 상태가 먼저 적히고 결과가 곧 따라온다
    const auto* result = std::any_cast<Result>(&done.result);
    return result != nullptr && result->error_code == Result::NONE ? Driver::State::Arrived : Driver::State::Failed;
  };
}
}  // namespace

NavigationDriver::NavigationDriver(Client& client, BackUpClient& back_up, SpinClient& spin, std::uint64_t app, std::function<void(double)> limit)
    : client_(client), back_up_(back_up), spin_(spin), app_(app), limit_(std::move(limit)), worker_([this] { work(); }) {}

NavigationDriver::~NavigationDriver() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
  }
  changed_.notify_all();
  worker_.join();
}

void NavigationDriver::drive(const Pose2D& to) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    order_ = Order::Drive, to_ = to;
  }
  changed_.notify_all();
}

void NavigationDriver::back_up(double distance) { order(Order::BackUp, distance); }

void NavigationDriver::turn(double angle) { order(Order::Turn, angle); }

void NavigationDriver::order(Order order, double how_far) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    order_ = order, how_far_ = how_far;
  }
  changed_.notify_all();
}

void NavigationDriver::halt() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    order_ = Order::Halt, failed_ = false;
    progress_ = nullptr;
  }
  changed_.notify_all();
}

void NavigationDriver::limit_speed(double percent) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (percent_ == percent) return;
    percent_ = percent;
  }
  limit_(percent);
}

Driver::State NavigationDriver::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (order_ == Order::Halt) return State::Idle;
  if (order_ != Order::None || sending_) return State::Driving;
  return progress_ ? progress_() : failed_ ? State::Failed : State::Idle;
}

void NavigationDriver::work() {
  std::unique_lock<std::mutex> lock(mutex_);
  while (!closing_) {
    if (order_ == Order::None) {
      changed_.wait(lock);
      continue;
    }
    const auto order = std::exchange(order_, Order::None);
    const auto to = to_;
    const double how_far = how_far_;
    sending_ = order != Order::Halt;
    lock.unlock();
    auto progress = order == Order::Drive ? send_drive(to) : order == Order::BackUp ? send_back_up(how_far) : order == Order::Turn ? send_turn(how_far) : Progress();
    const bool heard = order != Order::Halt || cancel();
    lock.lock();
    sending_ = false;
    if (order_ != Order::None) continue;  // 그사이에 다른 일을 시켰다
    if (order != Order::Halt) progress_ = std::move(progress), failed_ = !progress_;
    if (heard) continue;
    changed_.wait_for(lock, std::chrono::milliseconds(500));
    if (order_ == Order::None) order_ = Order::Halt;  // 멈춤은 들을 때까지 보낸다
  }
}

NavigationDriver::Progress NavigationDriver::send_drive(const Pose2D& to) {
  srf_nav::NavigateToPoseGoal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position = {to.x, to.y, 0.0};
  goal.pose.pose.orientation = srf_engine::math::from_yaw(to.theta);
  try {
    back_up_.cancel_all_goals(net::app_id(app_));  // 물러나거나 돌면서 달리지 않게
    spin_.cancel_all_goals(net::app_id(app_));
    return progress_of<srf_nav::NavigateToPoseResult>(client_.send_goal(goal, {}, net::app_id(app_)));
  } catch (const std::exception& error) {
    srf_engine::system_log(srf_engine::LogLevel::Warn, "formation", "%s did not take the goal: %s", net::app_name(app_).c_str(), error.what());
    return {};
  }
}

NavigationDriver::Progress NavigationDriver::send_back_up(double distance) {
  try {
    client_.cancel_all_goals(net::app_id(app_));
    spin_.cancel_all_goals(net::app_id(app_));
    return progress_of<srf_nav::BackUpResult>(back_up_.send_goal({.backup_dist = distance, .backup_speed = 0.08, .time_allowance = 5.0}, {}, net::app_id(app_)));
  } catch (const std::exception& error) {
    srf_engine::system_log(srf_engine::LogLevel::Warn, "formation", "%s did not take the order to back up: %s", net::app_name(app_).c_str(), error.what());
    return {};
  }
}

NavigationDriver::Progress NavigationDriver::send_turn(double angle) {
  try {
    client_.cancel_all_goals(net::app_id(app_));
    back_up_.cancel_all_goals(net::app_id(app_));
    return progress_of<srf_nav::SpinResult>(spin_.send_goal({.target_yaw = angle, .time_allowance = 15.0}, {}, net::app_id(app_)));
  } catch (const std::exception& error) {
    srf_engine::system_log(srf_engine::LogLevel::Warn, "formation", "%s did not take the order to turn: %s", net::app_name(app_).c_str(), error.what());
    return {};
  }
}

bool NavigationDriver::cancel() {
  try {
    client_.cancel_all_goals(net::app_id(app_));
    back_up_.cancel_all_goals(net::app_id(app_));
    spin_.cancel_all_goals(net::app_id(app_));
    return true;
  } catch (const std::exception& error) {
    srf_engine::system_log(srf_engine::LogLevel::Warn, "formation", "%s did not take the stop: %s", net::app_name(app_).c_str(), error.what());
    return false;
  }
}

}  // namespace snake_formation
