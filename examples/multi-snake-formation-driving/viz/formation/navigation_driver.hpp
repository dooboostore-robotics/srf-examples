#pragma once
// 로봇의 navigate_to_pose (bt_navigator) 로 달리고 backup · spin (behavior_server) 으로 물러나고 돌게 한다. 부르고 답을 기다리는 일은 로봇마다 자기 스레드에서
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "formation/driver.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_nav/msgs.hpp"

namespace snake_formation {

class NavigationDriver final : public Driver {
 public:
  using Client = srf_engine::ActionClient<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult>;

  using BackUpClient = srf_engine::ActionClient<srf_nav::BackUpGoal, srf_nav::BackUpFeedback, srf_nav::BackUpResult>;

  using SpinClient = srf_engine::ActionClient<srf_nav::SpinGoal, srf_nav::SpinFeedback, srf_nav::SpinResult>;

  NavigationDriver(Client& client, BackUpClient& back_up, SpinClient& spin, std::uint64_t app, std::function<void(double percent)> limit);  // limit: speed_limit 토픽을 그 로봇에게
  ~NavigationDriver() override;

  void drive(const srf_engine::msgs::Pose2D& to) override;
  void back_up(double distance) override;
  void turn(double angle) override;
  void halt() override;
  void limit_speed(double percent) override;
  [[nodiscard]] State state() const override;

 private:
  enum class Order { None, Drive, BackUp, Turn, Halt };
  using Progress = std::function<State()>;  // 보낸 목표가 지금 어떤가
  void work();
  [[nodiscard]] Progress send_drive(const srf_engine::msgs::Pose2D& to);  // 못 보냈으면 빈 것
  [[nodiscard]] Progress send_back_up(double distance);
  [[nodiscard]] Progress send_turn(double angle);
  void order(Order order, double how_far);
  [[nodiscard]] bool cancel();  // 답이 없으면 false

  Client& client_;
  BackUpClient& back_up_;
  SpinClient& spin_;
  const std::uint64_t app_;
  const std::function<void(double)> limit_;

  mutable std::mutex mutex_;  // 아래 모두
  std::condition_variable changed_;
  Order order_ = Order::None;  // 아직 보내지 않은 것. 새것이 앞의 것을 덮는다
  srf_engine::msgs::Pose2D to_;
  double how_far_ = 0.0;  // BackUp: m, Turn: rad
  bool sending_ = false, failed_ = false, closing_ = false;
  Progress progress_;
  std::optional<double> percent_;

  std::thread worker_;
};

}  // namespace snake_formation
