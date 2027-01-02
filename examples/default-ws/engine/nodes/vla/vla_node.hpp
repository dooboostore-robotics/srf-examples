#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/node.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_default_ws {

// VLA 정책 sidecar(HTTP)를 호출해 4Hz로 청크를 실행하는 노드.
// 주기/안전/컨트롤러 전환은 이 노드가 소유한다. sidecar는 model.forward만 한다.
//
// service: vla/command (String JSON {"target":"red block"}) -> accepted JSON
//          vla/stop    (Trigger)
// topic:   vla/status  (String JSON)
class VlaNode final : public srf_engine::Node {
 public:
  VlaNode(srf_engine::Context& context, std::string url, std::string camera_topic,
          double period_s, double timeout_s, std::size_t replan_steps = 8);
  ~VlaNode() override;

  VlaNode(const VlaNode&) = delete;
  VlaNode& operator=(const VlaNode&) = delete;

  void emergency_stop();

 private:
  struct Action {
    std::array<double, 7> value{};
  };

  srf_engine::msgs::String handle_command(const srf_engine::msgs::String& request);
  srf_engine::msgs::TriggerResponse handle_stop(const srf_engine::msgs::TriggerRequest& request);
  void worker_loop();
  void tick();
  void apply_action(const Action& action);
  void stop_motion();
  void publish_status(std::uint64_t id, const std::string& stage, srf_engine::Json extra = srf_engine::Json::object());
  bool request_plan(std::uint64_t id, const std::string& target,
                    std::vector<Action>& actions, std::string& instruction,
                    std::string& error);

  std::string url_;
  std::string camera_topic_;
  double period_s_ = 0.25;
  double timeout_s_ = 180.0;
  std::size_t replan_steps_ = 8;

  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable condition_;
  bool stopping_ = false;
  bool cancel_ = false;
  bool pending_ = false;
  std::uint64_t pending_id_ = 0;
  std::uint64_t next_id_ = 1;
  std::string pending_target_;

  std::deque<Action> actions_;
  bool plan_active_ = false;
  std::uint64_t plan_id_ = 0;
  std::size_t plan_index_ = 0;
  std::size_t plan_total_ = 0;
  std::string plan_instruction_;
  std::string plan_target_;

  std::mutex image_mutex_;
  srf_engine::msgs::Image image_;
  bool image_seen_ = false;

  std::mutex joints_mutex_;
  std::array<double, 5> joints_{};
  bool joints_seen_ = false;

  std::mutex odom_mutex_;
  double linear_ = 0.0;
  double yaw_rate_ = 0.0;
  bool odom_seen_ = false;

  std::mutex context_mutex_;
  std::string robot_context_;

  srf_engine::Timer timer_;
  srf_engine::Subscription<srf_engine::msgs::Image> camera_subscription_;
  srf_engine::Subscription<srf_engine::msgs::JointState> joint_subscription_;
  srf_engine::Subscription<srf_engine::msgs::String> context_subscription_;
  srf_engine::Subscription<srf_engine::msgs::Odometry> odom_subscription_;
};

}  // namespace srf_default_ws
