#pragma once

#include <mutex>
#include <optional>
#include <vector>

#include "phone_align.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_tf/tf_topics.hpp"

namespace rgbd_slam {

// tf 의 odom → (base_footprint →) base_link 와 imu/data 를 모은다
class PhoneAlignCollector final : public srf_engine::Node {
 public:
  explicit PhoneAlignCollector(srf_engine::Context& context) : Node(context, "phone_align") {
    using namespace srf_engine;
    subscribe<msgs::TFMessage>(srf_tf::TF_TOPIC_NAME, [this](const msgs::TFMessage& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& t : m.transforms) {
        if (t.child_frame_id == "base_link" && t.header.frame_id == "odom") add(t.header.stamp, t.transform.rotation);
        if (t.child_frame_id == "base_footprint" && t.header.frame_id == "odom") {
          foot_ = t;
          if (fixed_) add(t.header.stamp, math::multiply(t.transform.rotation, *fixed_));  // 바퀴 몸
        }
        if (t.child_frame_id == "base_link" && t.header.frame_id == "base_footprint") tilt_ = t, fixed_.reset();  // ICP 가 기울기까지 낸다 (SLAM 을 시작하기 전의 고정 높이를 잊는다)
        if (foot_ && tilt_ && foot_->header.stamp == tilt_->header.stamp) {
          add(foot_->header.stamp, math::multiply(foot_->transform.rotation, tilt_->transform.rotation));
          foot_.reset(), tilt_.reset();
        }
      }
    }, QOS_KEEP_ALL);
    subscribe<msgs::TFMessage>(srf_tf::TF_STATIC_TOPIC_NAME, [this](const msgs::TFMessage& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& t : m.transforms) {
        if (t.child_frame_id == "base_link" && t.header.frame_id == "base_footprint") fixed_ = t.transform.rotation;
        if (t.child_frame_id == "imu_link" && t.header.frame_id == "base_link") truth_ = t.transform.rotation;
      }
    }, QOS_TF_STATIC);
    subscribe<msgs::Imu>("imu/data", [this](const msgs::Imu& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      phone_.push_back({m.header.stamp, {m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z}});
    }, QOS_KEEP_ALL);
  }
  ~PhoneAlignCollector() override { shutdown(); }

  // 모은 것을 버리고 처음부터 다시 (노드 이름은 지워도 다시 못 쓰니 새로 만들지 않는다)
  void clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    camera_.clear(), phone_.clear();
  }

  struct Data {
    std::vector<CameraTurn> camera;
    std::vector<PhoneTurn> phone;
    std::optional<Quat> truth;  // tf_static 의 imu_link (시뮬레이터)
  };
  [[nodiscard]] Data data() {
    std::lock_guard<std::mutex> lock(mutex_);
    return {camera_, phone_, truth_};
  }

 private:
  void add(double stamp, const Quat& rotation) {
    if (camera_.empty() || stamp > camera_.back().time) camera_.push_back({stamp, rotation});
  }

  std::mutex mutex_;
  std::vector<CameraTurn> camera_;
  std::vector<PhoneTurn> phone_;
  std::optional<srf_engine::msgs::TransformStamped> foot_, tilt_;
  std::optional<Quat> fixed_, truth_;
};

}  // namespace rgbd_slam
