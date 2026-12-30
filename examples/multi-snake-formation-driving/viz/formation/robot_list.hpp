#pragma once
// 붙은 App 가운데 로봇 = tf 를 내는 App. 지도에서의 자리도 그 tf (map → base_footprint) 에서 읽는다
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

#include "formation/robot.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_tf/buffer.hpp"

namespace snake_formation {

class RobotList {
 public:
  void hear(std::uint64_t app, const srf_engine::msgs::TFMessage& message, bool is_static, double now);
  [[nodiscard]] std::vector<Robot> robots(double now);  // 이름 차례. 3 초 동안 tf 가 없으면 빠진다

 private:
  struct Heard {
    std::unique_ptr<srf_tf::Buffer> tf = std::make_unique<srf_tf::Buffer>();
    double at = 0.0;
  };
  std::mutex mutex_;
  std::map<std::uint64_t, Heard> heard_;
};

}  // namespace snake_formation
