#pragma once
// How high the floor is around the chameleon, from the camera ahead: in squares of 1 cm, kept for the feet behind, which come there later. → the topic "floor" (engine/walk/floor.hpp), for the walk over steps
// What the map (srf-point-cloud-reconstruction) does not do: it goes on while the body is tilted (the IMU says how far), and it knows a height to a few mm
#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <utility>
#include <vector>

#include "engine/walk/floor.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/robot_body.hpp"
#include "srf_tf/tf_topics.hpp"

namespace chameleon {

class FloorNode final : public srf_engine::Node {
 public:
  explicit FloorNode(srf_engine::Context& context, const std::string& name = "floor");

 private:
  struct Tilt { double time, roll, pitch; };
  struct Square { float z = 0.0F; int sure = 1; };  // sure: how often it was seen like that, less how often it was not
  using Key = std::pair<std::int32_t, std::int32_t>;  // row, column
  void look(const srf_engine::msgs::Image& depth);
  void guess(FloorMap& map, double x0, double y0, double yaw);

  srf_tf::Buffer buffer_;
  srf_tf::TransformListener listener_;
  std::mutex mutex_;  // tilts_, k_, body_
  std::array<double, 4> k_{};  // px, the lens: fx, fy, cx, cy
  double last_ = -1e9;         // s, the last picture
  std::deque<Tilt> tilts_;
  std::map<Key, Square> squares_;  // only look()
  std::map<Key, float> guesses_;   // the same: of squares nobody has seen
  std::vector<srf_tf::BodyShape> body_;  // its own legs: what is inside them is no floor
  srf_engine::Subscription<srf_engine::msgs::Imu> imu_;
  srf_engine::Subscription<srf_engine::msgs::String> description_;
  srf_engine::Subscription<srf_engine::msgs::CameraInfo> lens_;
  srf_engine::Subscription<srf_engine::msgs::Image> depth_;
};

}  // namespace chameleon
