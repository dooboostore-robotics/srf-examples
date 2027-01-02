#include "engine/nodes/pick/pick_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"

namespace chameleon {

namespace {
using srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse;
struct Stopped {};
constexpr double kNarrow = 0.02, kWide = 0.065, kLow = 0.05, kHigh = 0.15;  // m, what it takes: the hand opens 77 mm, the basket is 95 mm wide
constexpr double kFar = 1.5;                        // m: the depth camera sees small things up to here
constexpr double kGripBelow = 0.04;                 // m under its top
constexpr double kOpen = 0.0175, kClosed = -0.010;  // m, one finger. 19 mm is the stop: the motor pushes against it
constexpr double kPitch = 1.0472;                   // rad: the hand looks down by this much when it takes the thing and when it puts it in the basket
constexpr double kBasket = -0.065, kBasketPan = 2.29;                       // m from the middle of the body, and joint1 there. Here and below joint1 is that of FL: for FR it is the other way round
constexpr double kOverBasket = 0.097, kDrop = 0.015;  // m: over the plate, lower the fingers would touch the rim. And how far the thing falls: when it stands on the plate before the hand opens, the arm pushes it down and the fingers after it
constexpr double kFolded[3] = {-0.7, -0.9, -1.7};                           // rad, joint2 … joint4: turned around like this nothing is nearer than 5 cm to the other legs and the lidar, a can in the hand included
constexpr double kFootPan = -0.785;
constexpr double kSeeX = 0.37;                       // m, from the middle of the body: from here the camera sees all of it
constexpr double kBack = 0.15;                       // m, a step back to see what is too near
constexpr double kLook = 0.6;                        // rad, to each side: the colour camera sees 35 degrees to each side of straight ahead
constexpr double kNod = 0.25;                       // rad, the most the body tilts for that
constexpr double kTakeX = 0.292, kTakeY = 0.01;      // m: here, seen from the body on four feet, the arm takes it. On three feet the body is 5 cm further back and 2 cm away from the arm: 1 cm more and the arm does not reach it. The camera sees things from about 17 cm on, so not the last centimetres
constexpr double kReachX = 0.362, kTakesX = 0.352;  // m, on three feet: further away the hand closes in front of it. And where it is best
constexpr double kLens = 0.173;                     // m, the camera in front of the middle
constexpr double kAbove = 0.08;                     // m over the place where it takes it, before and after
double grip_at(double high) { return std::max(high - kGripBelow, 0.035); }  // m over what it stands on
double turn(double angle) { return std::remainder(angle, 2.0 * std::numbers::pi); }
}  // namespace

PickNode::PickNode(srf_engine::Context& context, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)),
      hold_current_(declare_parameter<double>("hold_current", 0.3, [](double v) { return v > 0.0; })),  // A, of the gripper: from here on there is something in the hand
      listener_(tf_, *this),
      left_(*this, std::string("FL/") + srf_manipulation::MOVE_ACTION),
      right_(*this, std::string("FR/") + srf_manipulation::MOVE_ACTION) {
  cloud_subscription_ = subscribe<srf_engine::msgs::PointCloud2>("camera/depth/color/points", [this](const srf_engine::msgs::PointCloud2& message) {
    if (!running_) return;
    auto copy = std::make_shared<const srf_engine::msgs::PointCloud2>(message);
    const std::lock_guard<std::mutex> lock(mutex_);
    cloud_ = std::move(copy);
  }, srf_engine::QOS_SENSOR_DATA);
  joints_subscription_ = subscribe<srf_engine::msgs::JointState>("joint_states", [this](const srf_engine::msgs::JointState& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < message.name.size(); ++i) {
      if (message.name[i] == leg_ + "_gripper_left_joint" && i < message.effort.size() && i < message.position.size()) current_ = std::abs(message.effort[i]), finger_ = message.position[i];
    }
  }, srf_engine::QOS_SENSOR_DATA);
  legs_subscription_ = subscribe<srf_engine::msgs::String>("legs_state", [this](const srf_engine::msgs::String& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    legs_ = message.data;
  }, srf_engine::QOS_LATCHED);
  body_subscription_ = subscribe<srf_engine::msgs::PoseStamped>("body_pose_state", [this](const srf_engine::msgs::PoseStamped& message) {
    const auto tilt = srf_engine::math::to_rpy(message.pose.orientation);
    const std::lock_guard<std::mutex> lock(mutex_);
    body_.translation.z = message.pose.position.z, body_.rotation = srf_engine::math::from_rpy(tilt.roll, tilt.pitch, 0.0);  // the twist is in odom
  }, srf_engine::QOS_DEFAULT);
  pick_ = create_service<TriggerRequest, TriggerResponse>("pick", [this](const TriggerRequest&) { return start("standing", &PickNode::pick); });
  stow_ = create_service<TriggerRequest, TriggerResponse>("stow", [this](const TriggerRequest&) { return holds() ? start("arm", &PickNode::stow) : TriggerResponse{false, "There is nothing in the hand"}; });
  stop_ = create_service<TriggerRequest, TriggerResponse>("pick_stop", [this](const TriggerRequest&) -> TriggerResponse {
    stopping_ = true;
    return {true, ""};
  });
  phase("idle");
}

PickNode::~PickNode() { shutdown(); }

void PickNode::shutdown() {
  stopping_ = true;
  {
    const std::lock_guard<std::mutex> lock(thread_mutex_);
    if (thread_.joinable()) thread_.join();
  }
  Node::shutdown();
}

void PickNode::phase(const std::string& name, const std::string& why) {
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    phase_ = name;
  }
  logger().info("pick: %s%s%s", name.c_str(), why.empty() ? "" : ": ", why.c_str());
  publish("pick_status", srf_engine::msgs::String{why.empty() ? name : name + ": " + why}, srf_engine::QOS_LATCHED);
}

void PickNode::wait(double seconds) {  // by the clock of the app: the simulator may be faster or slower
  const double until = now() + seconds;
  do {
    if (stopping_) throw Stopped{};
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  } while (now() < until);
}

TriggerResponse PickNode::start(const char* from, void (PickNode::*what)()) {
  const std::lock_guard<std::mutex> lock(thread_mutex_);
  if (running_) return {false, "It is busy with the last one"};
  {
    const std::lock_guard<std::mutex> state(mutex_);
    const bool shows = what == &PickNode::pick && (legs_ == "changing" || legs_ == "walking" || legs_ == "lying" || (legs_ == "arm" && phase_ != "holding"));  // in the middle of a show: pick() ends it
    if (legs_ != from && !shows) return {false, what == &PickNode::pick ? "Stand up first" : "Pick something up first"};
    cloud_.reset();
  }
  if (thread_.joinable()) thread_.join();
  running_ = true, stopping_ = false;
  thread_ = std::thread([this, what] { run(what); });
  return {true, ""};
}

void PickNode::run(void (PickNode::*what)()) {
  try {
    (this->*what)();
  } catch (const Stopped&) {
    phase("stopped");
  } catch (const std::exception& error) {
    phase("failed", error.what());
  }
  running_ = false;
}

void PickNode::pick() {
  const auto legs_now = [this] { const std::lock_guard<std::mutex> lock(mutex_); return legs_; };
  if (const auto they = legs_now(); they != "standing") {  // in the middle of a show
    if (they == "lying" || they == "arm") context().services().call<TriggerRequest, TriggerResponse>("stand", {});
    else context().services().call<srf_engine::msgs::String, TriggerResponse>("pose", {"level"});
    for (const double until = now() + 15.0; legs_now() != "standing"; wait(0.05))
      if (now() > until) throw std::runtime_error("It is still walking: wait until it stands");
  }
  phase("look");
  auto thing = look();
  const bool left = srf_engine::math::apply(srf_engine::math::inverse(where("odom", "base_footprint")), thing.at).y >= 0.0;  // the front leg on the side where it stands
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    leg_ = left ? "FL" : "FR", side_ = left ? 1.0 : -1.0, current_ = 0.0;
  }
  std::optional<Thing> seen;
  double stand = kTakeX;
  bool close = false;  // it saw it from the last place: only the rest of the way, and not back and all of it again
  for (int times = 0; !seen; ++times) {  // it never takes what it does not see: after the last steps, without the camera, it may be a few centimetres off
    if (times == 3) throw std::runtime_error("it does not get near enough to it");
    if (times > 0) legs("stand", "standing");
    if (!close) {
      phase("near"), near(thing, kSeeX, times == 0);
      phase("aim"), aim(thing);
    }
    phase("near"), near(thing, stand, false);
    phase("pick"), legs("arm", "arm"), wait(0.6);
    seen = see("base_link", now() - 0.3, srf_engine::math::apply(srf_engine::math::inverse(where("odom", "base_link")), thing.at), 0.08);
    close = seen.has_value();
    if (!seen) logger().info("pick: after the last steps it does not see it: again");
    else if (seen->at.x > kReachX) logger().info("pick: it is at %.3f of the body, %.3f is the furthest it reaches: again", seen->at.x, kReachX);
    if (seen && seen->at.x > kReachX) thing.at = srf_engine::math::apply(where("odom", "base_link"), seen->at), stand -= seen->at.x - kTakesX, seen.reset();  // the feet slipped, or the body goes further back on three feet because its weight is another: nearer by that much
  }
  const Point at = seen->at;
  const double height = where("base_link", "base_footprint").translation.z + grip_at(thing.high);
  logger().info("pick: a thing %.0f mm wide and %.0f mm high at %.3f %.3f of the body", thing.wide * 1000, thing.high * 1000, at.x, at.y);
  const double pan = std::atan2(-(at.x - 0.064), side_ * at.y - 0.112);  // of FL, where joint1 at 0 looks to the left: hand() turns it around for FR
  const auto foot = where("base_link", leg_ + "_end_effector_link").translation;
  hand_to({foot.x, foot.y, foot.z + 0.12}, 1.2, kClosed, 2.0);  // the foot off the floor
  hand(pan, kOpen);  // high up, then down from above: straight there it would sweep the thing away
  hand_to({at.x, at.y, height + kAbove}, kPitch, kOpen, 2.0), hand_to({at.x, at.y, height}, kPitch, kOpen, 1.0);
  grip(kClosed);
  const bool taken = holds();
  hand_to({at.x, at.y, height + kAbove}, kPitch, kClosed, 1.0);
  if (!taken || !holds()) {
    legs("stand", "standing");
    throw std::runtime_error("the hand closed on nothing");
  }
  hand(pan, kClosed);
  if (!holds()) throw std::runtime_error("it fell out of the hand");
  high_ = thing.high;
  phase("holding");
}

void PickNode::stow() {
  phase("stow");
  const double in = std::max(grip_at(high_) + kDrop, kOverBasket);
  double loose = 0.0;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    loose = std::min(finger_ + 0.008, 0.0165);  // from where the fingers hold it now, as far as the basket leaves room: the camera is a centimetre wrong about the width at times
  }
  hand(kBasketPan, kClosed);
  hand_to({kBasket, 0.0, in + 0.08}, kPitch, kClosed, 2.0), hand_to({kBasket, 0.0, in}, kPitch, kClosed, 1.0);
  if (!holds()) throw std::runtime_error("it fell out of the hand");
  grip(loose);
  hand_to({kBasket, 0.0, in + 0.08}, kPitch, loose, 1.0);
  hand(kBasketPan, kClosed), wait(0.5);
  if (holds()) throw std::runtime_error("it does not come off the hand");
  hand(kFootPan, kClosed);
  legs("stand", "standing");
  phase("stowed");
}

srf_engine::msgs::Transform PickNode::where(const std::string& frame, const std::string& of) { return tf_.lookup_transform(frame, of).transform; }

// What stands alone on the floor and fits the hand. Its middle on the floor: of the surface the camera sees only the front half
std::optional<PickNode::Thing> PickNode::see(const std::string& frame, double newer_than, const std::optional<Point>& about, double within) {
  std::shared_ptr<const srf_engine::msgs::PointCloud2> cloud;
  for (const double until = now() + 1.0; now() < until; wait(0.02)) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (cloud_ && cloud_->header.stamp >= newer_than) { cloud = cloud_; break; }
  }
  if (!cloud) return std::nullopt;
  srf_engine::msgs::Transform ground, out;
  try {
    ground = tf_.lookup_transform("base_link", cloud->header.frame_id, cloud->header.stamp, 0.2).transform;
    out = tf_.lookup_transform(frame, "base_footprint", cloud->header.stamp, 0.2).transform;
  } catch (const std::exception&) {
    return std::nullopt;
  }
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    ground = srf_engine::math::compose(body_, ground);
  }
  constexpr double kCell = 0.02;
  std::map<std::pair<int, int>, std::vector<Point>> cells;
  for (std::size_t i = 0; i + cloud->point_step <= cloud->data.size(); i += cloud->point_step) {  // x y z first, float32, as RealSenseNode writes them
    std::array<float, 3> p{};
    std::memcpy(p.data(), cloud->data.data() + i, sizeof(p));
    if (!std::isfinite(p[0] + p[1] + p[2]) || p[2] <= 0.05F || p[2] > 3.0F) continue;
    const auto at = srf_engine::math::apply(ground, Point{p[0], p[1], p[2]});
    if (at.z < 0.02 || at.z > 0.5) continue;
    cells[{static_cast<int>(std::floor(at.x / kCell)), static_cast<int>(std::floor(at.y / kCell))}].push_back(at);
  }
  std::optional<Thing> best;
  double nearest = std::numeric_limits<double>::infinity();
  while (!cells.empty()) {
    std::vector<std::pair<int, int>> open{cells.begin()->first};
    std::vector<Point> points = std::move(cells.begin()->second);
    cells.erase(cells.begin());
    for (std::size_t n = 0; n < open.size(); ++n)
      for (int dx = -2; dx <= 2; ++dx)
        for (int dy = -2; dy <= 2; ++dy)
          if (const auto next = cells.find({open[n].first + dx, open[n].second + dy}); next != cells.end()) {
            open.push_back(next->first), points.insert(points.end(), next->second.begin(), next->second.end());
            cells.erase(next);
          }
    if (points.size() < 20) continue;
    double x = 0.0, y = 0.0;
    for (const auto& p : points) x += p.x / static_cast<double>(points.size()), y += p.y / static_cast<double>(points.size());
    const double length = std::hypot(x - kLens, y), ux = (x - kLens) / length, uy = y / length;  // the way the camera looks at it
    std::vector<double> along, across, up;
    for (const auto& p : points) along.push_back((p.x - kLens) * ux + p.y * uy), across.push_back(-(p.x - kLens) * uy + p.y * ux), up.push_back(p.z);
    std::sort(along.begin(), along.end()), std::sort(across.begin(), across.end()), std::sort(up.begin(), up.end());
    const auto part = [](const std::vector<double>& sorted, double share) { return sorted[static_cast<std::size_t>(share * static_cast<double>(sorted.size() - 1))]; };
    const double wide = part(across, 0.98) - part(across, 0.02), deep = part(along, 0.95) - part(along, 0.05), top = part(up, 0.98);
    if (top < kLow || top > kHigh || wide < kNarrow || wide > kWide || deep > 0.08) continue;
    const double to = part(along, 0.05) + wide / 2.0, side = (part(across, 0.02) + part(across, 0.98)) / 2.0;
    const auto at = srf_engine::math::apply(out, Point{kLens + ux * to - uy * side, uy * to + ux * side, 0.0});
    const double distance = about ? std::hypot(at.x - about->x, at.y - about->y) : to;
    if (distance < nearest && (about ? distance < within : to < kFar)) nearest = distance, best = Thing{at, wide, top};
  }
  return best;
}

PickNode::Thing PickNode::look() {
  // Nearer than 28 cm the D435 sees nothing, and not what stands beside a foot: two steps back, then it looks around to both sides
  for (const auto& [ahead, around] : {std::pair{0.0, 0.0}, std::pair{-kBack, 0.0}, std::pair{-kBack, 0.0}, std::pair{0.0, -kLook}, std::pair{0.0, 2.0 * kLook}}) {
    if (ahead != 0.0 || around != 0.0) step(ahead, around);
    for (const double until = now() + 2.0; now() < until; wait(0.1)) {
      if (const auto one = see("odom", now() - 0.4)) {
        wait(0.5);  // it stands: look again, so that a wrong point is not enough
        if (const auto again = see("odom", now() - 0.3, one->at)) return *again;
      }
    }
  }
  throw std::runtime_error("there is nothing in front that fits the hand");
}

// So far ahead (m), turned by so much (rad), from where it is
void PickNode::step(double ahead, double around) {
  const auto from = where("odom", "base_footprint");
  for (const double until = now() + 6.0; now() < until; wait(0.05)) {  // a wall behind: the walk controller holds it off, and the time runs out
    const auto body = where("odom", "base_footprint");
    const double went = srf_engine::math::apply(srf_engine::math::inverse(from), body.translation).x, turned = turn(srf_engine::math::yaw_of(body.rotation) - srf_engine::math::yaw_of(from.rotation));
    if (std::abs(went) >= std::abs(ahead) && std::abs(turned) >= std::abs(around)) break;
    srf_engine::msgs::Twist twist;
    if (ahead != 0.0) twist.linear.x = std::copysign(0.08, ahead);
    if (around != 0.0) twist.angular.z = std::copysign(0.4, around);
    publish("cmd_vel_pick", twist, srf_engine::QOS_COMMAND);
  }
  stand_still();
}

void PickNode::near(Thing& thing, double x, bool watch) {
  const auto here = where("odom", "base_footprint");
  const double yaw = watch ? std::atan2(thing.at.y - here.translation.y, thing.at.x - here.translation.x) : srf_engine::math::yaw_of(here.rotation);  // the last steps straight on: turning, the feet slip sideways
  double looked = now();
  bool stands = false;
  for (const double until = now() + 90.0; now() < until; wait(0.05)) {
    if (watch && now() - looked > 0.5) {
      if (const auto seen = see("odom", looked, thing.at)) thing.at = seen->at;
      looked = now();
    }
    const auto body = where("odom", "base_footprint");
    const auto to = srf_engine::math::apply(srf_engine::math::inverse(body), thing.at);
    const double ahead = to.x - x, aside = to.y - side_ * kTakeY, off = turn(yaw - srf_engine::math::yaw_of(body.rotation));
    if (std::hypot(ahead, aside) < (stands ? 0.015 : 0.01) && std::abs(off) < (stands ? 0.08 : 0.06)) {
      if (stands) return;
      stand_still(), stands = true;  // it sways while it walks: only when it stands it knows where it is
      continue;
    }
    stands = false;
    srf_engine::msgs::Twist twist;
    const double size = std::hypot(ahead, aside), around = std::abs(off) > 0.04 ? std::clamp(off, -0.1, 0.1) * (watch ? 1.0 : 0.5) : 0.0;
    const double fast = std::min(watch ? 0.04 : 0.038 - 0.3 * std::abs(around), 0.5 * size + 0.008);  // the last steps one foot at a time: with two it slides
    if (size > 0.005) twist.linear.x = ahead / size * fast, twist.linear.y = aside / size * fast;
    twist.angular.z = around;
    publish("cmd_vel_pick", twist, srf_engine::QOS_COMMAND);
  }
  throw std::runtime_error("it did not get to the right place in front of it");
}

void PickNode::stand_still() {
  wait(0.3);
  for (const double end = now() + 5.0; now() < end; wait(0.05)) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (legs_ == "standing") return;
  }
}

void PickNode::hold(double pitch) {
  srf_engine::msgs::PoseStamped pose;
  pose.header = {now(), "base_footprint"}, pose.pose.position.z = where("base_footprint", "base_link").translation.z, pose.pose.orientation = srf_engine::math::from_rpy(0.0, pitch, 0.0);
  publish("body_pose", pose, srf_engine::QOS_COMMAND), stand_still(), wait(0.5);
}

// What is low: the front goes down and the back up. What is high: the other way round. It measures best in the middle of the picture, and standing still
void PickNode::aim(Thing& thing) {
  const auto to = srf_engine::math::apply(srf_engine::math::inverse(where("odom", "base_footprint")), thing.at);
  const auto lens = where("base_footprint", "camera_depth_optical_frame").translation;
  hold(std::clamp(std::atan2(lens.z - thing.high / 2.0, to.x), -kNod, kNod));  // to.x, not from the lens: it goes down with the front of the body
  std::vector<Thing> seen;
  for (const double until = now() + 4.0; seen.size() < 5 && now() < until;)
    if (const auto one = see("odom", now(), thing.at)) seen.push_back(*one);
  hold(0.0);
  if (seen.size() < 3) throw std::runtime_error("it lost sight of it");
  const auto middle = [&](auto value) {
    std::vector<double> all;
    for (const auto& one : seen) all.push_back(value(one));
    std::nth_element(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(all.size() / 2), all.end());
    return all[all.size() / 2];
  };
  thing = {{middle([](const Thing& t) { return t.at.x; }), middle([](const Thing& t) { return t.at.y; }), 0.0}, middle([](const Thing& t) { return t.wide; }), std::max(thing.high, middle([](const Thing& t) { return t.high; }))};  // the top of a high one is out of the picture from here
}

void PickNode::legs(const std::string& service, const std::string& state) {
  const auto answer = service == "arm" ? context().services().call<srf_engine::msgs::String, TriggerResponse>(service, {leg_}) : context().services().call<TriggerRequest, TriggerResponse>(service, {});
  if (!answer.success) throw std::runtime_error(answer.message);
  for (const double until = now() + 15.0; now() < until; wait(0.02)) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (legs_ == state) return;
  }
  throw std::runtime_error("the legs did not get to \"" + state + "\"");
}

void PickNode::hand(double pan, double opening) {
  srf_manipulation::MoveGroupGoal goal;
  goal.joint_goal = {side_ * pan, kFolded[0], kFolded[1], kFolded[2]}, goal.grip = opening, goal.speed = 2.0, goal.cartesian = false;
  move(std::move(goal));
}

void PickNode::hand_to(const Point& tcp, double pitch, double opening, double speed) {
  srf_manipulation::MoveGroupGoal goal;
  goal.target_pose.header.frame_id = "base_link";
  goal.target_pose.pose.position = {tcp.x, tcp.y, tcp.z};
  goal.target_pose.pose.orientation = srf_engine::math::from_rpy(0.0, pitch, std::atan2(tcp.y - side_ * 0.112, tcp.x - 0.064));
  goal.grip = opening, goal.speed = speed, goal.cartesian = false;
  goal.goal_orientation_tolerance = 0.5;
  move(std::move(goal));
}

void PickNode::grip(double opening) {
  auto goal = last_;  // not the measured joints: the arm gives way a little, and would do so again each time
  goal.grip = opening, goal.speed = 1.0;
  move(std::move(goal)), wait(1.0);  // the fingers are slower than the arm says, and then they press
}

void PickNode::move(srf_manipulation::MoveGroupGoal goal) {
  last_ = goal;
  const auto handle = (side_ > 0.0 ? left_ : right_).send_goal(goal);
  while (handle->status() == srf_engine::GoalStatus::Accepted) {
    if (stopping_) handle->cancel();
    wait(0.02);
  }
  if (handle->status() == srf_engine::GoalStatus::Succeeded) return;
  const auto result = handle->result(1.0);
  const auto* said = std::any_cast<srf_manipulation::MoveGroupResult>(&result.result);
  throw std::runtime_error("the arm cannot do that: " + (said != nullptr ? said->error_msg : std::string("no answer")));
}

bool PickNode::holds() {
  const std::lock_guard<std::mutex> lock(mutex_);
  return current_ >= hold_current_.value();
}

}  // namespace chameleon
