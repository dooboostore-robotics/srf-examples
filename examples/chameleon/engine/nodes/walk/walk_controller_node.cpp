#include "engine/nodes/walk/walk_controller_node.hpp"

#include "engine/hardware/amperes.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/strings.hpp"

namespace chameleon {

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kGatherSpeed = 0.8;   // rad/s, the fastest joint
constexpr double kAsideTime = 0.93;  // of step_time, to a side
constexpr double kEasyWide = 0.08, kEasyNarrow = 0.06, kEasyWidePairs = 0.11, kEasyNarrowPairs = 0.063;  // m, the longest step the motors make in step_time
constexpr double kSlow = 0.04;         // m/s: up to here one foot at a time, also when two are chosen. So slow, two feet step on the spot and slide: it does not get to where it takes a thing
constexpr double kRiseSpeed = 0.05;    // m/s
constexpr double kGrowTime = 1.5;      // s, from the first short step to the long ones. At once: 8 A of one board
constexpr double kExpected = 0.8 * kBoardAmperes, kGlance = 0.02, kWarm = 0.1;  // A, s, s: of what it foresees, and how. The rest is for what nobody foresees
constexpr double kCarry = 0.7;  // what the motors hold of the weight: some of it the feet hold, which do not slide apart. Measured in the simulator
constexpr double kCalmSoon = 0.3, kCalmLong = 5.0, kCalmest = 0.4;  // s, s, -: how soon its steps get shorter when a board is at its limit, how slowly they grow again, and how short they get
constexpr double kBalanceTime = 0.3, kMostCatch = 0.05, kMostLevel = 0.15;  // s, m, rad: how soon it answers to the tilt, and by how much at most
constexpr double kFeelTime = 0.1;      // s: an IMU that is silent for longer does not count. It speaks 50 times a second
constexpr double kTiltSpeed = 0.6, kBounceSpeed = 0.1;  // rad/s, m/s: of body_pose
constexpr double kBelly = -0.054;      // m, the floor side of the lower plate, from the middle of the upper one
constexpr std::array<Point, 10> kLowest{{{0.133, 0.107, kBelly}, {0.133, -0.107, kBelly}, {-0.133, 0.107, kBelly}, {-0.133, -0.107, kBelly}, {0.107, 0.133, kBelly}, {0.107, -0.133, kBelly}, {-0.107, 0.133, kBelly}, {-0.107, -0.133, kBelly},
                                          {0.171, 0.045, -0.027}, {0.171, -0.045, -0.027}}};  // the corners of the lower plate, and the camera
constexpr double kClear = 0.01;        // m, that these stay above the floor when the body tilts
constexpr double kTilted = 0.03;       // rad: from here on the lidar would meet the floor nearby
constexpr double kMostSag = 0.25;      // rad
constexpr double kClosed = -0.010;     // m: the finger at its stop
constexpr double kBack = 0.05, kAside = 0.02;  // m, the body away from the leg that is an arm, and its plate free of the rear foot across: about 5 cm inside the triangle of the other three feet, also with the arm stretched out and a can in its hand
constexpr double kShiftSpeed = 0.03;   // m/s
constexpr double kOpen = 0.0175, kSnapSpeed = 0.1;  // m, m/s: a hand while it lies
constexpr double kGripSpeed = 0.04;     // m/s, one finger: faster, the first finger to touch knocks an empty can away
constexpr double kArmSpeed = 3.0;      // rad/s, of the arms while it lies
constexpr double kBegin = 1.5;         // s, in which they come from above their places into what they are told: all sixteen joints at full speed at once took 6 A of one board
constexpr double kFreeTime = 0.6;      // s: to take the weight off that foot, and to put it on again
constexpr double kOver = 0.05;         // m above its place the hand comes back, then it goes straight down
constexpr double kHalfLong = 0.285, kHalfWide = 0.21, kBeside = 0.08;  // m: the body with its feet while it walks, and what shall be free around it
constexpr double kTurning = 0.354, kStands = 0.5, kSoon = 1.5, kFastest = 0.37, kOff = 0.1;                          // m: as far as its corners reach in a turn. s: for so long the navigation gave no speed. s: to draw the legs in, and m/s. m: so far beside the middle of a passage it goes there as fast as it can
constexpr double kWide = 0.285 + kBeside, kReach = 0.55;                   // m: the same to the side with the feet out to the corners, and how far ahead and back it looks for it
constexpr double kCarries = 0.05;       // the share of the weight from which on a foot surely stands on the floor
constexpr double kNotEven = 0.02, kMostUp = 0.11, kMostDown = 0.11, kWallHigh = 0.20;  // m: higher or lower than this is no even floor any more; what it gets over from every distance (10 cm, and the camera is not exact); what the lidar sees too
constexpr double kStraight = 1.0, kMostStraight = 0.15;                    // 1/s, rad/s: back to the heading it began with
constexpr double kFeetAside = 0.25, kLooks = 0.55, kFeetAhead = 0.36, kFeetBehind = 0.24;  // m, where its feet will come
bool positive(double value) { return value > 0.0; }
bool moves(const srf_engine::msgs::Twist& twist) { return twist.linear.x != 0.0 || twist.linear.y != 0.0 || twist.angular.z != 0.0; }
}  // namespace

WalkControllerNode::WalkControllerNode(srf_engine::Context& context, srf_engine::device::Control& control, const Legs& legs, const std::array<Leg, 4>& shapes, double weight, Climb::Apart apart, std::function<void(bool)> tilted, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : ControllerNode(context, control, std::move(name), std::move(parameters)), device_(legs), shapes_(shapes), weight_(weight), tilted_(std::move(tilted)), gait_(shapes), steps_(shapes, weight - legs_weight(shapes), std::move(apart)) {
  const auto number = [&](const char* name, double value) { return declare_parameter<double>(name, value, positive); };
  const auto stride = [&](const char* name, double value, double longest) { return declare_parameter<double>(name, value, [longest](double length) { return length >= kShortestStep && length <= longest; }); };
  const GaitOptions gait;
  stand_at_start_ = declare_parameter<bool>("stand_at_start", false, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  height_ = number("height", 0.1235), sitting_height_ = number("sitting_height", 0.06);  // m, of the upper plate above the floor
  step_time_ = number("step_time", gait.step_time), swing_ = number("swing", gait.swing), step_length_ = stride("step_length", gait.step_length, kLongestStep), lift_ = number("lift", gait.lift);
  feet_ = declare_parameter<std::int64_t>("feet", 2, [](std::int64_t feet) { return feet == 1 || feet == 2; });  // that step at a time. Both may change while it walks
  shape_ = declare_parameter<std::string>("shape", "auto", [](const std::string& shape) { return shape == "narrow" || shape == "wide" || shape == "auto"; });  // where the feet go: ahead and behind, out to the corners, or to the corners where there is room
  if (const auto folder = declare_parameter<std::string>("policy_folder", "", srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value(); !folder.empty())
    if (const auto why = policy_.load(folder, learned_spec()); !why.empty()) logger().warn("%s: no learned walk in %s: %s", this->name().c_str(), folder.c_str(), why.c_str());
  which_walk_ = declare_parameter<std::string>("policy", "gait", [ready = policy_.loaded()](const std::string& policy) { return policy == "gait" || (policy == "rl" && ready); });
  speed_ = declare_parameter<double>("speed", 1.0, [](double share) { return share >= 0.3 && share <= 1.0; });  // how fast the feet move, the share of the fastest
  pairs_step_time_ = number("pairs.step_time", kPairs.step_time), pairs_swing_ = number("pairs.swing", kPairs.swing), pairs_step_length_ = stride("pairs.step_length", kLizard.step_length, kLongestPairs), pairs_lift_ = number("pairs.lift", kPairs.lift), pairs_radius_ = number("pairs.radius", kPairs.radius), pairs_ahead_ = number("pairs.ahead", kPairs.ahead);
  lean_ = number("lean", gait.lean), radius_ = number("radius", gait.radius), command_timeout_ = number("command_timeout", 0.5);
  stiffness_ = number("stiffness", kStiffness);  // N m/rad. Feet drag: smaller. The body jumps when a foot lands: larger
  spread_ = declare_parameter<double>("spread", 0.010, [](double out) { return out >= 0.0 && out <= 0.02; });  // m, how far each finger of a foot is off its stop: two points on the floor, it tilts a third less
  odometry_scale_ = number("odometry_scale", 1.0);  // of the way it believes to have walked
  sag_time_ = number("sag_time", 0.6);     // s: how fast it makes up for what is still wrong then
  for (std::size_t leg = 0; leg < 4; ++leg) {
    const std::string prefix = kLegs[leg];
    for (std::size_t i = 0; i < 4; ++i) {
      const auto joint = prefix + "_joint" + std::to_string(i + 1) + "/position";
      measured_[leg][i] = state(joint), commands_[leg][i] = ControllerNode::command(joint);
      speeds_[leg][i] = state(prefix + "_joint" + std::to_string(i + 1) + "/velocity"), currents_[leg][i] = state(prefix + "_joint" + std::to_string(i + 1) + "/effort");
      if (!measured_[leg][i] || !commands_[leg][i] || !speeds_[leg][i] || !currents_[leg][i]) throw std::runtime_error(this->name() + ": the hardware has no " + joint);
    }
    if (grippers_[leg] = ControllerNode::command(prefix + "_gripper_left_joint/position"); !grippers_[leg]) throw std::runtime_error(this->name() + ": the hardware has no gripper " + prefix);
  }
  imu_subscription_ = subscribe<srf_engine::msgs::Imu>("imu/data", [this](const srf_engine::msgs::Imu& message) {  // imu_merge: the IMUs of both boards, turned into base_link
    const auto now = srf_engine::math::to_rpy(message.orientation);
    const std::lock_guard<std::mutex> lock(mutex_);
    turning_ = {message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z};
    if (message.orientation_covariance[0] < 0.0) return;
    tilt_time_ = this->now();
    const double late = std::clamp(tilt_time_ - message.header.stamp, 0.0, 0.05);  // s, a merged one waits for the next of both boards: about 20 ms, in which a long step tilts by 2 degrees. It went on turning as it did
    tilt_ = {now.roll + turning_[0] * late, now.pitch + turning_[1] * late};
  }, srf_engine::QOS_SENSOR_DATA);
  command_subscription_ = subscribe<srf_engine::msgs::Twist>("cmd_vel", [this](const srf_engine::msgs::Twist& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    command_ = {message.linear.x, message.linear.y, message.angular.z}, climb_ = message.linear.z, command_time_ = now();
    if (moves(message)) wanted_body_ = {};
  }, srf_engine::QOS_COMMAND);
  // While it is tilted the lidar is silent, and without a scan the collision monitor lets nothing through to cmd_vel: so it gets level when the navigation wants to walk
  navigation_subscription_ = subscribe<srf_engine::msgs::Twist>("cmd_vel_nav", [this](const srf_engine::msgs::Twist& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    navigation_time_ = now();
    if (moves(message)) wanted_body_ = {}, navigation_moves_ = navigation_time_;
  }, srf_engine::QOS_COMMAND);
  teleop_subscription_ = subscribe<srf_engine::msgs::Twist>("cmd_vel_teleop", [this](const srf_engine::msgs::Twist&) {
    const std::lock_guard<std::mutex> lock(mutex_);
    teleop_time_ = now();
  }, srf_engine::QOS_COMMAND);
  pick_subscription_ = subscribe<srf_engine::msgs::Twist>("cmd_vel_pick", [this](const srf_engine::msgs::Twist&) {
    const std::lock_guard<std::mutex> lock(mutex_);
    pick_time_ = now();
  }, srf_engine::QOS_COMMAND);
  near_ = std::make_unique<Near>(*this);
  costmap_subscription_ = subscribe<srf_engine::msgs::OccupancyGrid>("local_costmap/costmap", [this](const srf_engine::msgs::OccupancyGrid& map) { on_costmap(map); }, srf_engine::QOS_LATCHED);
  floor_subscription_ = subscribe<srf_engine::msgs::PointCloud2>(kFloorTopic, [this](const srf_engine::msgs::PointCloud2& message) { on_floor(message); }, srf_engine::QOS_SENSOR_DATA);
  body_subscription_ = subscribe<srf_engine::msgs::PoseStamped>("body_pose", [this](const srf_engine::msgs::PoseStamped& message) { on_body_pose(message); }, srf_engine::QOS_COMMAND);
  arm_subscription_ = subscribe<srf_engine::msgs::JointState>("arm_joint_command", [this](const srf_engine::msgs::JointState& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < message.name.size() && i < message.position.size(); ++i) {
      if (!std::isfinite(message.position[i])) continue;
      for (std::size_t leg = 0; leg < 4; ++leg) {
        for (std::size_t k = 0; k < 4; ++k)
          if (message.name[i] == std::string(kLegs[leg]) + "_joint" + std::to_string(k + 1)) {
            lie_wanted_[leg][k] = message.position[i];
            if (leg == which_) arm_wanted_[k] = message.position[i];
          }
        if (message.name[i] != std::string(kLegs[leg]) + "_gripper_left_joint") continue;
        lie_grip_wanted_[leg] = message.position[i];
        if (leg == which_) grip_wanted_ = message.position[i];
      }
    }
  }, srf_engine::QOS_COMMAND);
  using srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse;
  stand_service_ = create_service<TriggerRequest, TriggerResponse>("stand", [this](const TriggerRequest&) { return ask(State::Walk); });
  sit_service_ = create_service<TriggerRequest, TriggerResponse>("sit", [this](const TriggerRequest&) { return ask(State::Sit); });
  lie_service_ = create_service<TriggerRequest, TriggerResponse>("lie", [this](const TriggerRequest&) { return ask(State::Lie); });
  arm_service_ = create_service<srf_engine::msgs::String, TriggerResponse>("arm", [this](const srf_engine::msgs::String& leg) { return ask_arm(leg.data); });
  if (stand_at_start_.value()) wanted_ = State::Walk;
  gait_.stand(options());
  join_loop();
}

srf_engine::msgs::TriggerResponse WalkControllerNode::ask(State wanted) {
  if (!device_.ready()) return {false, device_.e_stop_level() ? "Not while the E-STOP is on: reset it first" : "The legs have not told where they are: is the 12 V on, are both boards connected?"};
  if ((wanted == State::Arm || wanted == State::Lie) && (state_ != State::Walk || wanted_ == State::Sit)) return {false, "Stand up first"};
  if (climbing_ && wanted != State::Walk) return {false, "Not on a step: walk on to an even floor first"};
  wanted_ = wanted;
  const std::lock_guard<std::mutex> lock(mutex_);
  wanted_body_ = {};
  return {true, ""};
}

srf_engine::msgs::TriggerResponse WalkControllerNode::ask_arm(const std::string& leg) {
  const auto which = static_cast<std::size_t>(std::find(kLegs.begin(), kLegs.end(), leg) - kLegs.begin());
  if (which > 1) return {false, "Only a front leg can be an arm: FL or FR"};
  if (which != which_ && (wanted_ == State::Arm || on_three_)) return {false, "The other front leg is not a foot yet"};
  if (wanted_ != State::Arm && !on_three_) which_ = which;
  return ask(State::Arm);
}

WalkControllerNode::Body WalkControllerNode::on_three() const { return {0.0, 0.0, 0.0, 0.0, -kBack, which_ == 0 ? -kAside : kAside}; }

// The joints for these feet when the plate is moved, and the feet stay on the floor
std::array<std::optional<Angles>, 4> WalkControllerNode::solve(const std::array<Point, 4>& feet, const Body& body) const {
  const auto back = srf_engine::math::conjugate(srf_engine::math::from_rpy(body[1], body[2], body[3]));
  std::array<std::optional<Angles>, 4> out;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    const auto foot = srf_engine::math::rotate(back, srf_engine::msgs::Vector3{feet[leg][0] - body[4], feet[leg][1] - body[5], feet[leg][2] - body[0]});
    out[leg] = shapes_[leg].solve({foot.x, foot.y, foot.z});
  }
  return out;
}

void WalkControllerNode::on_body_pose(const srf_engine::msgs::PoseStamped& message) {
  const auto turn = srf_engine::math::to_rpy(message.pose.orientation);
  if (!std::isfinite(message.pose.position.z + turn.roll + turn.pitch + turn.yaw)) return;
  const double normal = height_.value();
  const Body asked{std::clamp(message.pose.position.z, limits_.min_height, limits_.max_height) - normal, std::clamp(turn.roll, limits_.min_roll, limits_.max_roll), std::clamp(turn.pitch, limits_.min_pitch, limits_.max_pitch), std::clamp(turn.yaw, limits_.min_yaw, limits_.max_yaw), 0.0, 0.0};
  std::array<Point, 4> feet{};
  for (std::size_t leg = 0; leg < 4; ++leg) feet[leg] = shapes_[leg].at(radius_.value(), -normal, toward_);
  Body body{};
  const auto over_floor = [&] {
    const auto turned = srf_engine::math::from_rpy(body[1], body[2], body[3]);
    const double tilted = std::hypot(body[1], body[2]);
    return tilted == 0.0 || std::all_of(kLowest.begin(), kLowest.end(), [&](const Point& one) { return normal + body[0] + srf_engine::math::rotate(turned, srf_engine::msgs::Vector3{one[0], one[1], one[2]}).z > kClear; });
  };
  for (int part = 20; part > 0; --part) {  // as far as all four legs reach and it does not touch the floor. 20 of 20: all of it
    for (std::size_t i = 0; i < body.size(); ++i) body[i] = asked[i] * part / 20.0;
    const auto joints = solve(feet, body);
    if (over_floor() && std::all_of(joints.begin(), joints.end(), [](const auto& one) { return one.has_value(); })) break;
    body = {};
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  wanted_body_ = body;
}

// Away from what is nearer than kBeside to the feet, whatever the navigation wants. It steers like a car: it goes along the wall and turns, or stands where it cannot turn. This walk can step aside as well.
// Between two walls that are both near: to the middle. While the navigation stands (it does where the corners of the body would hit something in a turn) it makes room for a whole turn
// The costmap and not the scan: its own legs hide from the lidar just the wall that they are about to touch. The costmap remembers it
void WalkControllerNode::on_costmap(const srf_engine::msgs::OccupancyGrid& map) {
  srf_engine::msgs::Transform here;
  try {
    here = near_->buffer.lookup_transform("base_footprint", map.header.frame_id).transform;
  } catch (const std::exception&) {
    return;  // it does not know yet where it is
  }
  bool stands, backwards;
  double ahead = kReach, back = kReach;  // m: the faster it goes, the earlier it has to draw its legs in
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    stands = navigation_time_ - navigation_moves_ > kStands, backwards = command_.x < 0.0;
    if (now() - command_time_ <= command_timeout_.value()) (command_.x > 0.0 ? ahead : back) += kSoon * std::min(std::abs(command_.x), kFastest);
  }
  std::array<double, 2> plus{}, minus{};
  const double half = is_wide() ? kWide - kBeside : kHalfWide;
  double beside = 1e9;  // m, from the middle to the side
  double left = 1e9, right = 1e9;  // the same, each side, where it goes: also what is in front of a foot
  for (std::size_t i = 0; i < map.data.size(); ++i) {
    if (map.data[i] < 100) continue;
    const double column = static_cast<double>(i % map.info.width) + 0.5, row = static_cast<double>(i / map.info.width) + 0.5;
    const auto point = srf_engine::math::apply(here, srf_engine::msgs::Point{map.info.origin.position.x + column * map.info.resolution, map.info.origin.position.y + row * map.info.resolution, 0.0});
    const std::array<double, 2> at{point.x, point.y};
    if (std::abs(at[0]) < kHalfLong || (at[0] < ahead && at[0] > -back && std::abs(at[1]) > kHalfWide)) beside = std::min(beside, std::abs(at[1]));
    if (at[0] > (backwards ? -back : -kHalfLong) && at[0] < (backwards ? kHalfLong : ahead)) (at[1] > 0.0 ? left : right) = std::min(at[1] > 0.0 ? left : right, std::abs(at[1]));
    std::array<double, 2> out{std::max(0.0, std::abs(at[0]) - kHalfLong), std::max(0.0, std::abs(at[1]) - half)};
    double far = std::hypot(out[0], out[1]), length = far;
    if (stands && far > 0.0) out = {std::abs(at[0]), std::abs(at[1])}, length = std::hypot(at[0], at[1]), far = std::max(0.0, length - kTurning);
    if (far >= kBeside) continue;
    if (length == 0.0) out = at[1] * at[1] / (half * half) > at[0] * at[0] / (kHalfLong * kHalfLong) ? std::array{0.0, 1.0} : std::array{1.0, 0.0};
    else out = {out[0] / length, out[1] / length};
    for (std::size_t k = 0; k < 2; ++k) {
      auto& side = at[k] > 0.0 ? minus[k] : plus[k];
      side = std::max(side, out[k] * (1.0 - far / kBeside));
    }
  }
  const bool passage = left + right > 2.0 * kHalfWide && left + right < 2.0 * kWide + 0.05;  // it fits through, but only narrow
  const std::lock_guard<std::mutex> lock(mutex_);
  if (now() - pick_time_ > 2.0) tight_ = passage || beside < (tight_ ? kWide + 0.05 : kWide);  // not while it goes up to a thing: that is no wall, and the feet shall not slide to other places
  middle_ = passage ? std::clamp((left - right) / 2.0 / kOff, -1.0, 1.0) / 2.0 : plus[1] - minus[1];
  roomy_ = !passage && beside > kWide + (roomy_ ? 0.07 : 0.12);  // with the legs stretched the feet are 6 cm further out
  aside_ = {plus[0] - minus[0], plus[1] - minus[1]}, aside_time_ = now();
}

void WalkControllerNode::on_floor(const srf_engine::msgs::PointCloud2& message) {
  auto read = FloorMap::read(message);
  srf_engine::msgs::Transform here;
  try {
    here = near_->buffer.lookup_transform("odom", "base_footprint").transform;
  } catch (const std::exception&) {
    return;
  }
  if (!read) return;
  Ahead now{std::make_shared<const FloorMap>(std::move(*read)), false, false, true, 0.0};
  const double yaw = srf_engine::math::to_rpy(here.rotation).yaw, c = std::cos(yaw), s = std::sin(yaw);
  const auto at = [&](double x, double y) { return now.map->at(here.translation.x + c * x - s * y, here.translation.y + s * x + c * y); };
  std::vector<double> under;
  for (double x = -0.12; x <= 0.12; x += 0.02)
    for (double y = -0.12; y <= 0.12; y += 0.02)
      if (const auto z = at(x, y)) under.push_back(*z);
  if (!under.empty()) std::nth_element(under.begin(), under.begin() + static_cast<std::ptrdiff_t>(under.size() / 2), under.end());
  const double level = under.empty() ? here.translation.z : under[under.size() / 2];
  double first = 1e9;
  for (double x = -kFeetBehind; x <= kLooks + 0.1; x += 0.02) {
    int higher = 0, lower = 0;
    double most = 0.0;
    for (double y = -kFeetAside; y <= kFeetAside; y += 0.02)
      if (const auto z = at(x, y); z && (*z < level + kWallHigh || std::abs(y) < kHalfWide)) {  // a wall beside the body is none to get over: the scan of the lidar keeps it away from that
        higher += *z > level + kNotEven, lower += *z < level - kNotEven;
        if (std::abs(*z - level) > std::abs(most)) most = *z - level;
      }
    if (higher < 2 && lower < 2) continue;  // one square alone: the camera saw something that is not there
    if (x <= kLooks) now.even = false;
    if (x < 0.1 || (x > kLooks && first > 1e8)) continue;
    now.rough = true, now.near = now.near || x <= kFeetAhead, first = std::min(first, x);
    if (x < first + 0.1 && std::abs(most) > std::abs(now.step)) now.step = most;
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  ahead_ = std::move(now);
}

double WalkControllerNode::legs_weight(const std::array<Leg, 4>& shapes) {
  double sum = 0.0;
  for (const auto& shape : shapes) sum += shape.weight({})[0];
  return sum;
}

void WalkControllerNode::tell_tilted(bool tilted) {
  if (tilted == is_tilted_) return;
  is_tilted_ = tilted;
  if (tilted_) tilted_(tilted);
}

// By what ml/rl_walk has learned: forward as fast as it is told, or standing. Anything else is for the gait, which needs even ground to begin on
void WalkControllerNode::learned(const Velocity& asked, double time) {
  double yaw = place_.yaw, x = place_.x, y = place_.y;
  try {
    const auto here = near_->buffer.lookup_transform("odom", "base_footprint").transform;
    yaw = srf_engine::math::to_rpy(here.rotation).yaw, x = here.translation.x, y = here.translation.y;
  } catch (const std::exception&) {
  }
  if (!learned_) {
    learned_ = true, line_ = yaw, next_answer_ = time;
    for (std::size_t leg = 0; leg < 4; ++leg)
      for (std::size_t i = 0; i < 4; ++i) known_.told[leg][i] = commands_[leg][i]->get();
  }
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    known_.roll = tilt_[0], known_.pitch = tilt_[1], known_.turning = turning_, seen_ = ahead_.map, wanted_body_ = {};
  }
  known_.board = {kIdleAmperes, kIdleAmperes};
  std::array<double, 4> loads{};
  for (std::size_t leg = 0; leg < 4; ++leg) {
    for (std::size_t i = 0; i < 4; ++i) {
      known_.position[leg][i] = measured_[leg][i]->get(), known_.velocity[leg][i] = speeds_[leg][i]->get(), known_.load[leg][i] = 1.8 * currents_[leg][i]->get();  // N m/A, XM430-W350
      known_.board[leg % 2] += amperes(known_.load[leg][i], known_.velocity[leg][i]);
    }
    const auto lift = shapes_[leg].lift(known_.position[leg]), droop = shapes_[leg].droop(known_.position[leg]);
    double push = 0.0, size = 0.0;
    for (std::size_t i = 1; i < 4; ++i) push -= lift[i] * (known_.load[leg][i] + droop[i]), size += lift[i] * lift[i];
    loads[leg] = std::clamp(push / size / weight_, 0.0, 1.0);  // what it carries, if it pushed straight down
  }
  measure(loads), measure_step();
  const double c = std::cos(yaw), s = std::sin(yaw);
  std::vector<double> under;
  double lowest = 1e9, highest = -1e9;  // m, the feet that carry, against the plate
  for (std::size_t leg = 0; leg < 4 && tips_; ++leg) {
    const auto& tip = (*tips_)[leg];
    if (loads[leg] <= kCarries) continue;
    lowest = std::min(lowest, tip[2]), highest = std::max(highest, tip[2]);
    if (const auto z = seen_ ? seen_->at(x + c * tip[0] - s * tip[1], y + s * tip[0] + c * tip[1]) : std::nullopt) under.push_back(*z - tip[2]);
  }
  if (!under.empty()) std::sort(under.begin(), under.end()), over_ = under[under.size() / 2];
  tell_tilted(std::hypot(known_.roll, known_.pitch) > kTilted);

  blocked_.clear();
  if (wanted_ != State::Walk || which_walk_.value() != "rl" || asked.x < 0.0 || (asked.x == 0.0 && (asked.y != 0.0 || asked.yaw != 0.0))) {
    if (highest - lowest < kNotEven) {
      learned_ = false, floor_ = std::abs(over_ - height_.value()) < kNotEven ? 0.0 : over_ - height_.value();
      tell_tilted(false);
      return gather(wanted_ == State::Sit);
    }
    blocked_ = "forward";
  }
  if (time < next_answer_) return;
  next_answer_ = std::max(next_answer_ + 1.0 / kLearnedRate, time);
  known_.speed = asked.x > 0.0 ? std::clamp(asked.x, kLearnedSlowest, kLearnedFastest) : 0.0;
  if (asked.x > 0.0) line_ += asked.yaw / kLearnedRate;
  known_.heading = std::clamp(std::remainder(yaw - line_, 2.0 * std::numbers::pi), -0.5, 0.5);
  known_.heights = learned_heights([&](double ahead, double left) -> std::optional<double> {
    const auto z = seen_ ? seen_->at(x + c * ahead - s * left, y + s * ahead + c * left) : std::nullopt;
    return z ? std::optional<double>(*z - over_) : std::nullopt;
  });
  try {
    const auto answer = policy_.run(learned_observation(known_));
    for (std::size_t i = 0; i < answer.size(); ++i) known_.told[i / 4][i % 4] = answer[i];
  } catch (const std::exception& error) {
    logger().error("learned walk: %s", error.what());  // it stays at the targets it has
  }
  for (std::size_t leg = 0; leg < 4; ++leg) {
    for (std::size_t i = 0; i < 4; ++i) commands_[leg][i]->set(known_.told[leg][i]);
    grippers_[leg]->set(kClosed);
  }
}

// Over steps: climb.hpp says where the feet go, from the map of the floor
void WalkControllerNode::climb(const Velocity& velocity, double period) {
  Ahead ahead;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    ahead = ahead_, wanted_body_ = {};
  }
  std::optional<std::array<double, 4>> shift;  // from the frame of climb.hpp to that of the map: where the plate is in both, and by how much the map is higher at the feet. Once for a cycle, when it is asked
  const auto floor = [&](double x, double y) -> std::optional<double> {
    if (!ahead.map) return std::nullopt;
    if (!shift) {
      try {
        const auto here = near_->buffer.lookup_transform("odom", "base_footprint").transform;
        const double turn = srf_engine::math::to_rpy(here.rotation).yaw - steps_.pose().yaw, c = std::cos(turn), s = std::sin(turn);
        shift = {here.translation.x - c * steps_.pose().x + s * steps_.pose().y, here.translation.y - s * steps_.pose().x - c * steps_.pose().y, turn, 0.0};
      } catch (const std::exception&) {
        return std::nullopt;
      }
      std::vector<double> higher;
      for (const auto& foot : steps_.places()) {
        const double c = std::cos((*shift)[2]), s = std::sin((*shift)[2]);
        if (const auto z = ahead.map->at((*shift)[0] + c * foot[0] - s * foot[1], (*shift)[1] + s * foot[0] + c * foot[1])) higher.push_back(*z - foot[2]);
      }
      std::sort(higher.begin(), higher.end());
      (*shift)[3] = higher.empty() ? floor_ : (higher[(higher.size() - 1) / 2] + higher[higher.size() / 2]) / 2.0;
    }
    const double c = std::cos((*shift)[2]), s = std::sin((*shift)[2]);
    const auto z = ahead.map->at((*shift)[0] + c * x - s * y, (*shift)[1] + s * x + c * y);
    return z ? std::optional<double>(*z - (*shift)[3]) : std::nullopt;
  };
  const auto& places = steps_.places();
  const auto [lowest, highest] = std::minmax({places[0][2], places[1][2], places[2][2], places[3][2]});
  if (ahead.even && highest - lowest < kNotEven && !steps_.finishing()) steps_.finish(height_.value());
  steps_.advance(period, velocity, floor);
  const auto& pose = steps_.pose();
  const auto feet = steps_.feet();
  std::array<Angles, 4> joints{};
  for (std::size_t leg = 0; leg < 4; ++leg) {
    joints[leg].fill(kNaN);
    if (const auto solved = shapes_[leg].solve(feet[leg])) joints[leg] = *solved;
  }
  blocked_ = steps_.stuck(), blocked_step_ = ahead.step;
  tell_tilted(std::hypot(pose.roll, pose.pitch) > kTilted);
  const auto loads = steps_.loads();
  command(joints, loads, period);
  measure(loads);
  if (!steps_.done()) return;
  climbing_ = false, floor_ += (places[0][2] + places[1][2] + places[2][2] + places[3][2]) / 4.0;
  if (std::abs(floor_) < kNotEven) floor_ = 0.0;  // the floor it came from
  now_height_ = height_.value(), gait_.stand(options());
  tell_tilted(false);
}

bool WalkControllerNode::is_wide() const { return shape_.value() == "wide" || (shape_.value() == "auto" && !tight_); }

// A leg in the air goes after its targets as a motor does. One on the floor moves with the body: it carries its share, and that fast
double WalkControllerNode::foresee(const Velocity& velocity, const GaitOptions& options) const {
  auto gait = gait_;
  std::array<std::array<MotorAhead, 4>, 4> motors{};
  std::array<Angles, 4> last{};
  double most = 0.0;
  for (double time = 0.0; time < 2.0 * options.step_time + kWarm; time += kGlance) {
    gait.advance(kGlance, velocity, options);
    const auto solved = solve(gait.feet(now_height_), body_);
    const auto loads = gait.loads();
    std::array<double, 2> takes{kIdleAmperes, kIdleAmperes};
    for (std::size_t leg = 0; leg < 4; ++leg) {
      if (!solved[leg]) continue;
      const auto& q = *solved[leg];
      if (time == 0.0) last[leg] = q;
      const auto lift = shapes_[leg].lift(q), droop = shapes_[leg].droop(q);
      for (std::size_t i = 0; i < 4; ++i) {
        auto& motor = motors[leg][i];
        if (const double speed = (q[i] - last[leg][i]) / kGlance; loads[leg] > 0.0 || time == 0.0) motor = {{q[i], speed}, q[i], speed, -kCarry * weight_ * loads[leg] * lift[i]};
        else motor.go(q[i] - droop[i] / kStiffness, -droop[i], kGlance);
        takes[leg % 2] += amperes(motor.push, motor.speed);
      }
      last[leg] = q;
    }
    if (time > kWarm) most = std::max({most, takes[0], takes[1]});
  }
  return most;
}

GaitOptions WalkControllerNode::options(const Velocity& wanted) const {
  const double fast = std::hypot(wanted.x, wanted.y) + 0.3 * std::abs(wanted.yaw);  // 0.3 m: from the middle to a foot
  GaitOptions options{step_time_.value(), swing_.value(), step_length_.value(), lift_.value(), lean_.value(), radius_.value(), toward_};
  if (feet_.value() == 2 && (fast == 0.0 || fast > kSlow)) options.step_time = pairs_step_time_.value(), options.swing = pairs_swing_.value(), options.step_length = pairs_step_length_.value(), options.lift = pairs_lift_.value(), options.ahead = pairs_ahead_.value(), options.pairs = true;
  // The joints turn far enough for much longer steps, but not fast enough: from some length on a step takes longer as well, and the foot goes higher
  const double narrow = (toward_ - GaitOptions{}.toward) / (kNarrow - GaitOptions{}.toward);
  const double longest = options.pairs ? kQuickPairs : kLongestStep;
  options.step_length = std::min(options.step_length, longest + (kLongestNarrow - longest) * narrow);
  if (options.pairs && std::abs(wanted.y) > 0.2 * std::abs(wanted.x)) options.step_length = std::min(options.step_length, std::abs(wanted.x) > 0.2 * std::abs(wanted.y) ? kLongestDiagonal : kLongestAside), options.step_time *= kAsideTime;
  const double easy_wide = options.pairs ? kEasyWidePairs : kEasyWide, easy_narrow = options.pairs ? kEasyNarrowPairs : kEasyNarrow;
  if (options.pairs && fast > 0.0) options.radius = pairs_radius_.value() + (options.radius - pairs_radius_.value()) * narrow;  // standing, the feet are further out
  const double longer = options.step_length / (easy_wide + (easy_narrow - easy_wide) * narrow) - 1.0;
  options.step_time *= 1.0 + std::max(0.0, longer) * (options.pairs ? 0.4 + 0.6 * narrow : 1.0);  // two feet at a time: in more than 0.24 s the body rocks
  options.lift = std::max(options.lift, options.step_length / 4.0);
  if (lizard_ && options.pairs) {
    const double standing = options.radius;
    options = kLizard, options.step_length = pairs_step_length_.value();
    const double x = std::abs(wanted.x), y = std::abs(wanted.y), around = fast > 0.0 ? std::min(1.0, 2.0 * std::abs(wanted.yaw) / fast) : 0.0;  // 1: a turn with a radius of 1.7 m, or less
    options.step_length = std::min(options.step_length, kLongestPairs + (kLizardTurning - kLongestPairs) * around);
    if (!feels_) options.step_length = std::min(options.step_length, kLizardBlind);
    if (ends_) {
      options.toward = toward_, options.radius = fast > 0.0 ? kEndsRadius : standing, options.step_length = std::min(options.step_length, kLizardEnds);
    } else if (y > 0.1 * x || x < 0.15 * std::abs(wanted.yaw)) {
      options.toward = GaitOptions{}.toward, options.radius = kAsideRadius;
      options.step_length = std::min(options.step_length, (x > 0.25 * y && y > 0.25 * x) || gait_.angle() < 0.95 * options.toward ? kLizardDiagonal : kLizardAside);
    }
    if (!ends_) options.step_length = std::min(options.step_length, kLizardEnds + (kLongestPairs - kLizardEnds) * long_), options.radius = kEndsRadius + (options.radius - kEndsRadius) * long_;
    options.step_time += kLizardLonger * options.step_length;
  }
  options.step_time /= speed_.value();  // the feet, and so the motors, are slower. The steps stay as long
  return options;
}

// Joint by joint to the feet at their places, at the height the body has now: nobody knows the way the feet were, so they may scrape a little
void WalkControllerNode::gather(bool sit) {
  double height = 0.0, most = 0.0;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    for (std::size_t i = 0; i < 4; ++i) from_[leg][i] = measured_[leg][i]->get();
    height -= shapes_[leg].tip(from_[leg])[2] / 4.0;
  }
  now_height_ = std::clamp(height, sitting_height_.value(), height_.value());
  if (sit && state_ == State::Limp) now_height_ = sitting_height_.value();
  gait_.stand(options());
  const auto feet = gait_.feet(now_height_);
  for (std::size_t leg = 0; leg < 4; ++leg) {
    to_[leg] = shapes_[leg].solve(feet[leg]).value_or(from_[leg]);
    for (std::size_t i = 0; i < 4; ++i) most = std::max(most, std::abs(to_[leg][i] - from_[leg][i]));
  }
  phase_ = 0.0, gather_time_ = std::max(0.2, 1.5 * most / kGatherSpeed);  // 1.5: the middle of a smooth step is that much faster
  state_ = State::Gather;
}

// The motors are springs: under the weight of the body they stay behind by a few degrees, the body tilts, and a foot that shall be in the air drags along the floor.
// So each joint is told to go further by what its share of the weight will bend it. Of what is still wrong then a foot makes up for half, and only an arm for all of it:
// feet stick to the floor a little beside their places, and to push on until every joint is right sets the legs against each other (two of them carried it all, with 3.8 A of one board, just to stand). The slow walk of climb.hpp takes over where each foot really came down, so while it moves it makes up for all of it
void WalkControllerNode::command(const std::array<Angles, 4>& joints, const std::array<double, 4>& loads, double period) {
  for (std::size_t leg = 0; leg < 4; ++leg) {
    const auto lift = shapes_[leg].lift(joints[leg]), droop = shapes_[leg].droop(joints[leg]);
    const double hangs = std::max(lying_, leg == which_ ? free_ : 0.0);
    for (std::size_t i = 0; i < 4; ++i) {
      if (std::isfinite(joints[leg][i])) sag_[leg][i] = std::clamp(sag_[leg][i] + (joints[leg][i] - measured_[leg][i]->get() - (climbing_ && !steps_.standing() ? 0.0 : 1.0 - hangs) * sag_[leg][i]) * period / sag_time_.value(), -kMostSag, kMostSag);
      commands_[leg][i]->set(joints[leg][i] + sag_[leg][i] - (weight_ * loads[leg] * lift[i] + hangs * droop[i]) / stiffness_.value());
    }
    grippers_[leg]->set(!std::isfinite(joints[leg][0]) ? kNaN : lying_ > 0.0 ? lie_grip_[leg] : leg == which_ && free_ >= 1.0 ? grip_ : kClosed + spread_.value());
  }
}

void WalkControllerNode::update(double time, double period) {
  if (!device_.ready() || state_ == State::Limp) {
    Angles nothing;
    nothing.fill(kNaN);
    sag_ = {}, body_ = {}, tips_.reset(), free_ = back_ = lying_ = 0.0, on_three_ = false;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      wanted_body_ = {};
    }
    command({nothing, nothing, nothing, nothing}, {}, period);
    climbing_ = learned_ = false;
    if (!device_.ready()) {
      if (state_ != State::Limp) wanted_ = State::Limp;  // it has walked: not again by itself
      state_ = State::Limp, gait_.stand(options());
    } else if (wanted_ != State::Limp) {
      gather(wanted_ == State::Sit);
    }
    publish_odometry(time);
    return;
  }
  if (state_ == State::Gather) {
    phase_ = std::min(1.0, phase_ + period / gather_time_);
    const double t = phase_ * phase_ * (3.0 - 2.0 * phase_);
    auto joints = from_;
    auto loads = gait_.loads();
    for (auto& load : loads) load *= t;
    for (std::size_t leg = 0; leg < 4; ++leg)
      for (std::size_t i = 0; i < 4; ++i) joints[leg][i] += (to_[leg][i] - from_[leg][i]) * t;
    command(joints, loads, period);
    if (phase_ >= 1.0) state_ = State::Walk;
    publish_odometry(time);
    return;
  }
  if (lying_ > 0.0 || (wanted_ == State::Lie && gait_.standing() && free_ == 0.0 && body_ == Body{} && now_height_ == sitting_height_.value())) return lie(period), publish_odometry(time);
  const double goal = wanted_ == State::Sit || wanted_ == State::Lie ? sitting_height_.value() : height_.value();
  const bool arm = wanted_ == State::Arm;
  bool driven = false;
  Velocity velocity;
  Body body;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (wanted_ != State::Walk) wanted_body_ = {};
    if (wanted_ == State::Walk && climb_ != 0.0 && time - command_time_ <= command_timeout_.value())  // as with a drone: up and down, standing
      wanted_body_ = {std::clamp(wanted_body_[0] + climb_ * period, limits_.min_height - height_.value(), limits_.max_height - height_.value())};
    body = arm || free_ > 0.0 ? on_three() : wanted_body_;
    driven = time - teleop_time_ <= command_timeout_.value();
    const bool level = body_ == Body{}, up = wanted_ == State::Walk && now_height_ > height_.value() - 0.02;
    if (level && up && time - command_time_ <= command_timeout_.value()) velocity = command_;
    if (level && up && !arm && time - navigation_time_ <= command_timeout_.value() && time - aside_time_ <= command_timeout_.value()) {
      const double top = Gait::top_speed(options(velocity));
      velocity.x = std::clamp(velocity.x, -top, top) + aside_[0] * top, velocity.y += aside_[1] * top;
    } else if (driven && std::abs(floor_) < kNotEven && std::abs(velocity.x) > std::abs(velocity.y) && time - aside_time_ <= command_timeout_.value()) {
      velocity.y += middle_ * Gait::top_speed(options(velocity));  // a person drives, and not on top of a step, where its edges look like walls: to the middle of a passage, or past something. Only to the side: how near to what is ahead is theirs
    }
  }
  {
    Velocity asked;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      if (time - command_time_ <= command_timeout_.value()) asked = command_;
    }
    const bool begins = which_walk_.value() == "rl" && wanted_ == State::Walk && driven && asked.x > 0.0 && !climbing_ && free_ == 0.0 && body_ == Body{} && gait_.standing() && std::abs(now_height_ - height_.value()) < 1e-3;
    if (learned_ || begins) return learned(asked, time), publish_odometry(time);
  }
  if (!driven || climbing_ || velocity.x == 0.0 || velocity.yaw != 0.0) heading_.reset();
  else try {  // straight on is straight on: with long steps the feet slip, and it turns by some degrees in a metre. The IMU knows
    const double yaw = srf_engine::math::to_rpy(near_->buffer.lookup_transform("odom", "base_footprint").transform.rotation).yaw;
    if (!heading_) heading_ = yaw;
    velocity.yaw = std::clamp(kStraight * std::remainder(*heading_ - yaw, 2.0 * std::numbers::pi), -kMostStraight, kMostStraight);
  } catch (const std::exception&) {
  }
  if (!climbing_) blocked_.clear();
  if (wanted_ == State::Walk && driven && free_ == 0.0 && velocity.x > 0.0 && !climbing_) {
    const std::lock_guard<std::mutex> lock(mutex_);
    const bool too_much = ahead_.step > kMostUp || ahead_.step < -kMostDown;
    if (ahead_.rough && (ahead_.near || !too_much)) {
      if (too_much) blocked_ = "step", blocked_step_ = ahead_.step;
      velocity = {0.0, too_much ? velocity.y : 0.0, too_much ? velocity.yaw : 0.0};
      if (blocked_.empty()) toward_ = GaitOptions{}.toward;
      climbing_ = blocked_.empty() && gait_.standing() && gait_.angle() == toward_ && body_ == Body{} && std::abs(now_height_ - height_.value()) < 1e-3;
      if (climbing_) plate_ = now_height_, steps_.begin({place_.x, place_.y, place_.yaw}, now_height_, gait_.feet(now_height_));
    }
  }
  if (climbing_) {
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      velocity = driven && time - command_time_ <= command_timeout_.value() ? command_ : Velocity{};
    }
    climb(velocity, period);
    measure_step();
    publish_odometry(time);
    return;
  }
  if (body_ == Body{}) toward_ = !blocked_.empty() ? toward_ : arm ? GaitOptions{}.toward : velocity.x != 0.0 || velocity.y != 0.0 || velocity.yaw != 0.0 ? is_wide() ? GaitOptions{}.toward : kNarrow : toward_;  // wide where three legs carry it
  // The walk of a lizard: a person drives (not the navigation, the pick node or a dance), there is room, and the legs are out again after a narrow way. First it gets up, with short steps
  double wanted_speed = std::hypot(velocity.x, velocity.y) + 0.3 * std::abs(velocity.yaw);
  bool tall = wanted_ == State::Walk && feet_.value() == 2 && wanted_speed > kSlow && is_wide() && toward_ == GaitOptions{}.toward && roomy_ && driven && ((lizard_ && !ends_) || gait_.angle() < GaitOptions{}.toward + 0.05);
  if (tall && !lizard_ && !gait_.standing()) tall = false, velocity = {}, wanted_speed = 0.0;  // out of its short quick steps: the feet come together first. Straight on a board takes half as much again
  lizard_ = tall || (lizard_ && now_height_ > goal + 0.005), ends_ = !tall;
  long_ = tall ? std::min(1.0, long_ + period / kGrowTime) : 0.0;
  std::array<double, 2> tilt;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    feels_ = now() - tilt_time_ < kFeelTime;
    balance_ = std::clamp(balance_ + (lizard_ && feels_ ? period : -period) / kBalanceTime, 0.0, 1.0);
    tilt = {balance_ * tilt_[0], balance_ * tilt_[1]};
  }
  gait_.catch_at(std::clamp(kCatch * tilt[1], -kMostCatch, kMostCatch), std::clamp(-kCatch * tilt[0], -kMostCatch, kMostCatch));
  calm_ = std::clamp(calm_ + (device_.eased() < 1.0 ? -period / kCalmSoon : period / kCalmLong), kCalmest, 1.0);
  auto asked = options(velocity);
  asked.step_length *= calm_;
  if (wanted_speed > 0.0 && gait_.decides(period)) {  // before every step: does it fit?
    auto trial = asked;
    while (foresee(velocity, trial) > kExpected && trial.step_length > kShortestStep) trial.step_length *= 0.85;
    fits_ = trial.step_length;
  }
  asked.step_length = std::min(asked.step_length, fits_);
  gait_.advance(period, velocity, asked);
  const auto was = body_;
  if (free_ == 0.0 && (tall || gait_.standing() || now_height_ > height_.value())) now_height_ += std::clamp((tall ? kLizardHeight : goal) - now_height_, -kRiseSpeed * period, kRiseSpeed * period);
  if (gait_.standing()) {
    for (std::size_t i = 0; i < body_.size(); ++i) {
      const double most = (i == 0 ? kBounceSpeed : i < 4 ? kTiltSpeed : kShiftSpeed) * period;
      body_[i] += std::clamp(body[i] - body_[i], -most, most);
    }
  }
  tell_tilted(std::hypot(body_[1], body_[2]) > kTilted);
  auto balanced = body_;
  for (std::size_t i = 0; i < 2; ++i) balanced[1 + i] -= std::clamp(kLevel * tilt[i], -kMostLevel, kMostLevel);
  const auto solved = solve(gait_.feet(now_height_), balanced);
  std::array<Angles, 4> joints{};
  for (std::size_t leg = 0; leg < 4; ++leg) {
    joints[leg].fill(kNaN);  // out of reach (only with other parameters than these): that leg waits
    if (solved[leg]) joints[leg] = *solved[leg];
  }
  if (arm || free_ > 0.0) free_arm(arm, body, joints, period);
  auto loads = gait_.loads();
  if (gait_.standing()) {
    auto feet = gait_.feet(0.0);
    for (auto& foot : feet) foot[0] -= body_[4], foot[1] -= body_[5];
    std::array<double, 4> give{1.0, 1.0, 1.0, 1.0};
    give[which_] = 1.0 - free_;
    loads = Gait::share(feet, give);
  }
  still_ = body_ == was;
  command(joints, loads, period);
  measure(loads);
  measure_step();
  publish_odometry(time);
}

// The body is on the floor: the weight goes off all four feet, they go up a little, then they are arms. Back: to above their places, and down as from any other pose
void WalkControllerNode::lie(double period) {
  const bool stay = wanted_ == State::Lie;
  const auto feet = gait_.feet(now_height_);
  auto over = lie_;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    if (lying_ == 0.0) lie_[leg] = shapes_[leg].solve(feet[leg]).value_or(lie_[leg]), lie_grip_[leg] = kClosed + spread_.value();
    over[leg] = shapes_[leg].solve({feet[leg][0], feet[leg][1], feet[leg][2] + kOver}).value_or(lie_[leg]);
  }
  auto wanted = over;
  std::array<double, 4> grips;
  grips.fill(kClosed + spread_.value());
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!stay || lying_ < 1.0) lie_wanted_ = over, lie_grip_wanted_ = grips;  // what was said before does not count
    wanted = lie_wanted_, grips = lie_grip_wanted_;
  }
  tell_tilted(true);  // the arms are in the way of the lidar
  tips_.reset();  // no feet: they do not tell where it goes
  std::array<double, 4> loads = gait_.loads();
  for (double& load : loads) load *= 1.0 - lying_;
  double off = 0.0;
  begun_ = stay && lying_ >= 1.0 ? std::min(1.0, begun_ + period / kBegin) : 0.0;
  if (stay)
    for (std::size_t leg = 0; leg < 4; ++leg)
      for (std::size_t i = 0; i < 4; ++i) wanted[leg][i] = over[leg][i] + (wanted[leg][i] - over[leg][i]) * begun_ * begun_ * (3.0 - 2.0 * begun_);
  const double most = (stay ? kArmSpeed : kGatherSpeed) * period;
  for (std::size_t leg = 0; leg < 4 && lying_ >= 1.0; ++leg) {
    for (std::size_t i = 0; i < 4; ++i) lie_[leg][i] += std::clamp(wanted[leg][i] - lie_[leg][i], -most, most), off = std::max(off, std::abs(wanted[leg][i] - lie_[leg][i]));
    lie_grip_[leg] += std::clamp(std::clamp(grips[leg], kClosed, kOpen) - lie_grip_[leg], -kSnapSpeed * period, kSnapSpeed * period);
  }
  lying_ = std::min(1.0, lying_ + period / kFreeTime);
  still_ = false;
  command(lie_, loads, period);
  if (stay || lying_ < 1.0 || off > 0.0) return;
  lying_ = 0.0, sag_ = {};
  gather(true);
}

// How the plate has moved since the last cycle: the feet on the floor stay where they are, so it is what the measured joints say of them, the other way round. Not what the walk was told: the real steps come out longer.
// Feet slip, always by the same share: of 95 cm the joints tell 86 to 87 with one foot at a time, 80 with two, 90 over steps. Measured in the simulator, and made up for here. On the real floor: walk 1 m, and set odometry_scale
void WalkControllerNode::measure(const std::array<double, 4>& loads) {
  const bool pairs = gait_.pairs() && !climbing_;
  std::array<double, 2> tilt{steps_.pose().roll, steps_.pose().pitch};
  if (climbing_ || learned_) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (now() - tilt_time_ < kFeelTime) tilt = tilt_;
  }
  const auto level = climbing_ || learned_ ? srf_engine::math::from_rpy(tilt[0], tilt[1], 0.0) : srf_engine::math::from_rpy(body_[1], body_[2], 0.0);
  std::array<Point, 4> now{};
  for (std::size_t leg = 0; leg < 4; ++leg) {
    Angles joints{};
    for (std::size_t i = 0; i < 4; ++i) joints[i] = measured_[leg][i]->get();
    const auto tip = shapes_[leg].tip(joints);
    const auto at = srf_engine::math::rotate(level, srf_engine::msgs::Vector3{tip[0], tip[1], tip[2]});
    now[leg] = {at.x, at.y, at.z};
  }
  if (climbing_) {
    double high = 0.0, feet = 0.0;
    for (std::size_t leg = 0; leg < 4; ++leg)
      if (loads[leg] > kCarries) high += steps_.places()[leg][2] - now[leg][2], feet += 1.0;
    if (feet > 0.0) plate_ = high / feet;
    const double c = std::cos(steps_.pose().yaw), s = std::sin(steps_.pose().yaw);
    auto feet_now = now;
    for (auto& foot : feet_now) foot = {steps_.pose().x + c * foot[0] - s * foot[1], steps_.pose().y + s * foot[0] + c * foot[1], plate_ + foot[2]};
    steps_.feel(feet_now, {steps_.pose().x, steps_.pose().y, plate_, tilt[0], tilt[1], steps_.pose().yaw});
  }
  const auto last = std::exchange(tips_, now);
  if (!last) return;
  const bool fl_rr = now[0][2] + now[3][2] < now[1][2] + now[2][2];  // two at a time: the lower two are on the floor, however the body tilts. The motors are late, so not what the gait says
  std::array<double, 4> weight{}, x{}, y{}, dx{}, dy{};  // where each foot was between the two, and its way, seen from the plate
  double all = 0.0, mx = 0.0, my = 0.0, mdx = 0.0, mdy = 0.0, turn = 0.0, size = 0.0;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    x[leg] = (now[leg][0] + (*last)[leg][0]) / 2.0, y[leg] = (now[leg][1] + (*last)[leg][1]) / 2.0, dx[leg] = now[leg][0] - (*last)[leg][0], dy[leg] = now[leg][1] - (*last)[leg][1];
    weight[leg] = loads[leg] * loads[leg] * loads[leg];  // a foot that hardly carries may be about to leave the floor
    if (pairs) weight[leg] = (leg == 0 || leg == 3) == fl_rr ? 1.0 : 0.0;
    all += weight[leg];
    mx += weight[leg] * x[leg], my += weight[leg] * y[leg], mdx += weight[leg] * dx[leg], mdy += weight[leg] * dy[leg];
  }
  mx /= all, my /= all, mdx /= all, mdy /= all;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    const double px = x[leg] - mx, py = y[leg] - my;
    turn -= weight[leg] * (px * (dy[leg] - mdy) - py * (dx[leg] - mdx)), size += weight[leg] * (px * px + py * py);
  }
  turn /= size;
  std::vector<double> forward, aside;  // the way of the plate, as each foot says. Not one that carries nothing: it is in the air, or has just landed
  for (std::size_t leg = 0; leg < 4; ++leg)
    if (loads[leg] > kCarries) forward.push_back(-dx[leg] + turn * y[leg]), aside.push_back(-dy[leg] - turn * x[leg]);
  const auto middle = [](std::vector<double>& all) {
    std::sort(all.begin(), all.end());
    return all.empty() ? 0.0 : (all[(all.size() - 1) / 2] + all[all.size() / 2]) / 2.0;
  };
  double ahead = middle(forward), left = middle(aside);
  if (pairs) ahead = -mdx + turn * my, left = -mdy - turn * mx;  // two in the air: what those that carry say
  const double more = odometry_scale_.value() * (climbing_ ? 1.05 : pairs ? 1.18 : 1.10);
  ahead *= more, left *= more;
  const double yaw = place_.yaw + turn / 2.0;
  place_.x += std::cos(yaw) * ahead - std::sin(yaw) * left, place_.y += std::sin(yaw) * ahead + std::cos(yaw) * left, place_.yaw += turn;
}

// A front leg between foot and arm. The weight goes off it only when the body is over the other three
void WalkControllerNode::free_arm(bool arm, const Body& wanted, std::array<Angles, 4>& joints, double period) {
  const Angles foot = joints[which_];
  if (arm) {
    back_ = 0.0;
    const bool was = free_ >= 1.0;
    if (free_ > 0.0 || (gait_.standing() && body_ == wanted && std::abs(now_height_ - height_.value()) < 1e-3)) free_ = std::min(1.0, free_ + period / kFreeTime);
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!was) arm_wanted_ = foot, grip_wanted_ = kClosed + spread_.value();  // what was said before it was an arm does not count
    if (!was) grip_ = kClosed + spread_.value();
    arm_ = arm_wanted_, grip_ += std::clamp(grip_wanted_ - grip_, -kGripSpeed * period, kGripSpeed * period);
  } else {  // to above its place, straight down, then it carries again
    if (back_ == 0.0) {
      double most = 0.0;
      arm_from_ = arm_;
      for (std::size_t i = 0; i < 4; ++i) most = std::max(most, std::abs(foot[i] - arm_from_[i]));
      back_time_ = std::max(0.3, 1.5 * most / kGatherSpeed), grip_ = kClosed + spread_.value();
    }
    back_ += period;
    const double over = std::min(1.0, back_ / back_time_), down = std::clamp((back_ - back_time_) / kFreeTime, 0.0, 1.0), t = over * over * (3.0 - 2.0 * over);
    auto place = shapes_[which_].tip(foot);
    place[2] += kOver * (1.0 - down * down * (3.0 - 2.0 * down));
    const auto at = shapes_[which_].solve(place).value_or(foot);
    for (std::size_t i = 0; i < 4; ++i) arm_[i] = arm_from_[i] + (at[i] - arm_from_[i]) * t;
    if (down >= 1.0) free_ = std::max(0.0, free_ - period / kFreeTime);
    if (free_ == 0.0) back_ = 0.0;
  }
  on_three_ = free_ > 0.0;
  joints[which_] = arm_;
}

// How far the front left foot is from where it stood before, each time it leaves the floor: what the joints say, not what was asked for
void WalkControllerNode::measure_step() {
  const bool air = (climbing_ ? steps_.loads() : gait_.loads())[0] == 0.0;
  if ((climbing_ ? steps_.standing() : gait_.standing()) || !tips_) stood_.reset(), stepped_ = 0.0;
  else if (air && !air_) {
    const auto& tip = (*tips_)[0];
    const double c = std::cos(place_.yaw), s = std::sin(place_.yaw);
    const std::array<double, 2> at{place_.x + c * tip[0] - s * tip[1], place_.y + s * tip[0] + c * tip[1]};
    if (stood_) stepped_ = std::hypot(at[0] - (*stood_)[0], at[1] - (*stood_)[1]);
    stood_ = at;
  }
  air_ = air;
}

void WalkControllerNode::publish_walk(double time) {
  if (time - last_walk_ < 0.5 - 1e-9) return;
  const double since = time - std::exchange(last_walk_, time);
  const auto last = std::exchange(walked_, place_);
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = time;
  srf_engine::msgs::DiagnosticStatus status;
  status.name = "Walk", status.message = said_;
  status.values = {{"step_length", srf_engine::strings::fixed(stepped_, 3)}, {"speed", srf_engine::strings::fixed(std::hypot(place_.x - last.x, place_.y - last.y) / since, 3)}, {"learned", policy_.loaded() ? "ready" : "none"}, {"shape", learned_ ? "rl" : climbing_ ? "climb" : is_wide() ? "wide" : "narrow"}, {"blocked", blocked_}, {"step", srf_engine::strings::fixed(blocked_step_, 2)}};
  array.status.push_back(std::move(status));
  publish("diagnostics", std::move(array));
}

void WalkControllerNode::publish_state() {
  const bool still = gait_.standing() && still_ && !climbing_ && !learned_;
  const char* now = state_ == State::Limp ? "limp" : state_ == State::Gather ? "changing"
      : lying_ > 0.0 || wanted_ == State::Lie ? (wanted_ == State::Lie && lying_ >= 1.0 ? "lying" : "changing")
      : free_ > 0.0 || wanted_ == State::Arm || body_[4] != 0.0 ? (wanted_ == State::Arm && free_ >= 1.0 ? "arm" : "changing")
      : !gait_.standing() || climbing_ || learned_ ? "walking" : std::abs(now_height_ - (wanted_ == State::Sit ? sitting_height_ : height_).value()) > 1e-3 || !still ? "changing" : wanted_ == State::Sit ? "sitting" : "standing";
  if (said_ == now) return;
  said_ = now;
  publish("legs_state", srf_engine::msgs::String{said_}, srf_engine::QOS_LATCHED);
}

void WalkControllerNode::publish_odometry(double time) {
  if (time - last_odometry_ < 0.02 - 1e-9) return;
  const double since = time - std::exchange(last_odometry_, time);
  publish_state();
  // How fast: over all of that time. The boards bring new angles less often than the control loop runs
  const auto last = std::exchange(said_place_, place_);
  const double yaw = (last.yaw + place_.yaw) / 2.0, x = (place_.x - last.x) / since, y = (place_.y - last.y) / since;
  srf_engine::msgs::Odometry odometry;
  odometry.header.stamp = time, odometry.header.frame_id = "odom", odometry.child_frame_id = "base_footprint";
  odometry.pose.pose.position = {place_.x, place_.y, (learned_ ? over_ - height_.value() : floor_) + (learned_ ? 0.0 : climbing_ ? plate_ - height_.value() : state_ == State::Walk ? now_height_ + body_[0] - height_.value() : 0.0)};  // z: the frame under the plate goes up and down with it
  odometry.pose.pose.orientation = srf_engine::math::from_yaw(place_.yaw);
  odometry.twist.twist.linear.x = std::cos(yaw) * x + std::sin(yaw) * y, odometry.twist.twist.linear.y = -std::sin(yaw) * x + std::cos(yaw) * y, odometry.twist.twist.angular.z = (place_.yaw - last.yaw) / since;
  for (const std::size_t i : {0, 7, 14, 21, 28, 35}) odometry.pose.covariance[i] = 0.01, odometry.twist.covariance[i] = 0.001;  // feet slip more than wheels
  publish("odom", std::move(odometry), srf_engine::QOS_DEFAULT);
  publish_body(time);
  publish_walk(time);
}

// Where the plate is over the feet, from the measured joints. While it walks one foot is in the air: then only the height it is told
void WalkControllerNode::publish_body(double time) {
  if (time - last_body_ < 0.1 - 1e-9 || !device_.ready()) return;
  last_body_ = time;
  srf_engine::msgs::PoseStamped out;
  out.header.stamp = time, out.header.frame_id = "base_footprint", out.pose.position.z = now_height_;
  if (climbing_) {
    out.pose.position.z = plate_, out.pose.orientation = srf_engine::math::from_rpy(steps_.pose().roll, steps_.pose().pitch, 0.0);
  } else if (gait_.standing() && free_ == 0.0 && lying_ == 0.0) {
    std::array<Point, 4> tips{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
      Angles now{};
      for (std::size_t i = 0; i < 4; ++i) now[i] = measured_[leg][i]->get();
      tips[leg] = shapes_[leg].tip(now);
    }
    const auto across = [&](std::size_t to, std::size_t from) { return Point{tips[to][0] - tips[from][0], tips[to][1] - tips[from][1], tips[to][2] - tips[from][2]}; };
    const Point a = across(1, 2), b = across(0, 3);  // the diagonals: the floor
    Point up{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    const double length = std::hypot(up[0], up[1], up[2]);
    double height = 0.0;
    for (std::size_t i = 0; i < 3; ++i) {
      up[i] /= length;
      for (const auto& tip : tips) height -= up[i] * tip[i] / 4.0;
    }
    const double roll = std::atan2(up[1], up[2]), pitch = -std::asin(std::clamp(up[0], -1.0, 1.0));
    const auto level = srf_engine::math::rotate(srf_engine::math::from_rpy(roll, pitch, 0.0), srf_engine::msgs::Vector3{b[0], b[1], b[2]});
    const auto feet = gait_.feet(0.0);
    const double yaw = std::remainder(std::atan2(feet[0][1] - feet[3][1], feet[0][0] - feet[3][0]) - std::atan2(level.y, level.x), 2.0 * std::numbers::pi);
    out.pose.position.z = height, out.pose.orientation = srf_engine::math::from_rpy(roll, pitch, yaw);
  }
  publish("body_pose_state", std::move(out), srf_engine::QOS_DEFAULT);
}

}  // namespace chameleon
