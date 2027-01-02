#include "engine/walk/walk_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <string>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"

namespace chameleon {

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kGatherSpeed = 0.8;   // rad/s, the fastest joint
constexpr double kEasyWide = 0.08, kEasyNarrow = 0.06;  // m, the longest step the motors make in step_time
constexpr double kSlow = 0.04;         // m/s: up to here one foot at a time, also when two are chosen. So slow, two feet step on the spot and slide: it does not get to where it takes a thing
constexpr double kRiseSpeed = 0.05;    // m/s
constexpr double kTiltSpeed = 0.6, kBounceSpeed = 0.1;  // rad/s, m/s: of body_pose
constexpr double kHighest = 0.20, kMostTilt = 0.26, kMostTwist = 0.44;  // m, rad: of body_pose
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
constexpr double kWide = 0.285 + kBeside, kReach = 0.55;                   // m: the same to the side with the feet out to the corners, and how far ahead and back it looks for it
bool positive(double value) { return value > 0.0; }
bool moves(const srf_engine::msgs::Twist& twist) { return twist.linear.x != 0.0 || twist.linear.y != 0.0 || twist.angular.z != 0.0; }
}  // namespace

bool WalkController::on_init(srf_control::ControllerContext& context) {
  if (!Controller::on_init(context)) return false;
  auto& node = *context.node;
  const auto number = [&](const char* name, double value) { return node.declare_parameter<double>(context.name + "." + name, value, positive); };
  const auto stride = [&](const char* name, double value) { return node.declare_parameter<double>(context.name + "." + name, value, [](double length) { return length >= kShortestStep && length <= kLongestStep; }); };
  const GaitOptions gait;
  stand_at_start_ = node.declare_parameter<bool>(context.name + ".stand_at_start", false, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true});
  height_ = number("height", 0.1235), sitting_height_ = number("sitting_height", 0.06);  // m, of the upper plate above the floor
  step_time_ = number("step_time", gait.step_time), swing_ = number("swing", gait.swing), step_length_ = stride("step_length", gait.step_length), lift_ = number("lift", gait.lift);
  feet_ = node.declare_parameter<std::int64_t>(context.name + ".feet", 2, [](std::int64_t feet) { return feet == 1 || feet == 2; });  // that step at a time. Both may change while it walks
  shape_ = node.declare_parameter<std::string>(context.name + ".shape", "auto", [](const std::string& shape) { return shape == "narrow" || shape == "wide" || shape == "auto"; });  // where the feet go: ahead and behind, out to the corners, or to the corners where there is room
  speed_ = node.declare_parameter<double>(context.name + ".speed", 1.0, [](double share) { return share >= 0.3 && share <= 1.0; });  // how fast the feet move, the share of the fastest
  pairs_step_time_ = number("pairs.step_time", kPairs.step_time), pairs_swing_ = number("pairs.swing", kPairs.swing), pairs_step_length_ = stride("pairs.step_length", kPairs.step_length), pairs_lift_ = number("pairs.lift", kPairs.lift), pairs_ahead_ = number("pairs.ahead", kPairs.ahead);
  lean_ = number("lean", gait.lean), radius_ = number("radius", gait.radius), command_timeout_ = number("command_timeout", 0.5);
  stiffness_ = number("stiffness", 19.0);  // N m/rad, of a motor that holds: the XM430-W350 with ARM_POSITION_P_GAIN of firmware/. Feet drag: smaller. The body jumps when a foot lands: larger
  spread_ = node.declare_parameter<double>(context.name + ".spread", 0.010, [](double out) { return out >= 0.0 && out <= 0.02; });  // m, how far each finger of a foot is off its stop: two points on the floor, it tilts a third less
  sag_time_ = number("sag_time", 0.6);     // s: how fast it makes up for what is still wrong then
  for (std::size_t leg = 0; leg < 4; ++leg) {
    const std::string name = kLegs[leg];
    for (std::size_t i = 0; i < 4; ++i) {
      const auto joint = name + "_joint" + std::to_string(i + 1) + "/position";
      measured_[leg][i] = context.state(joint), commands_[leg][i] = context.command(joint);
      if (!measured_[leg][i] || !commands_[leg][i]) return false;
    }
    if (grippers_[leg] = context.command(name + "_gripper_left_joint/position"); !grippers_[leg]) return false;
  }
  command_subscription_ = node.subscribe<srf_engine::msgs::Twist>("cmd_vel", [this](const srf_engine::msgs::Twist& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    command_ = {message.linear.x, message.linear.y, message.angular.z}, climb_ = message.linear.z, command_time_ = this->context().node->now();
    if (moves(message)) wanted_body_ = {};
  }, srf_engine::QOS_COMMAND);
  // While it is tilted the lidar is silent, and without a scan the collision monitor lets nothing through to cmd_vel: so it gets level when the navigation wants to walk
  navigation_subscription_ = node.subscribe<srf_engine::msgs::Twist>("cmd_vel_nav", [this](const srf_engine::msgs::Twist& message) {
    const std::lock_guard<std::mutex> lock(mutex_);
    navigation_time_ = this->context().node->now();
    if (moves(message)) wanted_body_ = {};
  }, srf_engine::QOS_COMMAND);
  pick_subscription_ = node.subscribe<srf_engine::msgs::Twist>("cmd_vel_pick", [this](const srf_engine::msgs::Twist&) {
    const std::lock_guard<std::mutex> lock(mutex_);
    pick_time_ = this->context().node->now();
  }, srf_engine::QOS_COMMAND);
  near_ = std::make_unique<Near>(node);
  costmap_subscription_ = node.subscribe<srf_engine::msgs::OccupancyGrid>("local_costmap/costmap", [this](const srf_engine::msgs::OccupancyGrid& map) { on_costmap(map); }, srf_engine::QOS_LATCHED);
  body_subscription_ = node.subscribe<srf_engine::msgs::PoseStamped>("body_pose", [this](const srf_engine::msgs::PoseStamped& message) { on_body_pose(message); }, srf_engine::QOS_COMMAND);
  arm_subscription_ = node.subscribe<srf_engine::msgs::JointState>("arm_joint_command", [this](const srf_engine::msgs::JointState& message) {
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
  stand_service_ = node.create_service<TriggerRequest, TriggerResponse>("stand", [this](const TriggerRequest&) { return ask(State::Walk); });
  sit_service_ = node.create_service<TriggerRequest, TriggerResponse>("sit", [this](const TriggerRequest&) { return ask(State::Sit); });
  lie_service_ = node.create_service<TriggerRequest, TriggerResponse>("lie", [this](const TriggerRequest&) { return ask(State::Lie); });
  arm_service_ = node.create_service<srf_engine::msgs::String, TriggerResponse>("arm", [this](const srf_engine::msgs::String& leg) { return ask_arm(leg.data); });
  return true;
}

std::vector<std::string> WalkController::command_interface_names() const {
  std::vector<std::string> out;
  for (const std::string leg : kLegs) {
    for (int i = 1; i <= 4; ++i) out.push_back(leg + "_joint" + std::to_string(i) + "/position");
    out.push_back(leg + "_gripper_left_joint/position");
  }
  return out;
}

bool WalkController::on_activate() {
  state_ = State::Limp, wanted_ = stand_at_start_.value() ? State::Walk : State::Limp;
  gait_.stand(options());
  return true;
}

bool WalkController::on_deactivate() {  // the board goes on with the last target: the chameleon stays as it is
  state_ = wanted_ = State::Limp;
  return true;
}

srf_engine::msgs::TriggerResponse WalkController::ask(State wanted) {
  if (!device_.ready()) return {false, device_.e_stop_level() ? "Not while the E-STOP is on: reset it first" : "The legs have not told where they are: is the 12 V on, are both boards connected?"};
  if ((wanted == State::Arm || wanted == State::Lie) && (state_ != State::Walk || wanted_ == State::Sit)) return {false, "Stand up first"};
  wanted_ = wanted;
  const std::lock_guard<std::mutex> lock(mutex_);
  wanted_body_ = {};
  return {true, ""};
}

srf_engine::msgs::TriggerResponse WalkController::ask_arm(const std::string& leg) {
  const auto which = static_cast<std::size_t>(std::find(kLegs.begin(), kLegs.end(), leg) - kLegs.begin());
  if (which > 1) return {false, "Only a front leg can be an arm: FL or FR"};
  if (which != which_ && (wanted_ == State::Arm || on_three_)) return {false, "The other front leg is not a foot yet"};
  if (wanted_ != State::Arm && !on_three_) which_ = which;
  return ask(State::Arm);
}

WalkController::Body WalkController::on_three() const { return {0.0, 0.0, 0.0, 0.0, -kBack, which_ == 0 ? -kAside : kAside}; }

// The joints for these feet when the plate is moved, and the feet stay on the floor
std::array<std::optional<Angles>, 4> WalkController::solve(const std::array<Point, 4>& feet, const Body& body) const {
  const auto back = srf_engine::math::conjugate(srf_engine::math::from_rpy(body[1], body[2], body[3]));
  std::array<std::optional<Angles>, 4> out;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    const auto foot = srf_engine::math::rotate(back, srf_engine::msgs::Vector3{feet[leg][0] - body[4], feet[leg][1] - body[5], feet[leg][2] - body[0]});
    out[leg] = shapes_[leg].solve({foot.x, foot.y, foot.z});
  }
  return out;
}

void WalkController::on_body_pose(const srf_engine::msgs::PoseStamped& message) {
  const auto turn = srf_engine::math::to_rpy(message.pose.orientation);
  if (!std::isfinite(message.pose.position.z + turn.roll + turn.pitch + turn.yaw)) return;
  const double normal = height_.value();
  const Body asked{std::clamp(message.pose.position.z, sitting_height_.value(), kHighest) - normal, std::clamp(turn.roll, -kMostTilt, kMostTilt), std::clamp(turn.pitch, -kMostTilt, kMostTilt), std::clamp(turn.yaw, -kMostTwist, kMostTwist), 0.0, 0.0};
  std::array<Point, 4> feet{};
  for (std::size_t leg = 0; leg < 4; ++leg) feet[leg] = shapes_[leg].at(radius_.value(), -normal, toward_);
  Body body{};
  for (int part = 20; part > 0; --part) {  // as far as all four legs reach. 20 of 20: all of it
    for (std::size_t i = 0; i < body.size(); ++i) body[i] = asked[i] * part / 20.0;
    const auto joints = solve(feet, body);
    if (std::all_of(joints.begin(), joints.end(), [](const auto& one) { return one.has_value(); })) break;
    body = {};
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  wanted_body_ = body;
}

// Away from what is nearer than kBeside to the feet, whatever the navigation wants. It steers like a car: it goes along the wall and turns, or stands where it cannot turn. This walk can step aside as well.
// Between two walls that are both near: to the middle
// The costmap and not the scan: its own legs hide from the lidar just the wall that they are about to touch. The costmap remembers it
void WalkController::on_costmap(const srf_engine::msgs::OccupancyGrid& map) {
  srf_engine::msgs::Transform here;
  try {
    here = near_->buffer.lookup_transform("base_footprint", map.header.frame_id).transform;
  } catch (const std::exception&) {
    return;  // it does not know yet where it is
  }
  std::array<double, 2> plus{}, minus{};
  const double half = is_wide() ? kWide - kBeside : kHalfWide;
  double beside = 1e9;  // m, from the middle to the side
  for (std::size_t i = 0; i < map.data.size(); ++i) {
    if (map.data[i] < 100) continue;
    const double column = static_cast<double>(i % map.info.width) + 0.5, row = static_cast<double>(i / map.info.width) + 0.5;
    const auto point = srf_engine::math::apply(here, srf_engine::msgs::Point{map.info.origin.position.x + column * map.info.resolution, map.info.origin.position.y + row * map.info.resolution, 0.0});
    const std::array<double, 2> at{point.x, point.y};
    if (std::abs(at[0]) < kHalfLong || (std::abs(at[0]) < kReach && std::abs(at[1]) > kHalfWide)) beside = std::min(beside, std::abs(at[1]));
    std::array<double, 2> out{std::max(0.0, std::abs(at[0]) - kHalfLong), std::max(0.0, std::abs(at[1]) - half)};
    const double far = std::hypot(out[0], out[1]);
    if (far >= kBeside) continue;
    if (far == 0.0) out = at[1] * at[1] / (half * half) > at[0] * at[0] / (kHalfLong * kHalfLong) ? std::array{0.0, 1.0} : std::array{1.0, 0.0};
    else out = {out[0] / far, out[1] / far};
    for (std::size_t k = 0; k < 2; ++k) {
      auto& side = at[k] > 0.0 ? minus[k] : plus[k];
      side = std::max(side, out[k] * (1.0 - far / kBeside));
    }
  }
  const std::lock_guard<std::mutex> lock(mutex_);
  if (context().node->now() - pick_time_ > 2.0) tight_ = beside < (tight_ ? kWide + 0.05 : kWide);  // not while it goes up to a thing: that is no wall, and the feet shall not slide to other places
  aside_ = {plus[0] - minus[0], plus[1] - minus[1]}, aside_time_ = context().node->now();
}

bool WalkController::is_wide() const { return shape_.value() == "wide" || (shape_.value() == "auto" && !tight_); }

GaitOptions WalkController::options(const Velocity& wanted) const {
  const double fast = std::hypot(wanted.x, wanted.y) + 0.3 * std::abs(wanted.yaw);  // 0.3 m: from the middle to a foot
  GaitOptions options{step_time_.value(), swing_.value(), step_length_.value(), lift_.value(), lean_.value(), radius_.value(), toward_};
  if (feet_.value() == 2 && (fast == 0.0 || fast > kSlow)) options.step_time = pairs_step_time_.value(), options.swing = pairs_swing_.value(), options.step_length = pairs_step_length_.value(), options.lift = pairs_lift_.value(), options.ahead = pairs_ahead_.value(), options.pairs = true;
  // The joints turn far enough for much longer steps, but not fast enough: from some length on a step takes longer as well, and the foot goes higher
  const double narrow = (toward_ - GaitOptions{}.toward) / (kNarrow - GaitOptions{}.toward);
  options.step_time *= std::max(1.0, options.step_length / (kEasyWide + (kEasyNarrow - kEasyWide) * narrow)), options.lift = std::max(options.lift, options.step_length / 4.0);
  options.step_time /= speed_.value();  // the feet, and so the motors, are slower. The steps stay as long
  return options;
}

// Joint by joint to the feet at their places, at the height the body has now: nobody knows the way the feet were, so they may scrape a little
void WalkController::gather(bool sit) {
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
// feet stick to the floor a little beside their places, and to push on until every joint is right sets the legs against each other (two of them carried it all, with 3.8 A of one board, just to stand)
void WalkController::command(const std::array<Angles, 4>& joints, const std::array<double, 4>& loads, double period) {
  for (std::size_t leg = 0; leg < 4; ++leg) {
    const auto lift = shapes_[leg].lift(joints[leg]), droop = shapes_[leg].droop(joints[leg]);
    const double hangs = std::max(lying_, leg == which_ ? free_ : 0.0);
    for (std::size_t i = 0; i < 4; ++i) {
      if (std::isfinite(joints[leg][i])) sag_[leg][i] = std::clamp(sag_[leg][i] + (joints[leg][i] - measured_[leg][i]->get() - (1.0 - hangs) * sag_[leg][i]) * period / sag_time_.value(), -kMostSag, kMostSag);
      commands_[leg][i]->set(joints[leg][i] + sag_[leg][i] - (weight_ * loads[leg] * lift[i] + hangs * droop[i]) / stiffness_.value());
    }
    grippers_[leg]->set(!std::isfinite(joints[leg][0]) ? kNaN : lying_ > 0.0 ? lie_grip_[leg] : leg == which_ && free_ >= 1.0 ? grip_ : kClosed + spread_.value());
  }
}

void WalkController::update(double time, double period) {
  if (!device_.ready() || state_ == State::Limp) {
    Angles nothing;
    nothing.fill(kNaN);
    sag_ = {}, body_ = {}, tips_.reset(), free_ = back_ = lying_ = 0.0, on_three_ = false;
    {
      const std::lock_guard<std::mutex> lock(mutex_);
      wanted_body_ = {};
    }
    command({nothing, nothing, nothing, nothing}, {}, period);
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
  Velocity velocity;
  Body body;
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (wanted_ != State::Walk) wanted_body_ = {};
    if (wanted_ == State::Walk && climb_ != 0.0 && time - command_time_ <= command_timeout_.value())  // as with a drone: up and down, standing
      wanted_body_ = {std::clamp(wanted_body_[0] + climb_ * period, sitting_height_.value() - height_.value(), kHighest - height_.value())};
    body = arm || free_ > 0.0 ? on_three() : wanted_body_;
    const bool level = body_ == Body{}, up = wanted_ == State::Walk && std::abs(now_height_ - height_.value()) < 0.02;
    if (level && up && time - command_time_ <= command_timeout_.value()) velocity = command_;
    if (level && up && !arm && time - navigation_time_ <= command_timeout_.value() && time - aside_time_ <= command_timeout_.value()) {
      const double top = Gait::top_speed(options(velocity));
      velocity.x = std::clamp(velocity.x, -top, top) + aside_[0] * top, velocity.y += aside_[1] * top;
    }
  }
  if (body_ == Body{}) toward_ = arm ? GaitOptions{}.toward : velocity.x != 0.0 || velocity.y != 0.0 || velocity.yaw != 0.0 ? is_wide() ? GaitOptions{}.toward : kNarrow : toward_;  // wide where three legs carry it
  gait_.advance(period, velocity, options(velocity));
  const auto was = body_;
  if (gait_.standing()) {
    if (free_ == 0.0) now_height_ += std::clamp(goal - now_height_, -kRiseSpeed * period, kRiseSpeed * period);
    for (std::size_t i = 0; i < body_.size(); ++i) {
      const double most = (i == 0 ? kBounceSpeed : i < 4 ? kTiltSpeed : kShiftSpeed) * period;
      body_[i] += std::clamp(body[i] - body_[i], -most, most);
    }
  }
  if (const bool tilted = std::hypot(body_[1], body_[2]) > kTilted; tilted != is_tilted_) {
    is_tilted_ = tilted;
    if (tilted_) tilted_(tilted);
  }
  const auto solved = solve(gait_.feet(now_height_), body_);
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
  publish_odometry(time);
}

// The body is on the floor: the weight goes off all four feet, they go up a little, then they are arms. Back: to above their places, and down as from any other pose
void WalkController::lie(double period) {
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
  if (!is_tilted_ && tilted_) tilted_(true);  // the arms are in the way of the lidar
  is_tilted_ = true;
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
// Feet slip a little: in the simulator it knows of 86 to 87 cm of 95
void WalkController::measure(const std::array<double, 4>& loads) {
  const auto level = srf_engine::math::from_rpy(body_[1], body_[2], 0.0);
  std::array<Point, 4> now{};
  for (std::size_t leg = 0; leg < 4; ++leg) {
    Angles joints{};
    for (std::size_t i = 0; i < 4; ++i) joints[i] = measured_[leg][i]->get();
    const auto tip = shapes_[leg].tip(joints);
    const auto at = srf_engine::math::rotate(level, srf_engine::msgs::Vector3{tip[0], tip[1], tip[2]});
    now[leg] = {at.x, at.y, at.z};
  }
  const auto last = std::exchange(tips_, now);
  if (!last) return;
  const bool fl_rr = now[0][2] + now[3][2] < now[1][2] + now[2][2];  // two at a time: the lower two are on the floor, however the body tilts. The motors are late, so not what the gait says
  std::array<double, 4> weight{}, x{}, y{}, dx{}, dy{};  // where each foot was between the two, and its way, seen from the plate
  double all = 0.0, mx = 0.0, my = 0.0, mdx = 0.0, mdy = 0.0, turn = 0.0, size = 0.0;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    x[leg] = (now[leg][0] + (*last)[leg][0]) / 2.0, y[leg] = (now[leg][1] + (*last)[leg][1]) / 2.0, dx[leg] = now[leg][0] - (*last)[leg][0], dy[leg] = now[leg][1] - (*last)[leg][1];
    weight[leg] = loads[leg] * loads[leg] * loads[leg];  // a foot that hardly carries may be about to leave the floor
    if (gait_.pairs()) weight[leg] = (leg == 0 || leg == 3) == fl_rr ? 1.0 : 0.0;
    all += weight[leg];
    mx += weight[leg] * x[leg], my += weight[leg] * y[leg], mdx += weight[leg] * dx[leg], mdy += weight[leg] * dy[leg];
  }
  mx /= all, my /= all, mdx /= all, mdy /= all;
  for (std::size_t leg = 0; leg < 4; ++leg) {
    const double px = x[leg] - mx, py = y[leg] - my;
    turn -= weight[leg] * (px * (dy[leg] - mdy) - py * (dx[leg] - mdx)), size += weight[leg] * (px * px + py * py);
  }
  turn /= size;
  for (std::size_t leg = 0; leg < 4; ++leg) dx[leg] = -dx[leg] + turn * y[leg], dy[leg] = -dy[leg] - turn * x[leg];  // the way of the plate, as this foot says
  std::sort(dx.begin(), dx.end()), std::sort(dy.begin(), dy.end());  // one at most is in the air and says something else: the two in the middle
  double ahead = (dx[1] + dx[2]) / 2.0, left = (dy[1] + dy[2]) / 2.0;
  if (gait_.pairs()) ahead = -mdx + turn * my, left = -mdy - turn * mx;  // two in the air: what those that carry say
  const double yaw = place_.yaw + turn / 2.0;
  place_.x += std::cos(yaw) * ahead - std::sin(yaw) * left, place_.y += std::sin(yaw) * ahead + std::cos(yaw) * left, place_.yaw += turn;
}

// A front leg between foot and arm. The weight goes off it only when the body is over the other three
void WalkController::free_arm(bool arm, const Body& wanted, std::array<Angles, 4>& joints, double period) {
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

void WalkController::publish_state() {
  const bool still = gait_.standing() && still_;
  const char* now = state_ == State::Limp ? "limp" : state_ == State::Gather ? "changing"
      : lying_ > 0.0 || wanted_ == State::Lie ? (wanted_ == State::Lie && lying_ >= 1.0 ? "lying" : "changing")
      : free_ > 0.0 || wanted_ == State::Arm || body_[4] != 0.0 ? (wanted_ == State::Arm && free_ >= 1.0 ? "arm" : "changing")
      : !gait_.standing() ? "walking" : std::abs(now_height_ - (wanted_ == State::Sit ? sitting_height_ : height_).value()) > 1e-3 || !still ? "changing" : wanted_ == State::Sit ? "sitting" : "standing";
  if (said_ == now) return;
  said_ = now;
  context().node->publish("legs_state", srf_engine::msgs::String{said_}, srf_engine::QOS_LATCHED);
}

void WalkController::publish_odometry(double time) {
  if (time - last_odometry_ < 0.02 - 1e-9) return;
  const double since = time - std::exchange(last_odometry_, time);
  publish_state();
  // How fast: over all of that time. The boards bring new angles less often than the control loop runs
  const auto last = std::exchange(said_place_, place_);
  const double yaw = (last.yaw + place_.yaw) / 2.0, x = (place_.x - last.x) / since, y = (place_.y - last.y) / since;
  srf_engine::msgs::Odometry odometry;
  odometry.header.stamp = time, odometry.header.frame_id = "odom", odometry.child_frame_id = "base_footprint";
  odometry.pose.pose.position = {place_.x, place_.y, state_ == State::Walk ? now_height_ + body_[0] - height_.value() : 0.0};  // z: the frame under the plate goes up and down with it
  odometry.pose.pose.orientation = srf_engine::math::from_yaw(place_.yaw);
  odometry.twist.twist.linear.x = std::cos(yaw) * x + std::sin(yaw) * y, odometry.twist.twist.linear.y = -std::sin(yaw) * x + std::cos(yaw) * y, odometry.twist.twist.angular.z = (place_.yaw - last.yaw) / since;
  for (const std::size_t i : {0, 7, 14, 21, 28, 35}) odometry.pose.covariance[i] = 0.01, odometry.twist.covariance[i] = 0.001;  // feet slip more than wheels
  context().node->publish("odom", std::move(odometry), srf_engine::QOS_DEFAULT);
  publish_body(time);
}

// Where the plate is over the feet, from the measured joints. While it walks one foot is in the air: then only the height it is told
void WalkController::publish_body(double time) {
  if (time - last_body_ < 0.1 - 1e-9 || !device_.ready()) return;
  last_body_ = time;
  srf_engine::msgs::PoseStamped out;
  out.header.stamp = time, out.header.frame_id = "base_footprint", out.pose.position.z = now_height_;
  if (gait_.standing() && free_ == 0.0 && lying_ == 0.0) {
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
  context().node->publish("body_pose_state", std::move(out), srf_engine::QOS_DEFAULT);
}

}  // namespace chameleon
