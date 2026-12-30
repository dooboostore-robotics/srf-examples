#include "formation/formation.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

#include "srf_engine/log/log.hpp"
#include "srf_engine/util/i18n/text.hpp"

namespace snake_formation {

using srf_engine::Json;
using srf_engine::i18n::english;
using srf_engine::msgs::OccupancyGrid;
using srf_engine::msgs::Pose2D;

namespace {
double between(const Pose2D& a, const Pose2D& b) { return std::hypot(a.x - b.x, a.y - b.y); }

Json to_json(const Pose2D& pose) {
  Json out = Json::object();
  out["x"] = pose.x, out["y"] = pose.y, out["yaw"] = pose.theta;
  return out;
}

void join(std::string& list, const std::string& item) { list += (list.empty() ? "" : ", ") + item; }
}  // namespace

Formation::Formation(const OccupancyGrid& map, const srf_engine::msgs::MapMarkers& markers, const std::string& folder, MakeDriver make_driver)
    : make_driver_(std::move(make_driver)), chargers_(markers, folder + "/chargers.yaml"), settings_(folder + "/robots.yaml"), patrol_(map, markers), floor_(map, markers), exits_(map, markers) {}

void Formation::step(const std::vector<Robot>& robots, double now, LeaderSpeed speed) {
  std::lock_guard<std::mutex> lock(mutex_);
  now_ = now;
  meet(robots);
  for (auto& [id, member] : members_) {
    if (!member.here || member.state == State::Waiting || member.state == State::Charged) continue;
    const bool drives = member.state == State::Formation, leads = drives && order_.number(id) == 1;
    member.driver->limit_speed(!leads ? 0.0 : somebody_late() ? speed.waiting : speed.driving);
    if (!member.robot.pose || now_ < member.aside_until) continue;
    if (member.state == State::Going || (drives && !member.automatic)) go_to_chosen(id, member);
    else leads ? lead(id, member) : drives ? follow(id, member) : travel(id, member);
  }
  reorder();
}

void Formation::meet(const std::vector<Robot>& robots) {
  for (auto& [id, member] : members_) member.here = std::any_of(robots.begin(), robots.end(), [id = id](const Robot& robot) { return robot.id == id; });
  for (const auto& robot : robots) {
    auto [entry, is_new] = members_.try_emplace(robot.id);
    Member& member = entry->second;
    member.robot = robot, member.here = true;
    if (is_new) member.driver = make_driver_(robot.id), member.gap = settings_.gap(robot.name), member.home = settings_.home(robot.name, robot.id);
    if (robot.pose) member.trail.add(*robot.pose, spacing(member));
  }
  for (auto& [id, member] : members_) {
    if (member.here || member.state == State::Charging || member.state == State::Charged || (member.state == State::Waiting && order_.number(id) == 0)) continue;
    order_.leave(id);
    stand(member, "multi-snake-formation-driving.robot.the_connection_was_lost");
  }
}

void Formation::see(std::uint64_t robot, const OccupancyGrid& costmap) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (const auto found = members_.find(robot); found != members_.end()) found->second.costmap = costmap;
}

void Formation::e_stop(std::uint64_t robot) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (Member* const pressed = member(robot); pressed != nullptr && pressed->state != State::Waiting) stand(*pressed, "multi-snake-formation-driving.robot.stopped_by_the_e_stop");
}

std::vector<Pose2D> Formation::others(std::uint64_t robot, std::uint64_t but) const {
  std::vector<Pose2D> out;
  for (const auto& [id, member] : members_)
    if (member.here && member.robot.pose && id != robot && id != but) out.push_back(*member.robot.pose);
  return out;
}

bool Formation::turns(const Pose2D& at, const Pose2D& to) {
  return between(at, to) > 0.05 && std::abs(std::remainder(std::atan2(to.y - at.y, to.x - at.x) - at.theta, 2.0 * M_PI)) > kTurn;
}

double Formation::room(std::uint64_t robot, const Pose2D& at) const {
  double nearest = 1e9;
  for (const auto& [id, other] : members_) {
    if (id == robot || !other.here || !other.robot.pose) continue;
    const Pose2D& body = *other.robot.pose;
    if (other.turning || (other.goal && !other.backing && turns(body, *other.goal))) {  // 도는 로봇은 원만큼 자리를 쓴다
      nearest = std::min(nearest, between(at, body) - kSwing);
      continue;
    }
    nearest = std::min(nearest, to_body(at, body));
  }
  return nearest;
}

double Formation::to_body(const Pose2D& at, const Pose2D& body) {
  const double dx = at.x - body.x, dy = at.y - body.y, along = dx * std::cos(body.theta) + dy * std::sin(body.theta), across = dy * std::cos(body.theta) - dx * std::sin(body.theta);
  return std::hypot(along - std::clamp(along, -kRear, kFront), across - std::clamp(across, -kSide, kSide));
}

bool Formation::toward(std::uint64_t robot, Member& member, const Pose2D& to, const std::vector<Pose2D>& others, double near) {
  const Pose2D& at = *member.robot.pose;
  if (member.costmap) floor_.see(*member.costmap, this->others(robot));
  const auto state = member.driver->state();
  if (member.backing && member.goal && state == Driver::State::Driving) return true;
  const auto route = floor_.toward(at, to, kReach, others, near);
  if (!route) {
    halt(member);
    return false;
  }
  const Pose2D& next = route->next;
  member.way = route->way;
  if (member.goal && state == Driver::State::Failed && now_ - member.driven_at < 1.0) return true;  // 로봇이 길을 못 냈다: 1 초 뒤에 다시
  const bool is_last = between(next, to) < 0.01;  // 거기서 끝난다: 바로 준다
  const double moved = member.goal ? between(*member.goal, next) : 1e9;
  if (state == Driver::State::Driving && (moved < 0.08 || (!is_last && moved < 0.25 && between(at, *member.goal) > 0.4 && floor_.straight(at, *member.goal, others)))) return true;
  if (const double free = room(robot, at); turns(at, next) && free < kSwing + kSpare) {  // 여기서 돌면 뒤 모서리가 옆 로봇에 닿는다: 물러난 뒤에 돈다. 뒤도 막혔으면 옆 로봇이 갈 때까지 기다린다
    halt(member);
    if (!back_up(robot, member, kSwing + kSpare + 0.03 - free)) return false;
    member.way = route->way;
    return true;
  }
  drive(member, next);
  return true;
}

bool Formation::back_up(std::uint64_t robot, Member& member, double distance) {
  const Pose2D& at = *member.robot.pose;
  const Pose2D back{at.x - distance * std::cos(at.theta), at.y - distance * std::sin(at.theta), at.theta};
  bool taken = false;
  for (auto& [id, other] : members_) {
    if (id == robot || !other.here || !other.robot.pose) continue;
    const double room = to_body(*other.robot.pose, back);
    if (room >= std::min(kSwing + kSpare, to_body(*other.robot.pose, at))) continue;  // 뒤 로봇도 돌 수 있어야 한다
    taken = true;
    // 번호가 커지는 쪽으로만 부탁한다: 서로 부탁하며 돌지 않는다. 찍은 곳에 서 있는 로봇은 비키지 않는다
    if (driving(id) && other.automatic && order_.number(id) > order_.number(robot) && now_ >= other.aside_until && back_up(id, other, kSwing + kSpare + 0.03 - room)) other.aside_until = now_ + kAside;
  }
  if (taken || !floor_.straight(at, back, others(robot))) return false;
  member.goal = back, member.backing = true, member.turning = false, member.driven_at = now_;
  member.driver->back_up(distance);
  return true;
}

void Formation::lead(std::uint64_t robot, Member& leader) {
  const Pose2D& at = *leader.robot.pose;
  leader.returning = leader.late = false;
  if (leader_ != robot) leader_ = robot, patrol_.restart(), halt(leader);
  patrol_.pass(at, now_);
  const auto beside = others(robot);
  if (leader.goal && leader.driver->state() == Driver::State::Failed) patrol_.failed(now_), halt(leader);
  const auto find = [&] {
    if (leader.costmap) patrol_.see(*leader.costmap, beside);
    const auto place = patrol_.next(at, now_, beside);
    return place && toward(robot, leader, *place, beside);
  };
  const auto place = patrol_.place();
  bool found = place && leader.goal && between(at, *place) > kNear && toward(robot, leader, *place, beside);
  if (!found) {
    if (!leader.goal && now_ - looked_at_ < 0.5) return;  // 막혔을 때 쉬지 않고 찾지 않게
    looked_at_ = now_;
    if (place && !leader.goal && !blocked_since_) patrol_.failed(now_);  // 가는 길이 막혔다
    found = find();
  }
  if (found) {
    blocked_since_.reset();
    leader.detail.clear();
  } else {
    halt(leader);
    if (!blocked_since_) blocked_since_ = now_;
    leader.detail = english("multi-snake-formation-driving.robot.the_way_ahead_is_blocked");
  }
}

void Formation::go_to_chosen(std::uint64_t robot, Member& member) {
  member.returning = member.late = false;  // 줄이 이 로봇을 기다리지 않는다
  member.detail.clear();
  if (member.chosen) {
    if (!member.chosen->there) {
      if (!reached(robot, member)) return;
      member.chosen->there = true;
      halt(member);
    }
    if (member.turning && member.driver->state() == Driver::State::Driving) return;
    const Pose2D& at = *member.robot.pose;
    const double left = member.chosen->heading ? std::remainder(*member.chosen->heading - at.theta, 2.0 * M_PI) : 0.0;
    if (!member.turning && std::abs(left) > 0.05) {
      if (room(robot, at) < kSwing + kSpare) {  // 돌면 옆 로봇에 닿는다
        member.detail = english("multi-snake-formation-driving.robot.the_way_ahead_is_blocked");
        return;
      }
      member.goal = at, member.turning = true, member.driven_at = now_;
      member.driver->turn(left);
      return;
    }
    member.chosen.reset();
  }
  halt(member);
  if (member.state == State::Going) member.state = State::Waiting;
}

bool Formation::reached(std::uint64_t robot, Member& member) {
  const Pose2D& at = *member.robot.pose;
  Chosen& chosen = *member.chosen;
  chosen.place.theta = std::atan2(chosen.place.y - at.y, chosen.place.x - at.x);  // 가던 쪽을 본 채로 닿는다: 뒤 로봇 앞에서 돌지 않는다
  const double far = between(at, chosen.place);
  if (far <= 0.1) return true;
  if (toward(robot, member, chosen.place, others(robot), kInstead)) {
    chosen.blocked_since.reset();
    return false;
  }
  if (!chosen.blocked_since) chosen.blocked_since = now_;
  if (far <= 0.3 || (far <= kInstead && now_ - *chosen.blocked_since > 3.0)) return true;  // 지도에 없는 물체 (의자) 가 그 자리에 있다. 지나가는 것이면 3 초 안에 비킨다
  member.detail = english("multi-snake-formation-driving.robot.the_way_ahead_is_blocked");
  return false;
}

void Formation::follow(std::uint64_t robot, Member& follower) {
  const auto leading = order_.ahead(robot, [this](std::uint64_t other) { return driving(other); });
  if (!leading) {
    halt(follower);
    follower.detail = english("multi-snake-formation-driving.robot.no_robot_ahead_is_driving");
    return;
  }
  const Pose2D& at = *follower.robot.pose;
  const Trail& trail = members_.at(*leading).trail;
  const auto ahead = trail.last(), to = trail.behind(spacing(follower) - kAim);
  if (!ahead || !to) return;
  follower.detail.clear();
  const double far = between(at, *ahead);
  if (far < spacing(follower) + kJoined) follower.returning = false;
  follower.late = follower.returning || far > spacing(follower) + (follower.late ? 0.5 : 1.0);
  const bool comes_back = (at.x - ahead->x) * std::cos(ahead->theta) + (at.y - ahead->y) * std::sin(ahead->theta) > 0.0;  // 앞 로봇이 돌아 나온다: 일찍 서서 비켜 갈 자리를 준다
  if (far < spacing(follower) + (comes_back ? 0.15 : follower.goal ? 0.04 : 0.08)) {  // 붙었다 (서는 데 4 cm 쯤 더 간다). 조금 벌어진 뒤에 다시 간다
    halt(follower);
    return;
  }
  if (!toward(robot, follower, *to, others(robot, *leading))) follower.detail = english("multi-snake-formation-driving.robot.the_way_ahead_is_blocked");
}

void Formation::travel(std::uint64_t robot, Member& member) {
  const Pose2D& at = *member.robot.pose;
  const Pose2D place = *member.place;
  if (member.goal && between(*member.goal, place) < 0.01 && member.driver->state() == Driver::State::Arrived) {
    member.state = member.state == State::Charging ? State::Charged : State::Waiting;
    member.goal.reset();
    member.way.clear();
    member.detail.clear();
    return;
  }
  bool found = true;
  if (member.state != State::Charging) {
    found = toward(robot, member, place, others(robot));
  } else if (between(at, place) > kDock + 0.1) {
    found = toward(robot, member, {place.x - kDock * std::cos(place.theta), place.y - kDock * std::sin(place.theta), place.theta}, others(robot));
  } else if (!member.goal || between(*member.goal, place) > 0.01 || (member.driver->state() == Driver::State::Failed && now_ - member.driven_at >= 1.0)) {
    drive(member, place);
    member.way = {{place.x, place.y, 0.0}};
  }
  member.detail = found ? std::string() : std::string(english("multi-snake-formation-driving.robot.the_way_ahead_is_blocked"));
}

void Formation::reorder() {
  if (blocked_since_ && (leader_ == 0 || !members_.at(leader_).automatic || order_.number(leader_) != 1 || !driving(leader_))) blocked_since_.reset();
  if (!blocked_since_ || now_ - *blocked_since_ < 3.0) return;  // 사람이 앞을 지나간 것으로는 바꾸지 않는다
  blocked_since_ = now_;                                          // 나갈 로봇이 없으면 3 초 뒤에 다시 본다
  std::vector<std::uint64_t> line;  // 줄지어 달리는 로봇. 번호만 있는 로봇 (출발 대기, 복귀 중) 은 새 순서의 뒤에 그대로
  std::vector<Pose2D> places;
  std::optional<OccupancyGrid> all;  // 한 로봇이라도 본 장애물은 장애물이다
  for (const auto id : order_.line()) {
    const Member& member = members_.at(id);
    if (!driving(id) || member.returning || !member.robot.pose) continue;
    line.push_back(id), places.push_back(*member.robot.pose);
    if (!member.costmap) continue;
    if (!all) all = member.costmap;
    else if (all->data.size() == member.costmap->data.size()) std::transform(all->data.begin(), all->data.end(), member.costmap->data.begin(), all->data.begin(), [](auto a, auto b) { return std::max(a, b); });
  }
  if (all) exits_.see(*all, places);
  const auto choice = exits_.choose(places);
  if (choice.empty()) return;
  std::vector<std::uint64_t> first;
  std::string names;
  for (const auto i : choice) first.push_back(line[i]), join(names, members_.at(line[i]).robot.name);
  order_.reorder(first);
  for (const auto id : first) halt(members_.at(id));  // 선 자리에서 새 차례로
  blocked_since_.reset();
  srf_engine::system_log(srf_engine::LogLevel::Info, "formation", "the way ahead is blocked, new order: %s", names.c_str());
  note_ = std::string(english("multi-snake-formation-driving.control_room.the_way_was_blocked_new_order")) + ": " + names;
}

void Formation::drive(Member& member, const Pose2D& to) {
  member.goal = to, member.driven_at = now_, member.backing = member.turning = false;
  member.driver->drive(to);
}

void Formation::halt(Member& member) {
  member.way.clear();
  member.turning = false;
  if (!member.goal) return;
  member.goal.reset();
  member.driver->halt();
}

void Formation::stand(Member& member, const char* why) {
  halt(member);
  member.state = State::Waiting;
  member.late = false;
  member.chosen.reset();
  member.detail = why == nullptr ? std::string() : std::string(english(why));
}

Formation::Member* Formation::member(std::uint64_t robot) {
  const auto found = members_.find(robot);
  return found == members_.end() || !found->second.here ? nullptr : &found->second;
}

std::vector<std::pair<std::uint64_t, const Formation::Member*>> Formation::here() const {
  std::vector<std::pair<std::uint64_t, const Member*>> out;
  for (const auto& [id, member] : members_)
    if (member.here) out.emplace_back(id, &member);
  std::stable_sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return a.second->robot.name < b.second->robot.name; });
  return out;
}

bool Formation::driving(std::uint64_t robot) const {
  const auto found = members_.find(robot);
  return found != members_.end() && found->second.here && found->second.state == State::Formation;
}

bool Formation::running() const {
  return std::any_of(members_.begin(), members_.end(), [this](const auto& entry) { return driving(entry.first); });
}

bool Formation::somebody_late() const {
  return std::any_of(members_.begin(), members_.end(), [this](const auto& entry) { return driving(entry.first) && (entry.second.late || entry.second.returning) && order_.number(entry.first) != 1; });
}

std::string Formation::blocked() const {
  std::string no_map, no_number, no_pose;
  const auto robots = here();
  for (const auto& [id, member] : robots) {
    if (!member->robot.has_map) join(no_map, member->robot.name);
    if (!member->home) join(no_pose, member->robot.name);
    if (order_.number(id) == 0 && member->state != State::Charging && member->state != State::Charged) join(no_number, member->robot.name);
  }
  const auto why = [](const char* key, const std::string& who) { return std::string(english(key)) + ": " + who; };
  if (robots.empty()) return english("multi-snake-formation-driving.control_room.no_robot_is_connected");
  if (!no_map.empty()) return why("multi-snake-formation-driving.control_room.no_map_yet", no_map);
  if (!no_pose.empty()) return why("multi-snake-formation-driving.control_room.no_initial_pose", no_pose);
  if (!no_number.empty()) return why("multi-snake-formation-driving.control_room.no_number", no_number);
  if (const auto number = order_.twice()) return why("multi-snake-formation-driving.control_room.the_same_number_twice", std::to_string(*number));
  if (!order_.from_one()) return english("multi-snake-formation-driving.control_room.the_numbers_do_not_go_from_1");
  return {};
}

std::string Formation::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (auto why = blocked(); !why.empty()) return why;
  if (running()) return english("multi-snake-formation-driving.control_room.the_mission_is_running");
  for (const auto id : order_.line()) {  // 충전 중인 로봇은 줄에 없다: 그대로 둔다
    Member& member = members_.at(id);
    halt(member);
    chargers_.release(member.robot.name);
    member.trail = Trail();
    member.state = State::Formation, member.returning = member.late = false;
    member.chosen.reset();
    member.detail.clear();
  }
  leader_ = 0;
  blocked_since_.reset();
  note_.clear();
  return {};
}

std::string Formation::stop() {
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto& [id, member] : members_) {
    if (!member.here) continue;
    stand(member, nullptr);
    member.driver->halt();  // 통제실을 다시 켜기 전에 보낸 목표까지
  }
  note_.clear();
  return {};
}

std::string Formation::go_home() {
  std::lock_guard<std::mutex> lock(mutex_);
  std::string no_pose;
  for (auto& [id, member] : members_) {
    if (!member.here) continue;
    if (!member.home) {
      join(no_pose, member.robot.name);
      continue;
    }
    chargers_.release(member.robot.name);
    member.state = State::Homing, member.place = member.home;
    member.chosen.reset();
    member.detail.clear();
  }
  note_.clear();
  return no_pose.empty() ? std::string() : std::string(english("multi-snake-formation-driving.control_room.no_initial_pose")) + ": " + no_pose;
}

namespace {
std::string gone() { return english("multi-snake-formation-driving.robot.the_connection_was_lost"); }
}  // namespace

std::string Formation::set_number(std::uint64_t robot, int number) {
  std::lock_guard<std::mutex> lock(mutex_);
  Member* const chosen = member(robot);
  if (chosen == nullptr) return gone();
  if (number == 0) {
    if (!running()) {
      order_.set(robot, 0);
      return {};
    }
    if (driving(robot)) stand(*chosen, nullptr);
    order_.leave(robot);  // 뒤가 당겨진다
    return {};
  }
  if (running() || chosen->state == State::Charging || chosen->state == State::Charged) return english("multi-snake-formation-driving.robot.the_order_is_fixed_while_the_mission_runs");
  order_.set(robot, number);
  return {};
}

std::string Formation::set_gap(std::uint64_t robot, double gap) {
  std::lock_guard<std::mutex> lock(mutex_);
  Member* const chosen = member(robot);
  if (chosen == nullptr) return gone();
  if (!(gap >= 0.2 && gap <= 2.0)) return english("multi-snake-formation-driving.robot.the_gap_is_20_to_200_cm");
  settings_.set_gap(chosen->robot.name, gap);
  chosen->gap = gap;
  return {};
}

std::string Formation::set_home(std::uint64_t robot, const Pose2D& home) {
  std::lock_guard<std::mutex> lock(mutex_);
  Member* const chosen = member(robot);
  if (chosen == nullptr) return gone();
  if (chosen->goal) return english("multi-snake-formation-driving.robot.stop_the_robot_first");
  settings_.set_home(chosen->robot.name, robot, home);
  chosen->home = home;
  return {};
}

std::string Formation::charge(std::uint64_t robot) {
  std::lock_guard<std::mutex> lock(mutex_);
  Member* const chosen = member(robot);
  if (chosen == nullptr) return gone();
  if (chosen->costmap) floor_.see(*chosen->costmap, others(robot));
  const auto charger = chargers_.take(chosen->robot.name, [&](const Pose2D& at) { return chosen->robot.pose ? floor_.length(*chosen->robot.pose, {at.x - kDock * std::cos(at.theta), at.y - kDock * std::sin(at.theta), at.theta}) : 0.0; });
  if (!charger) return english("multi-snake-formation-driving.robot.no_charger_is_free");  // 줄에 그대로 있다
  order_.leave(robot);
  chosen->state = State::Charging, chosen->place = charger->pose, chosen->returning = chosen->late = false;
  chosen->chosen.reset();
  chosen->detail.clear();
  return {};
}

std::string Formation::take_number(std::uint64_t robot) {
  std::lock_guard<std::mutex> lock(mutex_);
  Member* const chosen = member(robot);
  if (chosen == nullptr) return gone();
  if (order_.number(robot) != 0) return english("multi-snake-formation-driving.robot.the_robot_has_a_number");
  if (chosen->state == State::Charging || chosen->state == State::Homing || chosen->state == State::Going) return english("multi-snake-formation-driving.robot.the_robot_is_still_driving");
  order_.append(robot);
  chosen->state = State::Waiting;
  chosen->detail.clear();
  return {};
}

std::string Formation::come_back(std::uint64_t robot) {
  std::lock_guard<std::mutex> lock(mutex_);
  Member* const chosen = member(robot);
  if (chosen == nullptr) return gone();
  if (!running()) return english("multi-snake-formation-driving.control_room.the_mission_is_not_running");
  if (order_.number(robot) == 0) return english("multi-snake-formation-driving.robot.the_robot_has_no_number");
  if (!chosen->home) return english("multi-snake-formation-driving.robot.the_robot_has_no_initial_pose");
  if (chosen->state != State::Waiting) return english("multi-snake-formation-driving.robot.the_robot_is_still_driving");
  chargers_.release(chosen->robot.name);  // 떠난다
  chosen->state = State::Formation, chosen->returning = chosen->late = true;
  chosen->automatic = true;
  chosen->detail.clear();
  return {};
}

std::string Formation::go_to(std::uint64_t robot, const Pose2D& place, std::optional<double> heading) {
  std::lock_guard<std::mutex> lock(mutex_);
  Member* const going = member(robot);
  if (going == nullptr) return gone();
  if (!going->robot.pose || !going->home) return english("multi-snake-formation-driving.robot.the_robot_has_no_initial_pose");
  if (going->costmap) floor_.see(*going->costmap, others(robot));
  const auto route = floor_.toward(*going->robot.pose, place, kReach, {});  // 다른 로봇은 비킬 수 있다
  if (!route) return english("multi-snake-formation-driving.robot.no_way_to_that_place");
  going->chosen = Chosen{{route->way.back().x, route->way.back().y, 0.0}, heading};  // 벽에 붙은 곳을 찍었으면 갈 수 있는 가장 가까운 곳
  going->automatic = false;
  going->detail.clear();
  if (going->state == State::Formation) return {};
  chargers_.release(going->robot.name);
  going->state = State::Going;
  return {};
}

std::string Formation::go_by_itself(std::uint64_t robot) {
  std::lock_guard<std::mutex> lock(mutex_);
  Member* const free = member(robot);
  if (free == nullptr) return gone();
  if (free->state == State::Going) stand(*free, nullptr);
  if (free->automatic) return {};
  free->automatic = true, free->chosen.reset();
  if (order_.number(robot) == 1) patrol_.restart();
  else free->returning = free->late = driving(robot);
  return {};
}

bool Formation::knows(const Robot& robot) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return settings_.home(robot.name, robot.id).has_value();
}

Json Formation::status() const {
  static constexpr const char* kNames[] = {"waiting", "formation", "charging", "charged", "homing", "going"};
  std::lock_guard<std::mutex> lock(mutex_);
  Json out = Json::object(), robots = Json::array(), chargers = Json::array();
  for (const auto& [id, member] : here()) {
    Json item = Json::object();
    item["app"] = std::to_string(id), item["name"] = member->robot.name, item["map"] = member->robot.has_map;
    item["state"] = member->state == State::Formation && member->returning ? "returning" : kNames[static_cast<int>(member->state)];
    item["number"] = order_.number(id), item["gap"] = member->gap, item["detail"] = member->detail;
    if (member->robot.pose) item["pose"] = to_json(*member->robot.pose);
    if (member->home) item["home"] = to_json(*member->home);
    item["automatic"] = member->automatic;
    if (member->chosen) item["place"] = to_json(member->chosen->place);
    if (member->chosen && member->chosen->heading) item["heading"] = *member->chosen->heading;
    if (member->goal) item["goal"] = to_json(*member->goal);
    if (!member->way.empty() && (member->state != State::Formation || !member->automatic || order_.number(id) == 1)) {  // 앞 로봇을 따라가는 로봇에게는 가려는 곳이 따로 없다
      Json way = Json::array();
      for (const auto& point : member->way) {
        Json xy = Json::array();
        xy.push(point.x), xy.push(point.y);
        way.push(std::move(xy));
      }
      item["way"] = std::move(way);
    }
    robots.push(std::move(item));
  }
  for (const auto& charger : chargers_.chargers()) {
    Json item = to_json(charger.pose);
    item["name"] = charger.name, item["robot"] = charger.robot;
    chargers.push(std::move(item));
  }
  out["running"] = running(), out["blocked"] = blocked(), out["note"] = note_;
  out["robots"] = std::move(robots), out["chargers"] = std::move(chargers);
  return out;
}

}  // namespace snake_formation
