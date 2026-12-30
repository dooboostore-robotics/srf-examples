// The line of the robots, where each of them goes, and the places the first robot goes to
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "formation/charger_board.hpp"
#include "formation/exit_order.hpp"
#include "formation/free_space.hpp"
#include "formation/formation.hpp"
#include "formation/line_order.hpp"
#include "formation/patrol.hpp"
#include "formation/trail.hpp"
#include "srf_map/map_io.hpp"
#include "srf_map/nodes/map_marker_node.hpp"
#include "test_framework.hpp"

using namespace snake_formation;

namespace {
using srf_engine::msgs::Pose2D;

std::filesystem::path new_folder() { return std::filesystem::temp_directory_path() / ("formation-" + std::to_string(std::random_device{}())); }

// Robots that drive straight to where they are told, at up to 0.26 m/s
struct Lab {
  struct Body {
    Pose2D at;
    std::optional<Pose2D> goal;
    double percent = 0.0, fastest = 0.0;
    int halts = 0, back_ups = 0;
    bool connected = true, stuck = false, backwards = false;
  };
  struct Legs final : Driver {
    explicit Legs(Body& body) : body(body) {}
    void drive(const Pose2D& to) override { body.goal = to, body.backwards = false; }
    void back_up(double far) override { body.goal = Pose2D{body.at.x - far * std::cos(body.at.theta), body.at.y - far * std::sin(body.at.theta), body.at.theta}, body.backwards = true, ++body.back_ups; }
    void turn(double angle) override { body.at.theta = std::remainder(body.at.theta + angle, 2.0 * M_PI), body.goal = body.at, body.backwards = false; }
    void halt() override { body.goal.reset(), ++body.halts; }
    void limit_speed(double percent) override { body.percent = percent; }
    [[nodiscard]] State state() const override { return !body.goal ? State::Idle : std::hypot(body.goal->x - body.at.x, body.goal->y - body.at.y) < 0.03 ? State::Arrived : State::Driving; }
    Body& body;
  };
  explicit Lab(std::filesystem::path folder = new_folder(), int robots = 3)
      : folder(std::move(folder)), formation(srf_map::load_map(SNAKE_FORMATION_MAP "/map.yaml"), srf_map::load_markers(SNAKE_FORMATION_MAP "/markers.yaml"), this->folder.string(), [this](std::uint64_t app) { return std::make_unique<Legs>(bodies[app]); }) {
    for (int i = 1; i <= robots; ++i) bodies[static_cast<std::uint64_t>(i)].at = {1.2 - 0.6 * (i - 1), 6.4, 0.0};
    run(0.2);
  }
  ~Lab() { std::filesystem::remove_all(folder); }
  void ready() {
    for (auto& [id, body] : bodies) formation.set_home(id, body.at), formation.set_number(id, static_cast<int>(id));
  }
  void run(double seconds) {
    for (const double end = now + seconds; now < end - 1e-6; now += 0.2) {
      std::vector<Robot> robots;
      for (auto& [id, body] : bodies) {
        if (body.connected) robots.push_back({id, "turtle" + std::to_string(id), body.at, true});
        if (!body.goal || body.stuck) continue;
        const double far = std::hypot(body.goal->x - body.at.x, body.goal->y - body.at.y), step = std::min(far, 0.2 * 0.26 * (body.percent == 0.0 ? 1.0 : body.percent / 100.0));
        if (far > 1e-6 && !body.backwards) body.at.theta = std::atan2(body.goal->y - body.at.y, body.goal->x - body.at.x);
        const double forward = body.backwards ? -step : step;
        if (far > 1e-6) body.at.x += forward * std::cos(body.at.theta), body.at.y += forward * std::sin(body.at.theta);
      }
      formation.step(robots, now, {});
      for (const auto& [a, one] : bodies)
        for (const auto& [b, other] : bodies)
          if (a < b && one.connected && other.connected && between(a, b) < nearest) nearest = between(a, b), nearest_at = std::to_string(a) + " and " + std::to_string(b) + " after " + std::to_string(now - 100.0) + " s";
    }
  }
  const srf_engine::Json robot(std::uint64_t id) const {
    const srf_engine::Json status = formation.status();
    const auto& robots = status["robots"].as_array();
    for (const auto& robot : robots)
      if (robot["app"].as_string() == std::to_string(id)) return robot;
    return srf_engine::Json::object();
  }
  int number(std::uint64_t id) const { return static_cast<int>(robot(id)["number"].as_int()); }
  std::string state(std::uint64_t id) const { return robot(id)["state"].as_string(); }
  std::uint64_t at_number(int number) const {
    for (const auto& [id, body] : bodies)
      if (this->number(id) == number) return id;
    return 0;
  }
  double between(std::uint64_t a, std::uint64_t b) const { return std::hypot(bodies.at(a).at.x - bodies.at(b).at.x, bodies.at(a).at.y - bodies.at(b).at.y); }

  std::filesystem::path folder;
  std::map<std::uint64_t, Body> bodies;
  double now = 100.0, nearest = 1e9;  // nearest: between two robots, all the time (m)
  std::string nearest_at;
  Formation formation;
};
}  // namespace

SRF_TEST(three_gaps_in_the_line_close_at_once) {
  LineOrder order;
  for (std::uint64_t robot = 1; robot <= 7; ++robot) order.set(100 - robot, static_cast<int>(robot));
  for (const std::uint64_t robot : {2, 3, 4}) order.leave(100 - robot);
  CHECK(order.line() == (std::vector<std::uint64_t>{99, 95, 94, 93}));
  CHECK(order.from_one() && order.number(95) == 2 && order.number(98) == 0);
  CHECK(order.append(98) == 5);
  order.reorder({94, 95});
  CHECK(order.line() == (std::vector<std::uint64_t>{94, 95, 99, 93, 98}));
  CHECK(order.ahead(99, [](std::uint64_t robot) { return robot != 95; }) == 94u);  // the one that stands is passed over
  CHECK(!order.ahead(94, [](std::uint64_t) { return true; }));
}

SRF_TEST(the_mission_starts_only_with_the_numbers_and_the_initial_poses) {
  Lab lab;
  CHECK(!lab.formation.start().empty());
  for (const std::uint64_t robot : {1, 2, 3}) lab.formation.set_home(robot, lab.bodies[robot].at);
  lab.formation.set_number(1, 1), lab.formation.set_number(2, 1), lab.formation.set_number(3, 3);
  CHECK(!lab.formation.start().empty());  // the same number twice
  lab.formation.set_number(2, 4);
  CHECK(!lab.formation.start().empty());  // no 2
  lab.formation.set_number(2, 2);
  CHECK(lab.formation.start().empty());
  CHECK(!lab.formation.set_number(2, 3).empty());  // it drives
}

SRF_TEST(the_robots_drive_in_a_line_and_the_goals_are_near) {
  Lab lab;
  lab.ready();
  CHECK(lab.formation.start().empty());
  double farthest = 0.0;
  for (int i = 0; i < 300; ++i) {
    lab.run(0.2);
    for (const auto& [id, body] : lab.bodies)
      if (body.goal) farthest = std::max(farthest, std::hypot(body.goal->x - body.at.x, body.goal->y - body.at.y));
  }
  const auto first = lab.at_number(1), second = lab.at_number(2), third = lab.at_number(3);  // the order may have changed at the end of the way
  std::printf("  the farthest goal %.2f m, between %.2f %.2f m\n", farthest, lab.between(first, second), lab.between(second, third));
  std::printf("  nearest %.2f m: %s\n", lab.nearest, lab.nearest_at.c_str());
  CHECK(lab.nearest > 0.35);  // these robots turn at once; a real one needs a second, and the one behind stops in that time
  CHECK(farthest < 1.5);  // without the control room no robot goes farther than this
  CHECK(lab.between(first, second) < 0.75 && lab.between(second, third) < 0.75 && lab.between(first, second) > 0.4);
  CHECK_NEAR(lab.bodies[first].percent, 70.0, 1e-9);
  CHECK_NEAR(lab.bodies[second].percent, 0.0, 1e-9);  // as fast as it can
}

SRF_TEST(a_robot_leaves_for_a_charger_and_comes_back_as_the_last_one) {
  Lab lab;
  lab.ready();
  lab.formation.start();
  lab.run(20.0);
  CHECK(lab.formation.charge(2).empty());
  CHECK(lab.number(2) == 0 && lab.number(3) == 2 && lab.state(2) == "charging");
  CHECK(!lab.formation.take_number(2).empty());  // on the way
  lab.run(90.0);
  CHECK(lab.state(2) == "charged");
  const Pose2D charger = lab.bodies[2].at;
  CHECK(!lab.formation.come_back(2).empty());  // no number yet
  CHECK(lab.formation.take_number(2).empty());
  lab.run(5.0);
  CHECK(lab.number(2) == 3 && lab.state(2) == "waiting" && std::hypot(lab.bodies[2].at.x - charger.x, lab.bodies[2].at.y - charger.y) < 0.05);  // it stays there
  CHECK_NEAR(lab.bodies[lab.at_number(1)].percent, 70.0, 1e-9);
  CHECK(lab.formation.come_back(2).empty());
  lab.run(0.4);
  CHECK(lab.state(2) == "returning");
  CHECK_NEAR(lab.bodies[lab.at_number(1)].percent, 40.0, 1e-9);  // the first one waits for it
  CHECK_NEAR(lab.bodies[2].percent, 0.0, 1e-9);
  lab.run(150.0);
  CHECK(lab.state(2) == "formation" && lab.number(2) == 3 && lab.between(2, lab.at_number(2)) < 0.8);
  std::printf("  nearest %.2f m: %s\n", lab.nearest, lab.nearest_at.c_str());
  CHECK(lab.nearest > 0.35);  // these robots turn at once; a real one needs a second, and the one behind stops in that time
  CHECK_NEAR(lab.bodies[lab.at_number(1)].percent, 70.0, 1e-9);
}

SRF_TEST(a_robot_goes_to_the_picked_place_and_the_mode_is_kept) {
  Lab lab;
  lab.ready();
  lab.formation.start();
  lab.run(5.0);
  CHECK(!lab.formation.go_to(1, {-20.0, 6.0, 0.0}).empty());  // outside of the room
  CHECK(!lab.formation.go_to(1, {5.0, 1.0, 0.0}).empty());    // in the maze
  CHECK(lab.robot(1)["automatic"].as_bool());
  const auto from = [&lab](std::uint64_t id, const Pose2D& place) { return std::hypot(lab.bodies[id].at.x - place.x, lab.bodies[id].at.y - place.y); };
  Pose2D place{lab.bodies[1].at.x + 1.5, lab.bodies[1].at.y, 0.0};
  CHECK(lab.formation.go_to(1, place).empty());
  lab.run(40.0);
  CHECK(from(1, place) < 0.2 && !lab.bodies[1].goal && !lab.robot(1)["automatic"].as_bool());
  CHECK(lab.between(1, 2) < 0.75 && lab.between(2, 3) < 0.75);  // the others came with it
  place = lab.bodies[1].at;
  lab.run(20.0);
  CHECK(from(1, place) < 0.01);  // nothing more is sent
  lab.formation.stop();
  CHECK(lab.formation.start().empty());
  lab.run(5.0);
  CHECK(!lab.robot(1)["automatic"].as_bool() && from(1, place) < 0.01);  // stop and start keep the mode
  CHECK(lab.formation.go_by_itself(1).empty());
  lab.run(10.0);
  CHECK(from(1, place) > 0.3);

  const Pose2D aside = {0.0, 6.4, 0.0};  // only number 2: it keeps its number, 3 follows it, 1 drives on without waiting
  CHECK(lab.formation.go_to(2, aside).empty());
  lab.run(60.0);
  CHECK(from(2, aside) < 0.2 && lab.number(2) == 2 && lab.between(2, 3) < 0.75 && lab.between(1, 2) > 1.0);
  CHECK(lab.formation.go_by_itself(2).empty() && lab.state(2) == "returning");
  lab.run(120.0);
  CHECK(lab.state(2) == "formation" && lab.nearest > 0.35);

  Lab alone;  // without the mission
  alone.ready();
  CHECK(alone.formation.go_to(3, {-0.5, 5.4, 0.0}).empty());
  alone.run(0.4);
  CHECK(alone.state(3) == "going" && !alone.bodies[1].goal);
  alone.run(20.0);
  CHECK(alone.state(3) == "waiting" && std::hypot(alone.bodies[3].at.x + 0.5, alone.bodies[3].at.y - 5.4) < 0.2 && !alone.bodies[3].goal);
  CHECK(alone.formation.charge(3).empty());
  alone.run(90.0);
  CHECK(alone.state(3) == "charged");  // a picked place does not stay in the way of the charger
}

SRF_TEST(a_robot_looks_where_it_was_told_at_the_picked_place) {
  Lab lab;
  lab.ready();
  CHECK(lab.formation.go_to(1, {3.0, 5.6, 0.0}, 2.5).empty());
  CHECK_NEAR(lab.robot(1)["heading"].as_double(), 2.5, 1e-9);
  lab.run(30.0);
  CHECK(lab.state(1) == "waiting" && std::hypot(lab.bodies[1].at.x - 3.0, lab.bodies[1].at.y - 5.6) < 0.2);
  CHECK_NEAR(lab.bodies[1].at.theta, 2.5, 0.05);

  auto seen = srf_map::load_map(SNAKE_FORMATION_MAP "/map.yaml");  // a chair at the place, not in the map: it stands beside it
  std::fill(seen.data.begin(), seen.data.end(), std::int8_t{0});
  const Pose2D place{0.5, 4.9, 0.0};
  CHECK(lab.formation.go_to(1, place).empty());
  seen.data[static_cast<std::size_t>((place.y - seen.info.origin.position.y) / seen.info.resolution) * seen.info.width + static_cast<std::size_t>((place.x - seen.info.origin.position.x) / seen.info.resolution)] = 100;
  lab.formation.see(1, seen);
  lab.run(40.0);
  const double beside = std::hypot(lab.bodies[1].at.x - place.x, lab.bodies[1].at.y - place.y);
  std::printf("  beside the chair: %.2f m, %s\n", beside, lab.state(1).c_str());
  CHECK(lab.state(1) == "waiting" && beside > 0.3 && beside < 0.8);
}

SRF_TEST(a_robot_leaves_the_line_while_it_drives) {
  Lab lab;
  CHECK(lab.formation.go_to(3, {-0.5, 5.4, 0.0}).empty() == false);  // no initial pose yet
  lab.ready();
  CHECK(lab.formation.go_to(3, {-0.5, 5.4, 0.0}).empty());
  lab.run(1.0);
  CHECK(lab.state(3) == "going" && lab.formation.set_number(3, 0).empty() && lab.number(3) == 0 && lab.state(3) == "going");  // before the mission
  CHECK(lab.formation.set_number(3, 3).empty());
  lab.run(20.0);
  CHECK(lab.formation.go_by_itself(3).empty() && lab.formation.start().empty());
  lab.run(10.0);
  CHECK(!lab.formation.set_number(2, 1).empty());
  CHECK(lab.formation.set_number(2, 0).empty());
  CHECK(lab.number(2) == 0 && lab.number(3) == 2 && lab.state(2) == "waiting" && !lab.bodies[2].goal && lab.state(3) == "formation");
  const Pose2D stood = lab.bodies[2].at;
  lab.run(20.0);
  lab.run(30.0);
  CHECK(std::hypot(lab.bodies[2].at.x - stood.x, lab.bodies[2].at.y - stood.y) < 0.01 && lab.between(1, 3) < 1.0);
}

SRF_TEST(the_robot_behind_makes_room_for_the_one_in_the_middle) {  // seen in the simulator: 1 stood at the picked place, 2 was to go to the charger, 3 stood right behind it, and nobody moved
  Lab lab;
  const double yaw = -0.7;
  for (auto& [id, body] : lab.bodies) body.at = {0.5 - 0.46 * (id - 1.0) * std::cos(yaw), -2.6 - 0.46 * (id - 1.0) * std::sin(yaw), yaw};
  lab.run(0.2);
  lab.ready();
  CHECK(lab.formation.start().empty() && lab.formation.go_to(1, lab.bodies[1].at).empty());
  lab.run(5.0);
  const Pose2D first = lab.bodies[1].at, third = lab.bodies[3].at;
  CHECK(lab.formation.charge(2).empty());
  lab.run(4.0);
  CHECK(lab.bodies[3].back_ups == 1 && lab.between(1, 3) > std::hypot(first.x - third.x, first.y - third.y) + 0.03);
  lab.run(60.0);
  CHECK(lab.state(2) == "charged" && std::hypot(lab.bodies[1].at.x - first.x, lab.bodies[1].at.y - first.y) < 0.01);  // the one at the picked place stays
  std::printf("  nearest %.2f m: %s\n", lab.nearest, lab.nearest_at.c_str());
  CHECK(lab.nearest > 0.35);
}

SRF_TEST(the_charger_with_the_shortest_way_is_given) {
  const FreeSpace floor(srf_map::load_map(SNAKE_FORMATION_MAP "/map.yaml"), srf_map::load_markers(SNAKE_FORMATION_MAP "/markers.yaml"));
  const Pose2D west{-1.0, 1.5, 0.0}, south_east{5.0, -1.2, 0.0};  // on both sides of the maze
  const double way = floor.length(west, south_east), straight = std::hypot(west.x - south_east.x, west.y - south_east.y);
  std::printf("  the way round the maze %.2f m, straight %.2f m\n", way, straight);
  CHECK(way > straight + 0.3 && way < 12.0);
}

SRF_TEST(a_robot_that_is_not_heard_leaves_the_line) {
  Lab lab;
  lab.ready();
  lab.formation.start();
  lab.run(10.0);
  lab.bodies[2].connected = false;
  lab.run(0.4);
  CHECK(lab.number(3) == 2);
  lab.bodies[2].connected = true;
  lab.run(0.4);
  CHECK(lab.number(2) == 0 && lab.state(2) == "waiting" && !lab.bodies[2].goal);
}

SRF_TEST(stop_the_e_stop_and_home) {
  Lab lab;
  lab.ready();
  lab.formation.start();
  lab.run(10.0);
  lab.formation.e_stop(1);
  lab.run(1.0);
  CHECK(lab.state(1) == "waiting" && !lab.bodies[1].goal && !lab.bodies[2].goal && !lab.bodies[3].goal);  // nobody passes it
  CHECK(lab.formation.come_back(1).empty());
  lab.run(1.0);
  CHECK(lab.bodies[1].goal.has_value());
  lab.formation.stop();
  for (const auto& [id, body] : lab.bodies) CHECK(!body.goal && body.halts > 0);
  lab.formation.go_home();
  lab.run(60.0);
  CHECK(lab.state(1) == "waiting" && std::abs(lab.bodies[1].at.x - 1.2) < 0.05 && std::abs(lab.bodies[3].at.x) < 0.05);
  CHECK(lab.formation.start().empty());  // the numbers are still there
}

SRF_TEST(a_robot_close_behind_another_backs_up_before_it_turns) {
  Lab lab({new_folder()}, 2);
  lab.bodies[1].at = {0.43, 6.4, 0.0}, lab.bodies[2].at = {0.0, 6.4, 0.0};  // 16 cm between the bodies: turning here, the corner of 2 meets the rear of 1
  lab.run(0.2);
  lab.formation.set_home(1, lab.bodies[1].at), lab.formation.set_home(2, {-1.0, 6.4, 0.0});
  lab.formation.go_home();
  lab.run(0.2);
  CHECK(lab.bodies[2].back_ups == 1 && lab.bodies[2].backwards && lab.bodies[1].back_ups == 0);
  lab.run(15.0);
  CHECK(lab.state(2) == "waiting" && std::abs(lab.bodies[2].at.x + 1.0) < 0.05);

  Lab line({new_folder()}, 3);  // the one in the middle cannot back up into the last one: it waits until there is room
  for (int i = 1; i <= 3; ++i) line.bodies[static_cast<std::uint64_t>(i)].at = {0.86 - 0.43 * (i - 1), 6.4, 0.0};
  line.run(0.2);
  line.formation.set_home(1, line.bodies[1].at), line.formation.set_home(2, {0.43, 5.6, 0.0}), line.formation.set_home(3, {-0.9, 6.4, 0.0});
  line.formation.go_home();
  line.run(0.2);
  CHECK(!line.bodies[2].goal && line.bodies[3].back_ups == 1);
  const Pose2D last = line.bodies[3].at;
  while (line.bodies[2].back_ups == 0 && line.now < 130.0) line.run(0.2);
  CHECK(std::hypot(line.bodies[3].at.x - last.x, line.bodies[3].at.y - last.y) > 0.05);  // only when the last one has left
  line.run(25.0);
  CHECK(line.state(2) == "waiting" && std::abs(line.bodies[2].at.y - 5.6) < 0.05);
}

SRF_TEST(the_gap_is_kept_by_the_name_of_the_robot) {
  const auto folder = new_folder();
  const auto gap = [&folder](std::optional<double> set) {
    Formation formation(srf_map::load_map(SNAKE_FORMATION_MAP "/map.yaml"), srf_map::load_markers(SNAKE_FORMATION_MAP "/markers.yaml"), folder.string(), [](std::uint64_t) { return std::make_unique<Lab::Legs>(*new Lab::Body); });
    const Robot robot{0xffffffffffffffffull, "turtle1", Pose2D{}, true};
    CHECK(formation.knows(robot) == !set);
    formation.step({robot}, 1.0, {});
    if (set) CHECK(formation.set_gap(robot.id, *set).empty() && formation.set_home(robot.id, {1.0, 2.0, 0.5}).empty() && !formation.set_gap(robot.id, 0.1).empty());
    const srf_engine::Json status = formation.status();
    return status["robots"].as_array().front()["gap"].as_double();
  };
  CHECK_NEAR(gap(0.6), 0.6, 1e-9);
  CHECK_NEAR(gap(std::nullopt), 0.6, 1e-9);  // the control room was started again
  std::filesystem::remove_all(folder);
}

SRF_TEST(the_nearest_free_charger_is_given_and_remembered_after_a_restart) {
  const auto file = std::filesystem::temp_directory_path() / ("chargers-" + std::to_string(std::random_device{}())) / "chargers.yaml";
  const auto markers = srf_map::load_markers(SNAKE_FORMATION_MAP "/markers.yaml");
  const auto north_east = [](const Pose2D& at) { return std::hypot(at.x - 5.0, at.y - 5.5); };
  {
    ChargerBoard board(markers, file.string());
    CHECK(board.take("turtle2", north_east)->name == "1");
    CHECK(board.take("turtle2", north_east)->name == "1");  // asked again: the same one
  }
  {
    ChargerBoard board(markers, file.string());  // the control room was started again
    CHECK(board.take("turtle3", north_east)->name == "2");
    CHECK(board.take("turtle1", north_east)->name == "3");
    CHECK(!board.take("turtle4", north_east));
    board.release("turtle2");
  }
  CHECK(ChargerBoard(markers, file.string()).take("turtle4", north_east)->name == "1");
  std::filesystem::remove_all(file.parent_path());
}

namespace {
// A corridor 1 m wide (y 2 … 3) from x = 0.5 to a room (x 5 … 10). 5 cm cells
srf_engine::msgs::OccupancyGrid corridor(bool side_door) {
  srf_engine::msgs::OccupancyGrid map;
  map.info.resolution = 0.05, map.info.width = 200, map.info.height = 160;
  for (int y = 0; y < 160; ++y)
    for (int x = 0; x < 200; ++x) {
      const double px = (x + 0.5) * 0.05, py = (y + 0.5) * 0.05;
      const bool open = (px > 0.5 && px < 5.0 && py > 2.0 && py < 3.0) || (px > 5.0 && px < 9.8 && py > 0.2 && py < 4.5) ||
                        (side_door && ((px > 1.5 && px < 2.5 && py >= 3.0 && py < 5.0) || (px > 0.2 && px < 9.8 && py >= 5.0 && py < 7.8)));
      map.data.push_back(open ? 0 : 100);
    }
  return map;
}
const std::vector<srf_engine::msgs::Pose2D> kInCorridor{{1.43, 2.5, 3.14}, {2.0, 2.5, 3.14}, {2.57, 2.5, 3.14}};  // the first one looks at the closed end
}  // namespace

SRF_TEST(the_robot_with_the_shortest_way_out_leads) {
  using Order = std::vector<std::size_t>;
  CHECK(ExitOrder(corridor(false), {}).choose(kInCorridor) == (Order{2, 1, 0}));  // from behind: the whole line turns around
  ExitOrder with_door(corridor(true), {});
  CHECK(with_door.choose(kInCorridor)[0] == 1);  // the door is beside the robot in the middle

  auto seen = corridor(false);  // something stands behind the last one: nobody gets out
  for (int y = 40; y < 60; ++y) seen.data[static_cast<std::size_t>(y * 200 + 66)] = 100;
  for (int y = 48; y < 52; ++y) seen.data[static_cast<std::size_t>(y * 200 + 40)] = 100;  // the body of the second robot in the costmap is no obstacle
  ExitOrder closed(corridor(false), {});
  closed.see(seen, kInCorridor);
  CHECK(closed.choose(kInCorridor).empty());
}

SRF_TEST(the_way_goes_round_the_feet_of_a_chair) {
  auto room = corridor(false);
  std::fill(room.data.begin(), room.data.end(), std::int8_t{0});
  FreeSpace floor(room, {});
  const Pose2D from{3.0, 4.0, 0.0}, to{7.0, 4.0, 0.0};
  CHECK(floor.straight(from, to, {}));
  room.data[static_cast<std::size_t>(87 * 200 + 100)] = 100;  // the post of a chair, 0.37 m beside the way: its feet reach 0.3 m out, the robot is 0.13 m to each side
  floor.see(room);
  CHECK(!floor.straight(from, to, {}));
  const auto next = floor.toward(from, to, 2.2, {});
  CHECK(next.has_value());
  if (next) CHECK(std::hypot(next->next.x - 5.0, next->next.y - 4.37) > 0.45);
}

SRF_TEST(the_place_behind_a_robot_is_on_the_way_it_drove) {
  Trail trail;
  for (int i = 0; i <= 20; ++i) trail.add({i * 0.05, 0.0, 0.0}, 0.75);
  for (int i = 1; i <= 10; ++i) trail.add({1.0, i * 0.05, 1.5708}, 0.75);  // round a corner
  const auto at = trail.behind(0.75);
  CHECK(at && std::abs(at->x - 0.75) < 0.02 && std::abs(at->y) < 0.02);
}

SRF_TEST(the_first_robot_drives_from_one_end_of_the_way_to_the_other) {
  Patrol patrol(srf_map::load_map(std::string(SNAKE_FORMATION_MAP) + "/map.yaml"), srf_map::load_markers(std::string(SNAKE_FORMATION_MAP) + "/markers.yaml"));
  for (const auto& spot : patrol.spots()) std::printf("  spot %.2f %.2f\n", spot.x, spot.y);
  CHECK(patrol.spots().size() >= 8);
  srf_engine::msgs::Pose2D at{1.2, 6.4, 0.0};
  int north_east = 0, south_east = 0;
  bool north = false;
  for (int i = 0; i < 60; ++i) {
    const auto next = patrol.next(at, i * 10.0);
    CHECK(next.has_value());
    if (!next) return;
    if (next->x > 3.5 && next->y > 4.0 && !north) ++north_east, north = true;
    if (next->x > 3.0 && next->y < 0.0 && north) ++south_east, north = false;
    at = *next;
    patrol.pass(at, i * 10.0);
  }
  CHECK(north_east >= 2 && south_east >= 2);
}

SRF_TEST(a_robot_between_a_chair_and_another_robot_finds_the_way_out) {  // seen in the simulator: 2 stood there for a minute
  const auto map = srf_map::load_map(SNAKE_FORMATION_MAP "/map.yaml");
  FreeSpace floor(map, srf_map::load_markers(SNAKE_FORMATION_MAP "/markers.yaml"));
  auto seen = map;
  std::fill(seen.data.begin(), seen.data.end(), std::int8_t{0});
  const auto& info = seen.info;
  seen.data[static_cast<std::size_t>((4.85 - info.origin.position.y) / info.resolution) * info.width + static_cast<std::size_t>((0.88 - info.origin.position.x) / info.resolution)] = 100;  // the post of the chair
  const Pose2D two{0.360, 5.009, -1.79}, three{0.657, 5.332, -2.792};
  floor.see(seen, {three});
  const auto route = floor.toward(two, {3.0, 6.0, 0.0}, 1.2, {three});
  CHECK(route.has_value());
  if (!route) return;
  for (double part = 0.0; part <= 1.0; part += 0.05) CHECK(std::hypot(two.x + (route->next.x - two.x) * part - three.x, two.y + (route->next.y - two.y) * part - three.y) > 0.35);
}
