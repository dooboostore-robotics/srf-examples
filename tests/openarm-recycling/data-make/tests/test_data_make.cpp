// 화면 끝에 잘린 물건의 화소, 늘인 물건의 크기, 화면에서의 긴 축, 지어낸 모양 · 겉그림
#include <QGuiApplication>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "camera/camera_rig.hpp"
#include "items/item_shop.hpp"
#include "output/picture_writer.hpp"
#include "robot/arm_poses.hpp"
#include "srf_simulator/render/scene_source.hpp"
#include "world/line_world.hpp"

using namespace openarm_recycling;
using namespace openarm_recycling::data_make;

namespace {
void check(bool ok, const char* what) {
  if (!ok) std::fprintf(stderr, "failed: %s\n", what), std::exit(1);
}

void stretched_item() {
  const auto shop = [](double along) {
    const auto text = R"({prints: [package://srf_simulator/textures/paper.jpg], kinds: {can: {share: 1, crushed: 0, files: [package://srf_simulator/objects/plain_can.yaml, package://srf_simulator/objects/plain_can_crushed.yaml], across: [1, 1], flat: [1, 1], look: {}, along: [)" + std::to_string(along) + ", " + std::to_string(along) + "]}}}";
    Dice dice(1);
    return ItemShop(srf_engine::yaml::parse(text), "", srf_simulator::with_simulator_package({}), {}).make(dice);
  };
  const Item one = shop(1.0), two = shop(2.0);
  check(!one.crushed && one.kind == "can", "a share of 0 crushed gives no crushed can");
  check(one.height > 0.08 && std::abs(two.height - 2.0 * one.height) < 1e-6 && std::abs(two.radius - one.radius) < 1e-6, "only the length is doubled");
}

void axis_on_the_picture() {
  srf_simulator::render::Camera lens;
  lens.fx = lens.fy = 300.0;
  Thing thing;
  thing.center = {0.0, 0.0, 1.0}, thing.axis = {std::cos(0.5), std::sin(0.5), 0.0}, thing.height = 0.1;  // 카메라 앞 1 m
  check(std::abs(PictureWriter::axis_deg(lens, thing).as_double() - 0.5 * 180.0 / 3.14159265358979) < 0.01, "the angle is measured from x towards y (down)");
  thing.axis = {0.0, 0.0, 1.0};
  check(PictureWriter::axis_deg(lens, thing).is_null(), "an axis that points at the camera has no angle");
}

void cut_by_the_edge() {
  const auto paths = srf_simulator::with_simulator_package({});
  srf_simulator::WorldConfig config;
  config.objects.push_back(srf_simulator::ObjectConfig::load(srf_engine::yaml::resolve_path("package://srf_simulator/objects/plain_can.yaml", "", paths), paths));
  const srf_simulator::World world(config);
  std::vector<srf_simulator::render::Instance> can;
  srf_simulator::render::add_basic_world_instances(world, can);
  Shot shot;
  shot.lens.width = 640, shot.lens.height = 360, shot.lens.fx = shot.lens.fy = 320.0, shot.lens.cx = 0.0, shot.lens.cy = 180.0;  // 캔이 왼쪽 끝에 걸린다
  shot.lens.world_from_optical = srf_simulator::render::Pose::rpy({0.0, 0.0, 0.6}, {3.14159265358979, 0.0, 0.0});
  const CameraRig rig(srf_engine::Json::object(), srf_engine::yaml::parse("belt: {top: 0.86}"), srf_engine::Json::object());
  const int cut = rig.whole(shot, can, 1);
  shot.lens.cx = 320.0;  // 같은 눈, 화면만 옮겨 다 보인다
  const int all = rig.whole(shot, can, 1);
  check(all > 500 && std::abs(cut - all) <= all / 100, "what the edge of the picture cuts off is counted");
}

void made_items() {
  const std::string prints = "prints: {plain: 0, blobs: 1, logo: 1, words: 1, korean: 0.5, small_print: 1, metallic: 0.5, gloss: [0.3, 1], roughness: [0.2, 0.7], fonts: [DejaVu Sans]}";
  const auto folder = std::filesystem::temp_directory_path() / "openarm_recycling_prints";
  for (const bool crushed : {false, true}) {
    const std::string shapes = "shapes: {can: {form: can, mass: [0.01, 0.02], crushed: " + std::string(crushed ? "1" : "0") + ", diameter: [0.05, 0.067], height: [0.12, 0.13], neck: [[0.8, 0.9]], neck_height: [0.01, 0.02], foot_height: [0.004, 0.01], ribs: 0.5, bare: 0, dented: 0.5, colored_lid: 0.5, painted_neck: 0.5, painted_foot: 0.5, tab: 1, open: 1, avoid: [[0.06, 0.125]], apart: 0.004}, crush: {dents: [1, 4], dent_depth: [0.05, 0.3], flat: [0.3, 0.75], shorten: [0.1, 0.6], fold: [0.3, 1.2]}}";
    const auto items = srf_engine::yaml::parse("{" + prints + ", " + shapes + ", kinds: {metal: {share: 1, made: {can: 1}}}}");
    const ItemShop shop(items, "", srf_simulator::with_simulator_package({}), folder);
    Dice dice(3);
    for (int i = 0; i < 40; ++i) {
      const Item item = shop.make(dice);
      check(item.kind == "metal" && item.variant == "can" && item.crushed == crushed && item.config.physics.mass.has_value(), "a made can says what it is");
      float low = 1.0F, high = -1.0F;
      for (const auto& [name, part] : item.config.parts) if (part.mesh) for (const auto& p : part.mesh->positions) low = std::min(low, p[2]), high = std::max(high, p[2]), check(std::isfinite(p[0] + p[1] + p[2]) && std::hypot(p[0], p[1]) < 0.2, "no point flies away");
      check(std::abs(low) < 1e-5 && std::abs(high - item.height) < 1e-5, "it stands on 0 and the solid shape has its height");
      check(std::filesystem::exists(item.config.parts.front().second.surface.texture), "its print is on the disk");
      if (!crushed) check(item.height > 0.119 && item.height < 0.131 && item.radius < 0.036, "a size of the range");
      if (!crushed) check(std::abs(2.0 * item.radius - 0.06) > 0.0035 || std::abs(item.height - 0.125) > 0.0035, "not a size of test_new");
    }
  }
  std::filesystem::remove_all(folder);
}

// 설정에 적힌 모양 모두: 값이 빠지거나 넘친 것이 없고, 벨트에 놓일 크기다
void every_shape_of_the_config() {
  const std::string file = ITEMS_FILE;
  const auto items = srf_engine::yaml::load(file);
  const auto folder = std::filesystem::temp_directory_path() / "openarm_recycling_shapes";
  const ItemShop shop(items, file, srf_simulator::with_simulator_package({}), folder);
  Dice dice(7);
  for (const auto& [kind, values] : items["kinds"].as_object()) for (const auto& [name, share] : values["made"].as_object()) for (int i = 0; i < 12; ++i) {
    const Item item = shop.make(name, dice);
    check(item.kind == kind && item.variant == name, name.c_str());
    check(item.height > 0.0005 && item.height < 0.4 && item.radius > 0.002 && item.radius < 0.25 && *item.config.physics.mass > 0.0, ("a size for the belt: " + name).c_str());
    for (const auto& [part, solid] : item.config.parts) if (solid.mesh) for (const auto& n : solid.mesh->normals) check(std::isfinite(n[0] + n[1] + n[2]), ("a normal: " + name).c_str());
  }
  std::filesystem::remove_all(folder);
}

void a_wider_belt_and_robots_further_away() {
  const auto file = std::filesystem::temp_directory_path() / "openarm_recycling_world.yaml";
  std::ofstream(file) << "objects:\n  line: {extends: package://srf_simulator/objects/conveyor.yaml}\n  stand_1: {extends: package://srf_simulator/objects/box.yaml, pose: {y: -0.4}}\n  stand_2: {extends: package://srf_simulator/objects/box.yaml, pose: {y: 0.4}}\n";
  LineWorld line(file.string(), "", srf_simulator::with_simulator_package({}));
  std::filesystem::remove(file);
  const auto belt = [&]() -> const srf_simulator::SolidPart& {
    for (const auto& object : line.config().objects) for (const auto& inner : object.objects) if (inner.belt) return std::find_if(inner.parts.begin(), inner.parts.end(), [](const auto& one) { return one.first == "solid_1"; })->second;
    throw std::runtime_error("no belt");
  };
  const auto stand = [&](std::size_t i) { return line.config().objects.at(i).pose.y; };
  const double wide = belt().b;
  line.widen_belt(1.5), line.move_back_robots(0.1);
  check(std::abs(belt().b - 1.5 * wide) < 1e-9 && std::abs(belt().a - 2.0) < 1e-9, "only the width of the belt changes");
  check(std::abs(stand(1) + 0.5) < 1e-9 && std::abs(stand(2) - 0.5) < 1e-9, "each robot moves away on its own side");
}

// 팔 일곱 마디의 작은 로봇: 손이 벨트보다 높이 있어 어느 자세든 벨트를 뚫지 않는다
void a_robot_that_waits() {
  std::string urdf = "<robot name=\"small\"><link name=\"base\"/>";
  for (const std::string side : {"left", "right"}) {
    std::string parent = "base";
    const auto add = [&](const std::string& joint, const std::string& type, const std::string& link, const std::string& at) {
      const std::string arm = "openarm_" + side + "_";
      urdf += "<link name=\"" + arm + link + "\"/><joint name=\"" + arm + joint + "\" type=\"" + type + "\"><parent link=\"" + parent + "\"/><child link=\"" + arm + link + "\"/><origin xyz=\"" + at + "\"/><axis xyz=\"0 0 1\"/><limit lower=\"-3\" upper=\"3\" effort=\"1\" velocity=\"1\"/></joint>";
      parent = arm + link;
    };
    for (int i = 1; i <= 7; ++i) add("joint" + std::to_string(i), "revolute", "link" + std::to_string(i), i > 1 ? "0 0 0.01" : side == "left" ? "0 0.3 2" : "0 -0.3 2");
    add("hand", "fixed", "hand", "0 0 0.01"), add("tcp", "fixed", "hand_tcp", "0 0 0.01");
  }
  const auto file = std::filesystem::temp_directory_path() / "openarm_recycling_small.urdf";
  std::ofstream(file) << urdf << "</robot>";
  const RobotFigure robot(file.string(), {});
  std::filesystem::remove(file);
  const auto config = srf_engine::yaml::parse("{waiting: {chance: 1, off: 0.1, poses: {one: {left: [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7], right: [-1, -1, -1, -1, -1, -1, -1]}}}, working: 0, at_item: 0, attempts: 5, hands_apart: 0.2, touch: 0.03, belt: {edge: -0.27, gap: 0.09}}");
  const ArmPoses arms(robot, config, 0.86);
  Dice dice(5);
  for (int i = 0; i < 20; ++i) {
    const auto joints = arms.pose("one", srf_simulator::render::Pose{}, {}, "left", 1.0, dice);
    check(joints.has_value(), "a robot that waits needs no thing to look at");
    for (int j = 1; j <= 7; ++j) {
      check(std::abs(joints->at("openarm_left_joint" + std::to_string(j)) - 0.1 * j) <= 0.1 + 1e-9, "each joint is near its waiting pose");
      check(std::abs(joints->at("openarm_right_joint" + std::to_string(j)) + 1.0) <= 0.1 + 1e-9, "each arm has its own waiting pose");
    }
  }
}
}  // namespace

int main(int argc, char** argv) {
  qputenv("QT_QPA_PLATFORM", "offscreen");
  const QGuiApplication application(argc, argv);
  cut_by_the_edge();
  made_items();
  every_shape_of_the_config();
  a_wider_belt_and_robots_further_away();
  a_robot_that_waits();
  stretched_item();
  axis_on_the_picture();
  std::puts("ok");
}
