// twin: 물리값의 표 ↔ 물성 파일, 되틀기. 맞추기 전체 (1 – 2 분) 는 ./run-twin.sh
#include <algorithm>
#include <filesystem>
#include <string>

#include "engine/app.hpp"
#include "test_framework.hpp"
#include "twin/motion.hpp"
#include "twin/physics.hpp"

namespace {
using namespace manipulator;
const std::string kConfig = std::string(MANIPULATOR_FOLDER) + "/configs/app.yaml";

twin::Values other_arm() {
  auto out = twin::typical();
  for (std::size_t i = 0; i < out.size(); ++i) out[i] += (i % 2 == 0 ? 1.0 : -1.0) * twin::kPhysics[i].spread;
  return out;
}
}  // namespace

SRF_TEST(twin_physics_survives_the_file) {
  const auto app = srf_engine::AppConfig::load(kConfig);
  const auto urdf = read_urdf(app);
  const auto file = (std::filesystem::temp_directory_path() / "manipulator_physics.yaml").string();
  twin::to_config(other_arm(), urdf).save(file);
  const auto back = twin::from_config(srf_simulator::PhysicsConfig::load(file, app.paths()), urdf);
  for (std::size_t i = 0; i < back.size(); ++i) CHECK_NEAR(other_arm()[i], back[i], 1e-9);
  std::filesystem::remove(file);
}

// 같은 명령에 같은 물리값이면 같은 움직임, 다른 물리값이면 다른 움직임 (물리값이 팔에 정말 들어갔나)
SRF_TEST(twin_replay_is_the_same_only_with_the_same_physics) {
  const auto urdf = read_urdf(srf_engine::AppConfig::load(kConfig));
  srf_twin::Recording recording;
  recording.commands = twin::motion("check");
  recording.joints = {{0.0, recording.commands.arm.front().second}, {12.0, recording.commands.arm.front().second}};
  const auto first = twin::respond(recording, kConfig, other_arm(), urdf, 0.0);
  const auto off = [&](const twin::Values& values) {
    const auto again = twin::respond(recording, kConfig, values, urdf, 0.0);
    double most = 0.0;
    for (const auto& [time, state] : first.joints)
      for (const auto& name : twin::kArmJoints)
        if (const double d = std::abs(srf_twin::value_of(state, name, state.position) - srf_twin::sample(again.joints, time, name, false)); std::isfinite(d)) most = std::max(most, d);
    return most;
  };
  CHECK(first.joints.size() > 1000);
  CHECK_NEAR(0.0, off(other_arm()), 1e-6);
  CHECK(off(twin::typical()) > 0.2 * twin::kDeg);
}
