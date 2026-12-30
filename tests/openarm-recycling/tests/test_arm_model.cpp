// 손목이 제 팔에 닿는 쪽 끝을 비워 두나: 막힌 손은 시킨 자리에서 0.2 rad 까지 밀리고, 끝에 바짝 간 길에서는 link5 와 link7 이 닿아 로봇이 스스로 선다
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>

#include "engine/planning/arm_model.hpp"
#include "srf_engine/util/json.hpp"

using namespace openarm_recycling;

namespace {
void check(bool ok, const char* what) {
  if (!ok) std::fprintf(stderr, "failed: %s\n", what), std::exit(1);
}
}  // namespace

int main() {
  // 관절 7 개, 여섯째만 ±0.785: 치수는 아무 팔이나
  const auto folder = std::filesystem::temp_directory_path() / ("test_arm_model_" + std::to_string(std::random_device{}()));
  std::filesystem::create_directories(folder);
  const char* axes[] = {"0 0 1", "0 1 0", "0 0 1", "0 1 0", "0 0 1", "0 1 0", "1 0 0"};
  for (const std::string side : {"left", "right"}) {
    std::string urdf = "<robot name=\"arm\"><link name=\"world\"/>", parent = "world", names;
    for (int j = 1; j <= 7; ++j) {
      const std::string joint = "openarm_" + side + "_joint" + std::to_string(j), link = "openarm_" + side + "_link" + std::to_string(j), end = j == 6 ? "0.785" : "2.5";
      urdf += "<link name=\"" + link + "\"/><joint name=\"" + joint + "\" type=\"revolute\"><parent link=\"" + parent + "\"/><child link=\"" + link + "\"/><origin xyz=\"0.02 0 0.12\"/><axis xyz=\"" + axes[j - 1] + "\"/><limit lower=\"-" + end + "\" upper=\"" + end + "\" effort=\"1\" velocity=\"1\"/></joint>";
      parent = link, names += (j > 1 ? ",\"" : "\"") + joint + "\"";
    }
    urdf += "<link name=\"openarm_" + side + "_camera_link\"/><joint name=\"camera\" type=\"fixed\"><parent link=\"" + parent + "\"/><child link=\"openarm_" + side + "_camera_link\"/></joint></robot>";
    std::ofstream(folder / "arm.urdf") << urdf;
    std::ofstream(folder / "arm.srdf") << "<robot name=\"arm\"/>";
    const std::string controller = side + "_joint_trajectory_controller";
    const auto arms = srf_engine::Json::parse("{\"urdf\":\"" + (folder / "arm.urdf").string() + "\",\"srdf\":\"" + (folder / "arm.srdf").string() + "\",\"root_frame\":\"world\",\"controllers\":{\"" + controller + "\":[" + names + "]},\"tips\":{\"" + controller + "\":\"" + parent + "\"}}");
    const ArmModel arm(openarm_srf::ArmsConfig(arms.value()), side, {});
    const double toward = side == "left" ? 1.0 : -1.0;  // 닿는 쪽: 왼팔은 +, 오른팔은 −
    for (const double bent : {0.3, 0.5, 0.65}) {
      const srf_manipulation::Joints there{0.3, 0.6, 0.2, 0.8, 0.1, toward * bent, 0.2};
      srf_manipulation::Joints q;
      const bool found = arm.follow(arm.tip(there), there, q);
      if (bent < 0.55) check(found, "a wrist that is not bent far is allowed");
      if (found) check(toward * q[5] < 0.57, "a planned wrist stays 0.2 rad from where the arm touches itself");
    }
  }
  std::filesystem::remove_all(folder);
  std::puts("ok");
}
