// PolicyFolder: 맞는 폴더만 싣고, 하나라도 어긋나면 까닭을 말하고 싣지 않는다
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "policy/policy_folder.hpp"
#include "test_framework.hpp"

namespace fs = std::filesystem;
using rl_recycling::PolicyFolder;

namespace {
const std::string kPick = std::string(RL_RECYCLING_FIXTURES) + "/pick";

// 가짜 정책 폴더의 policy.yaml 에서 from 을 to 로 바꾼 복사본을 실어 본 까닭
std::string load_changed(const std::string& from, const std::string& to) {
  const fs::path folder = fs::temp_directory_path() / "rl_recycling_policy_test";
  fs::remove_all(folder);
  fs::create_directories(folder);
  fs::copy_file(kPick + "/policy.onnx", folder / "policy.onnx");
  std::ostringstream text;
  text << std::ifstream(kPick + "/policy.yaml").rdbuf();
  std::string yaml = text.str();
  const auto at = yaml.find(from);
  CHECK(at != std::string::npos);
  if (at != std::string::npos) yaml.replace(at, from.size(), to);
  std::ofstream(folder / "policy.yaml") << yaml;
  PolicyFolder policy;
  const std::string reason = policy.load(folder.string(), rl_recycling::pick_spec());
  CHECK_EQ(reason.empty(), policy.loaded());
  fs::remove_all(folder);
  return reason;
}
}  // namespace

#ifdef SRF_DEFAULT_WS_HAS_ONNXRUNTIME
SRF_TEST(policy_folder_loads_and_runs) {
  PolicyFolder pick, nav;
  CHECK_EQ(std::string(), pick.load(kPick, rl_recycling::pick_spec()));
  CHECK_EQ(std::string(), nav.load(std::string(RL_RECYCLING_FIXTURES) + "/nav", rl_recycling::nav_spec()));
  const auto action = pick.run(std::vector<float>(15, 1.0F));
  CHECK_EQ(std::size_t{5}, action.size());
  CHECK_NEAR(0.1, action.at(0), 1e-6);
  CHECK(!pick.load("/nowhere", rl_recycling::pick_spec()).empty());  // 못 실으면 앞의 것도 안 쓴다
  CHECK(!pick.loaded());
}
#endif

SRF_TEST(policy_folder_refuses_any_mismatch) {
  CHECK(load_changed("format: 1", "format: 2").find("format") != std::string::npos);
  CHECK(load_changed("task: pick", "task: nav").find("task") != std::string::npos);
  CHECK(load_changed("rate_hz: 20.0", "rate_hz: 10.0").find("rate_hz") != std::string::npos);
  CHECK(load_changed("name: tip_pitch", "name: pitch").find("observations 4") != std::string::npos);
  CHECK(load_changed("{name: gripper_position, size: 1, unit: m}, ", "").find("observations 2") != std::string::npos);
  CHECK(load_changed("size: 1, unit: s", "size: 1, unit: ms").find("observations 5") != std::string::npos);
  CHECK(load_changed(", {name: finish, size: 1}", "").find("actions 2") != std::string::npos);
  CHECK(load_changed("inside_onnx: true", "inside_onnx: false").find("inside_onnx") != std::string::npos);
  CHECK(!load_changed("{name: joint_position,", "{name: joint_position,\n   ").empty());  // 줄이 바뀐 목록은 못 읽는다 (srf_engine 의 yaml) → 안 싣는다. 목록은 한 줄로
  CHECK(load_changed("onnx_sha256: ", "onnx_sha256: 0").find("onnx_sha256") != std::string::npos);
  PolicyFolder policy;
  CHECK(!policy.load("", rl_recycling::pick_spec()).empty());
  CHECK(policy.load(std::string(RL_RECYCLING_FIXTURES) + "/nav", rl_recycling::pick_spec()).find("task") != std::string::npos);
}
