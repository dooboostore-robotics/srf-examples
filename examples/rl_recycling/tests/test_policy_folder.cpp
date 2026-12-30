// PolicyFolder: 맞는 폴더만 싣고, 하나라도 어긋나면 까닭을 말하고 싣지 않는다
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "policy/policy_folder.hpp"
#include "srf_engine/util/json.hpp"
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

#ifdef RL_RECYCLING_HAS_ONNXRUNTIME
SRF_TEST(policy_folder_loads_and_runs) {
  PolicyFolder pick, nav;
  CHECK_EQ(std::string(), pick.load(kPick, rl_recycling::pick_spec()));
  CHECK_EQ(std::string(), nav.load(std::string(RL_RECYCLING_FIXTURES) + "/nav", rl_recycling::nav_spec()));
  const auto action = pick.run(std::vector<float>(15, 1.0F));
  CHECK_EQ(std::size_t{5}, action.size());
  CHECK_NEAR(0.1, action.at(0), 1e-3);  // 맥의 CoreML 은 16 비트로 계산한다 (0.09998)
  CHECK(!pick.load("/nowhere", rl_recycling::pick_spec()).empty());  // 못 실으면 앞의 것도 안 쓴다
  CHECK(!pick.loaded());
}

// 카메라로 배운 정책: 영상을 obs 옆의 입력으로 준다. 행동이 파이썬이 내보낸 견본과 같다
SRF_TEST(policy_folder_runs_a_camera_policy) {
  const std::string folder = std::string(RL_RECYCLING_FIXTURES) + "/camera";
  rl_recycling::PolicySpec spec{"cart_camera", 10.0, {{"cart_speed", 1, "m/s"}}, {{"speed", 1, "m/s"}}, {{"camera", {1, 16, 32}, "m"}}};
  PolicyFolder policy;
  CHECK_EQ(std::string(), policy.load(folder, spec));
  std::ostringstream text;
  text << std::ifstream(folder + "/samples.json").rdbuf();
  const auto samples = srf_engine::Json::parse(text.str()).value();
  CHECK(samples.as_array().size() >= 4);
  for (const auto& sample : samples.as_array()) {
    std::vector<float> image;
    for (const auto& channel : sample["images"]["camera"].as_array())
      for (const auto& row : channel.as_array())
        for (const auto& value : row.as_array()) image.push_back(static_cast<float>(value.as_double()));
    const std::vector<float> observation{static_cast<float>(sample["observation"].as_array().at(0).as_double())};
    CHECK_NEAR(sample["action"].as_array().at(0).as_double(), policy.run(observation, {image}).at(0), 1e-4);
    const auto refused = [&](const std::vector<std::vector<float>>& images) {
      try {
        (void)policy.run(observation, images);
        return false;
      } catch (const std::runtime_error&) {
        return true;
      }
    };
    CHECK(refused({}));                         // 영상을 안 주거나
    CHECK(refused({std::vector<float>(100)}));  // 크기가 다르면 돌리지 않는다
  }
  spec.images[0].size = {1, 32, 16};
  CHECK(policy.load(folder, spec).find("images") != std::string::npos);
  spec.images.clear();  // 영상을 만들 줄 모르는 코드에는 안 싣는다
  CHECK(policy.load(folder, spec).find("images") != std::string::npos);
  CHECK(!policy.loaded());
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
