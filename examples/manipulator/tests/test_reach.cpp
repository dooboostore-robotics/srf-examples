// 배운 정책을 싣고 돌리는 쪽: 학습 때와 같은 관측을 만들고 같은 답을 내는가 (시뮬레이터 없이)
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <string>

#include "engine/app.hpp"
#include "engine/nodes/rl_reach/rl_reach_controller_node.hpp"
#include "engine/policy/policy_folder.hpp"
#include "srf_engine/util/json.hpp"
#include "srf_engine/urdf.hpp"
#include "test_framework.hpp"

namespace {
using namespace manipulator;
const std::string kPolicies = std::string(MANIPULATOR_FOLDER) + "/artifacts/ml/rl_reach/";

srf_manipulation::ArmChain arm_chain() {
  std::string error;
  const auto urdf = read_urdf(srf_engine::AppConfig::load(std::string(MANIPULATOR_FOLDER) + "/configs/app.yaml"));
  const auto chain = srf_manipulation::ArmChain::from_urdf(srf_engine::parse_urdf(urdf), "base_link", "end_effector_link", {"joint1", "joint2", "joint3", "joint4"}, error);
  if (!chain) throw std::runtime_error(error);
  return *chain;
}
}  // namespace

// policy/samples.json: 학습 코드가 낸 (받은 값, 관측, 답). C++ 의 관측과 ONNX 의 답이 같아야 한다
SRF_TEST(reach_policy_gives_what_the_training_code_gave) {
  const auto chain = arm_chain();
  for (const char* name : {"fast", "gentle"}) {
    PolicyFolder policy;
    CHECK_EQ(std::string(), policy.load(kPolicies + name, reach_spec()));
    std::ifstream file(kPolicies + name + "/samples.json");
    const auto samples = srf_engine::Json::parse(std::string(std::istreambuf_iterator<char>(file), {})).value();
    CHECK(!samples.as_array().empty());
    double observation_off = 0.0, action_off = 0.0;
    for (const auto& sample : samples.as_array()) {
      const auto& raw = sample["raw"];
      const auto& q = raw["joint_states"];
      const auto& t = raw["target"];
      std::array<float, 4> previous{};
      for (std::size_t i = 0; i < 4; ++i) previous[i] = static_cast<float>(raw["previous_action"].as_array()[i].as_double());
      const auto observation = reach_observation(chain, {q["joint1"].as_double(), q["joint2"].as_double(), q["joint3"].as_double(), q["joint4"].as_double()},
                                                 {{t["x"].as_double(), t["y"].as_double(), t["z"].as_double()}, t["pitch"].as_double()}, previous);
      const auto &seen = sample["observation"].as_array(), &answer = sample["action"].as_array();
      CHECK_EQ(seen.size(), observation.size());
      for (std::size_t i = 0; i < observation.size(); ++i) observation_off = std::max(observation_off, std::abs(observation[i] - seen[i].as_double()));
      const auto action = policy.run(observation);
      CHECK_EQ(answer.size(), action.size());
      for (std::size_t i = 0; i < action.size(); ++i) action_off = std::max(action_off, std::abs(action[i] - answer[i].as_double()));
    }
    CHECK_NEAR(0.0, observation_off, 1e-3);
    CHECK_NEAR(0.0, action_off, 1e-2);
  }
}

// 모양이 다른 정책 · 바뀐 모델은 까닭을 말하고 싣지 않는다
SRF_TEST(reach_policy_folder_is_refused_with_a_reason) {
  CHECK(!PolicyFolder::check(kPolicies + "no_such", reach_spec()).empty());
  auto other = reach_spec();
  other.rate_hz = 50.0;
  CHECK(!PolicyFolder::check(kPolicies + "fast", other).empty());
  const auto broken = std::filesystem::temp_directory_path() / "manipulator_broken_policy";
  std::filesystem::remove_all(broken);
  std::filesystem::copy(kPolicies + "fast", broken);
  std::ofstream(broken / "policy.onnx", std::ios::app) << "x";
  CHECK(!PolicyFolder::check(broken.string(), reach_spec()).empty());
  std::filesystem::remove_all(broken);
}
