// The walk that ml/rl_walk has learned, without the simulator: does this code see and answer what the training code did?
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include "engine/walk/learned_walk.hpp"
#include "srf_engine/util/json.hpp"
#include "test_framework.hpp"

namespace {
using namespace chameleon;
const std::string kLearned = std::string(CHAMELEON_ROOT) + "/artifacts/ml/rl_walk";

std::vector<double> numbers(const srf_engine::Json& list) {
  std::vector<double> out;
  for (const auto& value : list.as_array()) out.push_back(value.as_double());
  return out;
}

std::array<Angles, 4> joints(const srf_engine::Json& list) {
  const auto all = numbers(list);
  std::array<Angles, 4> out{};
  for (std::size_t i = 0; i < 16; ++i) out[i / 4][i % 4] = all.at(i);
  return out;
}

template <typename A, typename B>
double most_apart(const A& a, const B& b) {
  CHECK_EQ(a.size(), b.size());
  double most = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) most = std::max(most, std::abs(static_cast<double>(a[i]) - static_cast<double>(b[i])));
  return most;
}
}  // namespace

// samples.json: what the sensors said, what the network was given, what it answered
SRF_TEST(learned_walk_sees_and_answers_as_the_training_code) {
  PolicyFolder policy;
  CHECK_EQ(std::string(), policy.load(kLearned, learned_spec()));
  std::ifstream file(kLearned + "/samples.json");
  const auto samples = srf_engine::Json::parse(std::string(std::istreambuf_iterator<char>(file), {})).value();
  CHECK(!samples.as_array().empty());
  for (const auto& sample : samples.as_array()) {
    const auto& raw = sample["raw"];
    const auto turning = numbers(raw["turning"]), board = numbers(raw["board"]);
    const Known known{numbers(raw["command"]).at(0), numbers(raw["heading"]).at(0), raw["roll"].as_double(), raw["pitch"].as_double(), {turning.at(0), turning.at(1), turning.at(2)},
                      joints(raw["joint_position"]), joints(raw["joint_velocity"]), joints(raw["previous_action"]), joints(raw["load"]), {board.at(0), board.at(1)}, numbers(raw["heights"])};
    const auto observation = learned_observation(known);
    const auto wanted = numbers(sample["observation"]);
    CHECK_EQ(wanted.size(), observation.size());
    double size = std::hypot(wanted.at(2), wanted.at(3), wanted.at(4));  // the noise of the training makes gravity a little longer or shorter than 1
    for (std::size_t i = 0; i < wanted.size(); ++i) CHECK_NEAR(i >= 2 && i < 5 ? wanted[i] / size : wanted[i], observation[i], 1e-4);
    std::vector<float> same(wanted.begin(), wanted.end());
    CHECK_NEAR(0.0, most_apart(numbers(sample["action"]), policy.run(same)), 1e-3);
  }
}

// 21 squares along, 15 across, rear right first. Unseen: as the floor on the flat
SRF_TEST(learned_walk_knows_the_floor_around_it) {
  const auto heights = learned_heights([](double x, double y) -> std::optional<double> {
    if (y > 0.33) return std::nullopt;
    return x > 0.48 ? -0.0235 : -0.1235;  // a step of 10 cm ahead
  });
  CHECK_EQ(std::size_t{21 * 15}, heights.size());
  CHECK_NEAR(-0.1235, heights[0], 1e-9);
  CHECK_NEAR(-0.1235, heights[17 * 15], 1e-9);        // x = 0.45
  CHECK_NEAR(-0.0235, heights[18 * 15], 1e-9);        // x = 0.50
  CHECK_NEAR(-0.0235, heights[20 * 15 + 13], 1e-9);
  CHECK_NEAR(-0.0235, learned_heights([](double, double) { return -0.0235; })[0], 1e-9);
}

SRF_TEST(learned_walk_is_refused_with_a_reason) {
  PolicyFolder policy;
  CHECK(!policy.load(kLearned + "/no_such", learned_spec()).empty());
  auto other = learned_spec();
  other.rate_hz = 50.0;
  CHECK(!policy.load(kLearned, other).empty());
  const auto broken = std::filesystem::temp_directory_path() / "chameleon_test_broken_policy";
  std::filesystem::remove_all(broken);
  std::filesystem::copy(kLearned, broken);
  std::ofstream(broken / "policy.onnx", std::ios::app) << "x";
  CHECK(!policy.load(broken.string(), learned_spec()).empty());
  CHECK(!policy.loaded());
  std::filesystem::remove_all(broken);
}
