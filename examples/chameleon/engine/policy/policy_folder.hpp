#pragma once
// What ml/ gives out: policy.yaml (names, sizes, hash) and policy.onnx. If one of them is not what the code expects it is not loaded: nothing is guessed
#include <string>
#include <vector>

#include "engine/policy/onnx_policy.hpp"

namespace chameleon {

struct PolicyField {
  std::string name;
  int size = 0;
  std::string unit = {};
  bool operator==(const PolicyField&) const = default;
};

struct PolicySpec {
  std::string task;
  double rate_hz = 0.0;
  std::vector<PolicyField> observations, actions;
};

class PolicyFolder {
 public:
  [[nodiscard]] std::string load(const std::string& folder, const PolicySpec& spec);  // why not. Empty: it is loaded
  [[nodiscard]] bool loaded() const { return policy_.loaded(); }
  [[nodiscard]] std::vector<float> run(const std::vector<float>& observation) const { return policy_.run(observation); }

 private:
  OnnxPolicy policy_;
};

}  // namespace chameleon
