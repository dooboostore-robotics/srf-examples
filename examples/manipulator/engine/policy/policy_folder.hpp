#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "engine/policy/onnx_policy.hpp"

namespace manipulator {

// 관측 · 행동의 한 항목. 이름 · 차례 · 크기가 코드와 같아야 켠다
struct PolicyField {
  std::string name;
  int size = 0;
  std::string unit = {};
  bool operator==(const PolicyField&) const = default;
};

// 영상 하나 (policy.yaml 의 images). 이름 · 차례 · 크기 · 단위가 코드와 같아야 켠다
struct PolicyImage {
  std::string name;
  std::vector<std::int64_t> size;  // [C, H, W]
  std::string unit = {};
  bool operator==(const PolicyImage&) const = default;
};

// 코드가 만들 줄 아는 정책의 모양
struct PolicySpec {
  std::string task;  // "reach"
  double rate_hz = 0.0;
  std::vector<PolicyField> observations;
  std::vector<PolicyField> actions;
  std::vector<PolicyImage> images = {};
};
const PolicySpec& reach_spec();  // 관측 12 · 행동 4, 25 Hz. 정의는 ml/rl_reach/env.py 맨 위

// 정책 폴더 (policy.yaml · policy.onnx). 하나라도 어긋나면 싣지 않는다 — 크기를 짐작해 맞추지 않는다
class PolicyFolder {
 public:
  // 모델을 싣지 않고 policy.yaml 과 파일의 해시만 본다 (몇 ms, 로그 · 잠금 없음): 파라미터를 검사할 때. 까닭, 비었으면 맞다
  [[nodiscard]] static std::string check(const std::string& folder, const PolicySpec& spec);
  // 까닭. 비었으면 실렸다. 실패하면 앞에 실린 것도 내린다
  [[nodiscard]] std::string load(const std::string& folder, const PolicySpec& spec);
  [[nodiscard]] bool loaded() const { return policy_.loaded(); }
  // images: spec.images 의 차례로 하나씩, 값은 채널 · 줄 · 칸의 차례
  [[nodiscard]] std::vector<float> run(const std::vector<float>& observation, const std::vector<std::vector<float>>& images = {}) const { return policy_.run(observation, images); }

 private:
  manipulator::OnnxPolicy policy_;
};

}  // namespace manipulator
